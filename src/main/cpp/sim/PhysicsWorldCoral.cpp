// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Coral in the sim: every coral is a rigid cylinder (mayhem::sim::CylinderPieces): it rests on the
// carpet lying or standing, is pushed, rolled and tipped over by the bumpers, the elevator and the
// end effector, and stopped by the reef's pipes and base. The end effector's wheels take a coral
// only when it reaches one of the coral path's openings lined up with it (and the wheels pull that
// way); inside, the wheels carry it along the path (PhysicsWorld::StepCoral). One that a free
// branch's tip goes into, lined up, slides down that pipe until it rests on it.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

#include <frc/DriverStation.h>

#include "FieldConstants.h"
#include "mayhem/sim/phoenix6.hpp"
#include "sim/PhysicsWorld.h"
#include "sim/Reefscape2025.h"
#include "sim/SimConstants.h"
#include "subsystems/ReefClearance.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/endeffector/EndEffectorConstants.h"

namespace sim {
namespace {
namespace sc = sim_constants;
namespace fc = field_constants;
namespace rc = reef_clearance;
namespace vec = mayhem::sim::vec;
using mayhem::sim::CylinderPose;
using mayhem::sim::CylinderState;
using mayhem::sim::MechanismCollider;
using mayhem::sim::Vec2;
using mayhem::sim::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kGravity = 9.80665;
constexpr double kLength = arm::kCoralLengthM;
constexpr double kRadius = 4.5 / 2 * 0.0254;

/** Owners of held pieces. */
constexpr int kRobotOwner = 0, kReefOwner = 1;
/** The chassis and bumpers, as the coral sees them (the raised arm is its own colliders). */
constexpr double kRobotBodyTopM = 0.25;
/**
 * Each opening of the coral path: the first 5 cm in are open (no collider), where the compliant
 * wheels lead a coral in up to 4 cm off the path's axis; they grip it once its end is 3 cm in.
 */
constexpr double kLeadInM = 0.05;
constexpr double kGripDepthM = 0.03;
constexpr double kLeadInPlayM = 0.04;
/** Lined up with the path within 20 deg. */
const double kIntakeAlignCos = std::cos(20.0 * kPi / 180);
/** The wheel stacks either side of the coral path (CAD: 4 in wheels, inner edges +-0.044 m). */
constexpr double kStackInnerM = 0.060, kStackOuterM = 0.150;
/**
 * What the arm can push a coral with before it gives (the wrist and pivot back-drive or hit their
 * current limits), and the drivetrain with its bumpers (traction: about 1.2 x the robot's weight).
 * A coral pinched against the carpet or a wall is squeezed or slips past, never thrown.
 * ESTIMATES: measure the wrist's push at the end effector.
 */
constexpr double kArmMaxForceN = 200.0;
constexpr double kBumperMaxForceN = 650.0;
/** PVC on PVC: a coral slides down a 35 deg branch. */
constexpr double kPipeFriction = 0.25;
/** The coral station chute: the human player's coral comes out at this speed. */
constexpr double kChuteSpeed = 1.2;

CylinderPose PoseAlong(const Vec3& c, const Vec3& d) {
  return {c, vec::FromEuler(0, -std::asin(std::clamp(d[2], -1.0, 1.0)), std::atan2(d[1], d[0]))};
}

Vec3 Normalized(const Vec3& v) {
  const double n = vec::Norm(v);
  return n > 1e-12 ? vec::Scale(v, 1 / n) : Vec3{1, 0, 0};
}

/** A convex polygon clipped to the half-plane k*p[axis] >= k*limit. */
std::vector<Vec2> Clip(const std::vector<Vec2>& poly, int axis, double limit, double k) {
  std::vector<Vec2> out;
  for (std::size_t i = 0; i < poly.size(); i++) {
    const Vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const double da = k * (a[axis] - limit), db = k * (b[axis] - limit);
    if (da >= 0) {
      out.push_back(a);
    }
    if ((da >= 0) != (db >= 0)) {
      const double t = da / (da - db);
      out.push_back({a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t});
    }
  }
  return out;
}

std::vector<Vec2> EeHull() {
  std::vector<Vec2> hull;
  for (const auto& p : arm::kEndEffectorHull) {
    hull.push_back({p[0], p[1]});
  }
  return hull;
}

/** A branch pipe end in the world: (r out along the face normal, z) on branch `side`. */
Vec3 PipePoint(bool red, int face, double side, double r, double z) {
  const auto c = fc::reef::Center(red);
  const auto n = reefscape::FaceNormal(red, face);
  // Facing the reef, the robot's left is (n.y, -n.x) (reefscape::BranchTip).
  return {c.X().value() + n.x * r + side * fc::reef::kBranchHalfSpacing * n.y,
          c.Y().value() + n.y * r - side * fc::reef::kBranchHalfSpacing * n.x, z};
}

/** The pipe a coral goes onto at a level: the L2 / L3 arm, or the L4 post. */
const rc::Pipe& LevelPipe(int level) {
  return rc::kBranchPipes[level == 2 ? 1 : level == 3 ? 2 : rc::kL4Post];
}
}  // namespace

void PhysicsWorld::SetupCoral() {
  mayhem::sim::CylinderParams params;
  params.robotBoxTopM = kRobotBodyTopM;
  params.robotMaxForce = kBumperMaxForceN;
  m_coralPieces = std::make_unique<mayhem::sim::CylinderPieces>(params);
  m_coralRobot = m_coralPieces->AddRobot(m_swerve.get());
  m_openRange.Configure(mayhem::sim::FromPhoenix(end_effector::CoralRangeConfigs()));
  m_farRange.Configure(mayhem::sim::FromPhoenix(end_effector::CoralRangeConfigs()));

  // The arm: the elevator stages (0.07-0.21 m below the elevator line, on the wrist side; CAD),
  // the end effector's body (its CAD outline short of the coral path), and the wheel stacks either
  // side of the path (open at each end for the lead-in). Placed in the world each step
  // (UpdateCoralColliders); what they push on comes back onto the chassis (so a coral squeezed
  // between the arm and the robot's own frame pushes both ways and cancels out).
  const auto onRobot = [&](const char* name, std::vector<Vec2> outline, double width, double y) {
    MechanismCollider c;
    c.name = name;
    c.robot = m_coralRobot;
    c.robotFrame = false;
    c.outline = std::move(outline);
    c.width = width;
    c.position = {0, y, 0};
    c.friction = 0.5;
    c.maxForce = kArmMaxForceN;
    return m_coralPieces->AddCollider(c);
  };
  m_coralColliders.elevator =
      onRobot("elevator", {{0, -0.07}, {1, -0.07}, {1, -0.21}, {0, -0.21}}, 0.30, 0);
  // Both openings are left open for the lead-in (a coral comes in up to kLeadInPlayM off the
  // path's axis and the compliant wheels centre it); the rest of the outline pushes.
  const auto hull = Clip(Clip(EeHull(), 1, kLeadInM, 1), 1, kLength - kLeadInM, -1);
  const double channelLo = arm::kCoralCenterAlongM - kRadius - 0.003;
  m_coralColliders.eeBody = onRobot("end effector", Clip(hull, 0, channelLo, -1), 0.30, 0);
  const auto& stack = hull;
  const double stackWidth = kStackOuterM - kStackInnerM, stackY = (kStackOuterM + kStackInnerM) / 2;
  m_coralColliders.eeLeft = onRobot("coral wheels (left)", stack, stackWidth, stackY);
  m_coralColliders.eeRight = onRobot("coral wheels (right)", stack, stackWidth, -stackY);
  m_coralColliders.stackY = stackY;
  {
    MechanismCollider held;
    held.name = "held coral";
    held.shape = MechanismCollider::Shape::Capsule;
    held.robot = m_coralRobot;
    held.robotFrame = false;
    held.radius = kRadius;
    held.maxForce = kArmMaxForceN;
    held.enabled = false;
    m_coralColliders.held = m_coralPieces->AddCollider(held);
  }

  if (!m_fieldEnabled) {
    return;
  }
  // The field for coral. The robots' reef block (a solid hexagon 2 m tall) becomes what a coral
  // can actually hit: the base under the trough, the trough's lip, the core inside the trunks and
  // (colliders) every pipe; the stations stop below their chutes.
  mayhem::sim::Terrain unused;
  reefscape::BuildField(unused, m_coralObstacles);
  for (std::size_t i = 0; i < m_coralObstacles.Prisms().size(); i++) {
    const std::string& name = m_coralObstacles.Prisms()[i].name;
    if (name.rfind(reefscape::kReefPrefix, 0) == 0 ||
        name.rfind(reefscape::kStationPrefix, 0) == 0) {
      m_coralObstacles.SetEnabled(static_cast<int>(i), false);
    }
  }
  for (bool red : {false, true}) {
    const auto c = fc::reef::Center(red);
    const auto hexagon = [&](double apothem) {
      std::vector<Vec2> v;
      const double r = apothem / std::cos(kPi / 6);
      for (int i = 0; i < 6; i++) {
        const double a = fc::reef::FaceNormal(i, red) + kPi / 6;
        v.push_back({c.X().value() + r * std::cos(a), c.Y().value() + r * std::sin(a)});
      }
      return v;
    };
    m_coralObstacles.AddPolygon("reef base", hexagon(rc::kBaseApothemM), 0.0, rc::kBaseTopM);
    m_coralObstacles.AddPolygon("reef core", hexagon(0.45), 0.0, 1.45);
    // Each face's trough: its floor out to the lip, and the lip (6 in out, 25.5 in tall).
    for (int face = 0; face < 6; face++) {
      const auto n = reefscape::FaceNormal(red, face);
      const auto fcen = reefscape::FaceCenter(red, face);
      const double half = 0.42;
      const auto box = [&](double r0, double r1) {
        const Vec2 t{-n.y, n.x};
        return std::vector<Vec2>{
            {fcen.x + n.x * r0 - t[0] * half, fcen.y + n.y * r0 - t[1] * half},
            {fcen.x + n.x * r1 - t[0] * half, fcen.y + n.y * r1 - t[1] * half},
            {fcen.x + n.x * r1 + t[0] * half, fcen.y + n.y * r1 + t[1] * half},
            {fcen.x + n.x * r0 + t[0] * half, fcen.y + n.y * r0 + t[1] * half}};
      };
      m_coralObstacles.AddPolygon("trough floor", box(-0.05, fc::reef::kTroughDepth), 0.0,
                                  fc::reef::kTroughHeight);
      m_coralObstacles.AddPolygon("trough lip",
                                  box(fc::reef::kTroughDepth, fc::reef::kTroughDepth + 0.02), 0.0,
                                  fc::reef::kTroughTopHeight);
    }
    // Every branch pipe.
    for (int face = 0; face < 6; face++) {
      for (double side : {1.0, -1.0}) {
        for (const auto& p : rc::kBranchPipes) {
          MechanismCollider pipe;
          pipe.name = "reef pipe";
          pipe.shape = MechanismCollider::Shape::Capsule;
          pipe.robotFrame = false;
          pipe.a = PipePoint(red, face, side, p.r0, p.z0);
          pipe.b = PipePoint(red, face, side, p.r1, p.z1);
          pipe.radius = rc::kPipeRadiusM;
          pipe.friction = kPipeFriction;
          m_coralPieces->AddCollider(pipe);
        }
      }
    }
  }
  // The stations up to their chutes.
  {
    namespace st = fc::station;
    const std::vector<Vec2> right{{st::kRightFaceAX, 0.0},
                                  {st::kRightFaceBX, st::kRightFaceBY},
                                  {st::kRightFaceAX, st::kRightFaceAY}};
    const std::vector<Vec2> left{{st::kLeftFaceAX, fc::kFieldWidth},
                                 {st::kLeftFaceAX, st::kLeftFaceAY},
                                 {st::kLeftFaceBX, st::kLeftFaceBY}};
    for (bool red : {false, true}) {
      for (const auto* corner : {&right, &left}) {
        std::vector<Vec2> v = *corner;
        if (red) {
          for (auto& p : v) {
            p = {fc::kFieldLength - p[0], fc::kFieldWidth - p[1]};
          }
        }
        // (The face below the opening is set 10 cm lower: the chute's lip overhangs it, so a
        // coral sliding out over the lip doesn't catch on a sharp edge.)
        m_coralObstacles.AddPolygon("station", v, 0.0, st::kChuteHeight - 0.10);
      }
    }
  }
  // The staged coral, standing, each with its algae balanced on top.
  for (const auto& p : reefscape::StagedCoral()) {
    StagedCoral staged{m_coralPieces->SpawnStanding(p.x, p.y), -1, p.x, p.y};
    for (std::size_t i = 0; i < m_fixedAlgae.size(); i++) {
      if (m_fixedAlgae[i].z < 0.8 &&
          std::hypot(m_fixedAlgae[i].x - p.x, m_fixedAlgae[i].y - p.y) < 0.05) {
        staged.algae = static_cast<int>(i);
      }
    }
    m_stagedCoral.push_back(staged);
  }
}

void PhysicsWorld::PreloadCoral() {
  if (m_heldCoralPiece >= 0) {
    return;
  }
  m_coral = {Held::kSeated, 0.0};
  m_heldCoralPiece = m_coralPieces->Spawn(PoseAlong(HeldCoralCenter(), CoralDirectionWorld()));
  m_coralPieces->Hold(m_heldCoralPiece, kRobotOwner);
}

void PhysicsWorld::PlaceCoral(double x, double y) { m_coralPieces->SpawnLying(x, y, 0.0); }

void PhysicsWorld::RemoveStagedCoral(double x, double y) {
  StagedCoral* nearest = nullptr;
  for (auto& s : m_stagedCoral) {
    if (s.piece >= 0 &&
        (!nearest || std::hypot(s.x - x, s.y - y) < std::hypot(nearest->x - x, nearest->y - y))) {
      nearest = &s;
    }
  }
  if (!nearest) {
    return;
  }
  m_coralPieces->Remove(nearest->piece);
  if (nearest->algae >= 0) {
    m_fixedAlgae[static_cast<std::size_t>(nearest->algae)].present = false;
  }
  nearest->piece = -1;
}

void PhysicsWorld::UpdateCoralColliders(double dt) {
  const arm::ArmState a = ArmTrue();
  const arm::Point wrist = arm::Wrist(a);
  const double b = arm::EndEffectorAngle(a);
  auto& prev = m_framePrev;
  const double pivotRate = prev.valid ? (a.pivot - prev.pivot) / dt : 0.0;
  const double eeRate = prev.valid ? (b - prev.eeAngle) / dt : 0.0;
  const Vec3 wristVelocity =
      prev.valid ? Vec3{(wrist.x - prev.wrist.x) / dt, 0, (wrist.z - prev.wrist.z) / dt}
                 : Vec3{0, 0, 0};
  // Placed from the robot's frame (x forward, y left, z up from the floor), turning about its y
  // axis by minus the angle above horizontal.
  const auto place = [&](MechanismCollider& c, const Vec3& position, double angle,
                         const Vec3& velocity, double rate) {
    c.SetFromRobotFrame(*m_swerve, position, vec::FromEuler(0, -angle, 0), velocity, {0, -rate, 0});
  };
  {
    auto& c = m_coralPieces->Collider(m_coralColliders.elevator);
    // The stages end at the carriage, around the wrist axis (the end effector is past it).
    const double length = arm::kWristAlongM + a.extension;
    c.outline = {{0, -0.07}, {length, -0.07}, {length, -0.21}, {0, -0.21}};
    place(c, {arm::kPivotX, 0, arm::kPivotZ}, a.pivot, {0, 0, 0}, pivotRate);
  }
  place(m_coralPieces->Collider(m_coralColliders.eeBody), {wrist.x, 0, wrist.z}, b, wristVelocity,
        eeRate);
  place(m_coralPieces->Collider(m_coralColliders.eeLeft),
        {wrist.x, m_coralColliders.stackY, wrist.z}, b, wristVelocity, eeRate);
  place(m_coralPieces->Collider(m_coralColliders.eeRight),
        {wrist.x, -m_coralColliders.stackY, wrist.z}, b, wristVelocity, eeRate);
  {
    // The held coral, along the path (end-effector frame: x along, z up): from -s to L - s.
    auto& c = m_coralPieces->Collider(m_coralColliders.held);
    c.enabled = m_coral.state != Held::kNone;
    place(c, {wrist.x, 0, wrist.z}, b, wristVelocity, eeRate);
    c.a = {arm::kCoralCenterAlongM, 0, -m_coral.s + kRadius};
    c.b = {arm::kCoralCenterAlongM, 0, kLength - m_coral.s - kRadius};
  }
  const Vec3 center = HeldCoralCenter();
  m_heldCoralVelocity =
      prev.valid ? vec::Scale(vec::Sub(center, prev.heldCenter), 1 / dt) : Vec3{0, 0, 0};
  prev = {a.pivot, b, wrist, center, true};
}

bool PhysicsWorld::TryIntakeCoral(double volts) {
  if (std::abs(volts) < 1.0) {
    return false;
  }
  const arm::ArmState a = ArmTrue();
  // The coral path: from the open end (up = 0) to the far end (up = L), between the wheel stacks.
  const Vec3 up = vec::Scale(CoralDirectionWorld(), -1);
  const Vec3 openEnd = EeToWorld(a, {arm::kCoralCenterAlongM, 0, 0});
  const auto& pieces = m_coralPieces->Pieces();
  for (std::size_t i = 0; i < pieces.size(); i++) {
    const auto& p = pieces[i];
    if (p.state == CylinderState::Held || p.state == CylinderState::Removed) {
      continue;
    }
    const Vec3 axis = p.Axis();
    if (std::abs(vec::Dot(axis, up)) < kIntakeAlignCos) {
      continue;
    }
    // Where it lies along the path, and how far each end is off the path's axis.
    const Vec3 rel = vec::Sub(p.position, openEnd);
    const double centreUp = vec::Dot(rel, up);
    bool onAxis = true;
    for (double k : {-0.5, 0.5}) {
      const Vec3 e = vec::Add(rel, vec::Scale(axis, k * kLength));
      onAxis &= vec::Norm(vec::Sub(e, vec::Scale(up, vec::Dot(e, up)))) <= kLeadInPlayM;
    }
    if (!onAxis) {
      continue;
    }
    // In through an opening at least as far as the wheels grip.
    const double lo = centreUp - kLength / 2, hi = centreUp + kLength / 2;
    const double overlap = std::min(hi, kLength) - std::max(lo, 0.0);
    if (overlap < kGripDepthM) {
      continue;
    }
    // Sticking out of an end, the wheels must pull it in that way (in through the open end:
    // positive; the far end: negative).
    if ((lo < -0.005 && volts < 0) || (hi > kLength + 0.005 && volts > 0)) {
      continue;
    }
    // The wheels have it: coral path coordinate s (centred 0, toward the open end positive).
    m_coralPieces->Hold(static_cast<int>(i), kRobotOwner);
    m_heldCoralPiece = static_cast<int>(i);
    m_coral = {Held::kEntering, kLength / 2 - centreUp};
    m_metrics.intaked++;
    for (auto& s : m_stagedCoral) {
      if (s.piece == static_cast<int>(i)) {
        // Taken standing: the algae on it falls off.
        if (!s.knocked && s.algae >= 0 && m_fixedAlgae[static_cast<std::size_t>(s.algae)].present) {
          auto& f = m_fixedAlgae[static_cast<std::size_t>(s.algae)];
          f.present = false;
          m_algaeBalls->Spawn(f.x, f.y, f.z, Vec3{0, 0, 0});
        }
        s.piece = -1;
      }
    }
    return true;
  }
  return false;
}

void PhysicsWorld::StepStation(double dt, double volts) {
  // The human player drops a coral down the chute once the end effector's opening is there,
  // pulling in; it slides out of the chute and falls into the opening (or wherever it goes).
  const arm::ArmState a = ArmTrue();
  const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
  const bool red = WeAreRed();
  const auto exits = reefscape::ChuteExits(red);
  int at = -1;
  for (int k = 0; k < 2; k++) {
    const Vec3 d = vec::Sub(tip, Vec3{exits[k].x, exits[k].y, exits[k].z});
    if (vec::Norm(d) <= sc::coral::kStationCaptureM) {
      at = k;
    }
  }
  // The human player drops it once the robot has all but stopped there, pulling in (the delay
  // is their reaction and the coral's slide down the chute).
  const auto rv = m_swerve->FieldVelocity();
  const bool still = std::hypot(rv.vx, rv.vy) < 0.20 && std::abs(rv.omega) < 0.3;
  const bool waiting =
      at >= 0 && volts > 0 && m_coral.state == Held::kNone && (still || m_stationTimer < 0);
  m_stationTimer = waiting ? m_stationTimer + dt : 0;
  if (m_stationTimer < sc::coral::kStationLoadSeconds * m_perturbation.stationDelayScale) {
    return;
  }
  m_stationTimer = -1e9;  // one coral per visit (reset once the robot leaves or has it)
  // Down the chute: the direction the station pose's coral path takes in (the pose was solved to
  // the chute), from the chute's exit.
  const frc::Pose2d robot =
      scoring_targets::StationPose(at == 0, arm_setpoints::kStation.standoffM, red);
  const double e = arm::CoralExitAngle(arm_setpoints::kStation.State());
  const double h = robot.Rotation().Radians().value();
  const Vec3 travel{-std::cos(e) * std::cos(h), -std::cos(e) * std::sin(h), -std::sin(e)};
  const Vec3 exit{exits[at].x, exits[at].y, exits[at].z};
  // It rides out on the chute's floor, which ends at the exit (the bottom of the opening): its
  // axis a radius off the floor, toward the field.
  const Vec3 field{std::cos(h), std::sin(h), 0};  // the station pose backs in, facing the field
  const Vec3 offFloor = Normalized(vec::Sub(field, vec::Scale(travel, vec::Dot(field, travel))));
  const Vec3 center = vec::Add(vec::Sub(exit, vec::Scale(travel, kLength / 2 + 0.01)),
                               vec::Scale(offFloor, kRadius + 0.003));
  m_coralPieces->Spawn(PoseAlong(center, travel), vec::Scale(travel, kChuteSpeed));
}

double PhysicsWorld::HeldCoralPostOverlap(const arm::ArmState& state, double offset) const {
  if (!m_fieldEnabled)
    return 0.0;
  const Vec3 center = EeToWorld(state, {arm::kCoralCenterAlongM, arm::kCoralCenterUpM - offset, 0});
  const bool red = center[0] > fc::kFieldLength / 2;
  const auto reef = fc::reef::Center(red);
  if (std::hypot(center[0] - reef.X().value(), center[1] - reef.Y().value()) > 1.1)
    return 0.0;
  const Vec3 end =
      EeToWorld(state, {arm::kCoralCenterAlongM, arm::kCoralCenterUpM - offset + 1, 0});
  const Vec3 axis = vec::Sub(end, center);
  const auto& pipe = rc::kBranchPipes[rc::kL4Post];
  double overlap = 0.0;
  for (int face = 0; face < fc::reef::kFaces; ++face) {
    for (double side : {-1.0, 1.0}) {
      const Vec3 lower = PipePoint(red, face, side, pipe.r0, pipe.z0);
      if (std::hypot(center[0] - lower[0], center[1] - lower[1]) >
          kLength / 2 + kRadius + rc::kPipeRadiusM) {
        continue;
      }
      // Sample along the post's axis. Distance is to the coral's annular wall, so an aligned
      // post can enter the bore, but a sideways strike or off-center insertion stops it.
      constexpr int kPostSamples = 50;
      for (int i = 0; i <= kPostSamples; ++i) {
        const Vec3 delta{
            lower[0] - center[0], lower[1] - center[1],
            std::lerp(pipe.z0, pipe.z1, static_cast<double>(i) / kPostSamples) - center[2]};
        const double along = vec::Dot(delta, axis);
        const double radial = vec::Norm(vec::Sub(delta, vec::Scale(axis, along)));
        const double wall = std::max({0.0, arm::kCoralBoreRadiusM - radial, radial - kRadius});
        const double endGap = std::max(0.0, std::abs(along) - kLength / 2);
        overlap = std::max(overlap, rc::kPipeRadiusM - std::hypot(wall, endGap));
      }
    }
  }
  return overlap;
}

void PhysicsWorld::StepCoral(double dt) {
  UpdateCoralColliders(dt);
  const double volts = RollerVolts(Mechanism::kCoralRollers);
  // Positive roller speed pulls the coral in (toward seated).
  const double surface = m_coralRoller.Velocity() * end_effector::kCoralWheelRadiusM;
  if (m_coral.state == Held::kNone) {
    m_coralInPost = false;
    if (m_fieldEnabled) {
      StepStation(dt, volts);
    }
    TryIntakeCoral(volts);
  } else {
    // The wheels carry it along the path (s: from centred, toward the open end). Nothing stops it
    // inside: it leaves through whichever end the wheels drive it to.
    double ds = -surface * dt;
    const auto state = ArmTrue();
    const bool blocked =
        ds != 0 && HeldCoralPostOverlap(state, m_coral.s + ds) >
                       std::max(kArmContactSlopM, HeldCoralPostOverlap(state, m_coral.s));
    if (blocked) {
      if (!m_coralInPost) {
        ++m_metrics.armReefHits;
        m_metrics.hits.emplace_back("held coral blocked by L4 post");
      }
      ds = 0;
    }
    m_coralInPost = blocked;
    m_coral.s += ds;
    m_coral.state = std::abs(ds) < 1e-7           ? Held::kSeated
                    : (m_coral.s > 0) == (ds > 0) ? Held::kLeaving
                                                  : Held::kEntering;
    const Vec3 out = CoralDirectionWorld();
    const Vec3 travel = m_coral.s > 0 ? out : vec::Scale(out, -1);
    const Vec3 center = HeldCoralCenter();
    m_coralPieces->SetHeldPose(m_heldCoralPiece, PoseAlong(center, out));
    // Pushed out over a pipe (either end), lined up: the pipe goes into the coral and the wheels
    // push it onto the branch.
    if (m_coral.state == Held::kLeaving &&
        TryBranch(m_heldCoralPiece, center, travel,
                  vec::Add(m_heldCoralVelocity, vec::Scale(travel, std::abs(surface))))) {
      m_coral = {};
      m_heldCoralPiece = -1;
      m_metrics.shotsFired++;
    } else if (m_coral.state == Held::kLeaving && std::abs(m_coral.s) >= kLength - kLeadInM) {
      ReleaseCoral(m_coral.s > 0 ? 1 : -1);  // past the last wheels
    }
  }
  StepLooseCoral(dt);
  StepCoralOnBranches(dt);
}

void PhysicsWorld::ReleaseCoral(int side) {
  // Out of the wheels: it carries on along its axis at the wheels' surface speed, plus the end
  // effector's own motion (robot and arm).
  const Vec3 out = CoralDirectionWorld();
  const Vec3 d = vec::Scale(out, side);
  const double speed = std::abs(m_coralRoller.Velocity()) * end_effector::kCoralWheelRadiusM;
  const Vec3 v = vec::Add(m_heldCoralVelocity, vec::Scale(d, speed));
  m_coralPieces->Release(m_heldCoralPiece, PoseAlong(HeldCoralCenter(), out), v);
  m_shots.push_back({m_heldCoralPiece, m_time});
  m_heldCoralPiece = -1;
  m_coral = {};
  m_metrics.shotsFired++;
}

bool PhysicsWorld::ReefAlgaePresent(bool red, int face) const {
  // StartingAlgae(): per alliance, the six reef faces then the three staged ones.
  const std::size_t i = (red ? 9u : 0u) + static_cast<std::size_t>(face);
  return i < m_fixedAlgae.size() && m_fixedAlgae[i].present;
}

bool PhysicsWorld::TryBranch(int piece, const Vec3& c, const Vec3& d, const Vec3& velocity) {
  if (!m_fieldEnabled) {
    return false;
  }
  for (bool red : {false, true}) {
    const int alliance = red ? 1 : 0;
    const auto rcen = fc::reef::Center(red);
    if (std::hypot(c[0] - rcen.X().value(), c[1] - rcen.Y().value()) > 1.3) {
      continue;
    }
    // A pipe goes into the coral when its tip is inside the coral's bore (just at its end or in),
    // with the coral lined up with the pipe.
    const double play = arm::kCoralBoreRadiusM - arm::kPipeRadiusM;
    for (int face = 0; face < 6; face++) {
      for (int side = 0; side < 2; side++) {
        for (int level = 2; level <= 4; level++) {
          if (m_branches[alliance][face][side][level - 2]) {
            continue;
          }
          const auto& pipe = LevelPipe(level);
          const bool algaeLevel =
              level == (fc::reef::kHighAlgae[static_cast<std::size_t>(face)] ? 3 : 2);
          const double sgn = side == 0 ? 1.0 : -1.0;  // 0: the left branch
          const Vec3 base = PipePoint(red, face, sgn, pipe.r0, pipe.z0);
          const Vec3 tip = PipePoint(red, face, sgn, pipe.r1, pipe.z1);
          const Vec3 upPipe = Normalized(vec::Sub(tip, base));
          const double aligned = std::abs(vec::Dot(d, upPipe));
          if (aligned < std::cos((level == 4 ? 50.0 : 35.0) * kPi / 180)) {
            continue;
          }
          const Vec3 axis = vec::Dot(d, upPipe) < 0 ? d : vec::Scale(d, -1);  // down the pipe
          const Vec3 rel = vec::Sub(tip, c);
          const double t = vec::Dot(rel, axis);  // the tip ahead of the centre along the coral
          const Vec3 off = vec::Sub(rel, vec::Scale(axis, t));
          // (t: the tip ahead of the centre along the coral's travel down the pipe; at its
          // leading end, t = L/2, or already inside it.)
          if (t > kLength / 2 + 0.015 || t < -kLength / 2 || vec::Norm(off) > play) {
            continue;
          }
          // The face's algae rests on this level's two branches (the high one on L3, the low
          // one on L2): while it is there, a coral cannot go on past it.
          if (algaeLevel && ReefAlgaePresent(red, face)) {
            if (m_blockedPiece != piece) {
              m_blockedPiece = piece;
              m_metrics.coralBlockedByAlgae++;
              char text[160];
              std::snprintf(text, sizeof(text),
                            "coral at %s L%d at t=%.2f s: the algae is still on those branches",
                            fc::reef::kFaceNames[static_cast<std::size_t>(face)], level, m_time);
              m_metrics.hits.emplace_back(text);
            }
            continue;
          }
          // On it goes: the coral now follows the pipe (centre s down from the tip).
          m_branches[alliance][face][side][level - 2] = true;
          m_coralPieces->Hold(piece, kReefOwner);
          OnBranch on;
          on.piece = piece;
          on.alliance = alliance;
          on.face = face;
          on.side = side;
          on.level = level;
          on.tip = tip;
          on.up = upPipe;
          on.s = vec::Dot(vec::Sub(tip, c), upPipe);
          on.v = -vec::Dot(velocity, upPipe);
          // It rests with its lower end on the trunk (L2, L3) or the post's bend (L4).
          const double pipeLength = vec::Norm(vec::Sub(tip, base));
          on.sMax = pipeLength - (level == 4 ? 0.02 : 0.03) - kLength / 2;
          MechanismCollider body;
          body.name = "scored coral";
          body.shape = MechanismCollider::Shape::Capsule;
          body.robotFrame = false;
          body.radius = kRadius;
          on.collider = m_coralPieces->AddCollider(body);
          m_onBranch.push_back(on);
          m_shots.erase(std::remove_if(m_shots.begin(), m_shots.end(),
                                       [piece](const Shot& s) { return s.piece == piece; }),
                        m_shots.end());
          return true;
        }
      }
    }
  }
  return false;
}

void PhysicsWorld::StepCoralOnBranches(double dt) {
  for (auto& on : m_onBranch) {
    if (!on.resting) {
      // Down the pipe: gravity along it, Coulomb friction on it.
      const double along = kGravity * on.up[2];
      const double friction =
          kPipeFriction * kGravity * std::sqrt(std::max(0.0, 1 - on.up[2] * on.up[2]));
      double accel = along;
      if (std::abs(on.v) > 1e-4) {
        accel -= std::copysign(friction, on.v);
      } else if (along <= friction) {
        accel = 0;
      } else {
        accel -= friction;
      }
      on.v += accel * dt;
      on.s += on.v * dt;
      if (on.s >= on.sMax) {
        on.s = on.sMax;
        on.v = 0;
        on.resting = true;
      }
    }
    const Vec3 c = vec::Sub(on.tip, vec::Scale(on.up, on.s));
    m_coralPieces->SetHeldPose(on.piece, PoseAlong(c, on.up));
    auto& body = m_coralPieces->Collider(on.collider);
    body.a = vec::Add(c, vec::Scale(on.up, kLength / 2 - kRadius));
    body.b = vec::Sub(c, vec::Scale(on.up, kLength / 2 - kRadius));
    if (on.resting && !on.counted) {
      on.counted = true;
      const bool ours = on.alliance == (WeAreRed() ? 1 : 0);
      if (ours) {
        m_metrics.coralScored[on.level - 1]++;
        m_metrics.scoredOwnHub++;
        const bool autonomous = frc::DriverStation::IsAutonomous();
        const int points = on.level == 2   ? (autonomous ? 4 : 3)
                           : on.level == 3 ? (autonomous ? 6 : 4)
                                           : (autonomous ? 7 : 5);
        AddPoints(points, std::string{"coral "} + fc::reef::kFaceNames[on.face] +
                              (on.side == 0 ? " left" : " right") + " L" +
                              std::to_string(on.level));
      }
    }
  }
}

void PhysicsWorld::StepLooseCoral(double /*dt*/) {
  const auto& pieces = m_coralPieces->Pieces();
  // A loose coral that a branch goes into (pushed or dropped onto it).
  for (std::size_t i = 0; i < pieces.size(); i++) {
    const auto& p = pieces[i];
    if (p.state != CylinderState::Flying && p.state != CylinderState::Lying &&
        p.state != CylinderState::Standing) {
      continue;
    }
    if (p.position[2] > 0.5 && !p.asleep) {
      TryBranch(static_cast<int>(i), p.position, p.Axis(), p.velocity);
    }
  }
  // Staged coral knocked off its spot or tipped: the algae balanced on it falls.
  for (auto& s : m_stagedCoral) {
    if (s.piece < 0 || s.knocked) {
      continue;
    }
    const auto& p = pieces[static_cast<std::size_t>(s.piece)];
    const bool tipped =
        p.Axis()[2] < std::cos(10.0 * kPi / 180) && -p.Axis()[2] < std::cos(10.0 * kPi / 180);
    const bool moved = std::hypot(p.position[0] - s.x, p.position[1] - s.y) > 0.02;
    if (!tipped && !moved) {
      continue;
    }
    s.knocked = true;
    if (s.algae >= 0 && m_fixedAlgae[static_cast<std::size_t>(s.algae)].present) {
      auto& f = m_fixedAlgae[static_cast<std::size_t>(s.algae)];
      f.present = false;
      m_algaeBalls->Spawn(f.x, f.y, f.z, Vec3{p.velocity[0], p.velocity[1], 0});
    }
    char text[160];
    std::snprintf(text, sizeof(text), "staged coral knocked over at t=%.2f s", m_time);
    m_metrics.hits.emplace_back(text);
  }
  // Coral our robot let go of: into the trough (L1), or landed somewhere else (missed).
  for (auto it = m_shots.begin(); it != m_shots.end();) {
    const auto& p = pieces[static_cast<std::size_t>(it->piece)];
    if (p.state == CylinderState::Held || p.state == CylinderState::Removed) {
      it = m_shots.erase(it);
      continue;
    }
    const bool settled = p.asleep || (m_time - it->time > 0.3 && vec::Norm(p.velocity) < 0.05);
    if (!settled && m_time - it->time < 4.0) {
      ++it;
      continue;
    }
    bool trough = false;
    if (m_fieldEnabled) {
      const bool red = WeAreRed();
      for (int face = 0; face < 6 && !trough; face++) {
        const auto n = reefscape::FaceNormal(red, face);
        const auto fcen = reefscape::FaceCenter(red, face);
        const double out = (p.position[0] - fcen.x) * n.x + (p.position[1] - fcen.y) * n.y;
        const double along = -(p.position[0] - fcen.x) * n.y + (p.position[1] - fcen.y) * n.x;
        // (In the trough: between the lip and the trunks, on the base.)
        if (out > -0.24 && out < fc::reef::kTroughDepth + 0.02 && std::abs(along) < 0.42 &&
            p.position[2] > fc::reef::kTroughHeight - 0.02 &&
            p.position[2] < fc::reef::kTroughTopHeight + 0.05) {
          trough = true;
          m_trough[red ? 1 : 0]++;
          m_metrics.coralScored[0]++;
          m_metrics.scoredOwnHub++;
          AddPoints(frc::DriverStation::IsAutonomous() ? 3 : 2,
                    std::string{"coral L1 trough "} + fc::reef::kFaceNames[face]);
        }
      }
    }
    if (!trough) {
      m_metrics.coralMissed++;
      char text[160];
      std::snprintf(text, sizeof(text), "coral missed at t=%.2f s, landed near (%.2f, %.2f, %.2f)",
                    m_time, p.position[0], p.position[1], p.position[2]);
      m_metrics.scores.emplace_back(text);
    }
    it = m_shots.erase(it);
  }
}

}  // namespace sim
