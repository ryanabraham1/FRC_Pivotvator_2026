// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// Coral and this robot: every coral is a rigid cylinder (the game's CylinderPieces,
// mayhem::games::reefscape2025): it rests on the carpet lying or standing, is pushed, rolled and
// tipped over by the bumpers, the elevator and the end effector, and stopped by the reef's pipes
// and base. The end effector's wheels take a coral only when it reaches one of the coral path's
// openings lined up with it (and the wheels pull that way); inside, the wheels carry it along the
// path (PhysicsWorld::StepCoral). One that a free branch's tip goes into, lined up, slides down
// that pipe until it rests on it (the game).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

#include <frc/DriverStation.h>

#include "mayhem/sim/phoenix6.hpp"
#include "sim/PhysicsWorld.h"
#include "sim/SimConstants.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/endeffector/EndEffectorConstants.h"

namespace sim {
namespace {
namespace sc = sim_constants;
namespace rs = mayhem::games::reefscape2025;
namespace vec = mayhem::sim::vec;
using mayhem::sim::CylinderPose;
using mayhem::sim::CylinderState;
using mayhem::sim::MechanismCollider;
using mayhem::sim::Vec2;
using mayhem::sim::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kLength = rs::coral::kLengthM;
constexpr double kRadius = rs::coral::kRadiusM;
static_assert(arm::kCoralLengthM == rs::coral::kLengthM);

/** The robot's held coral. */
constexpr int kRobotOwner = rs::Game::kRobotOwner;
/** The chassis and bumpers, as the coral sees them (the raised arm is its own colliders). */
constexpr double kRobotBodyTopM = 0.25;
/**
 * Lined up with the path within 30 deg. Not a fit: the gripped part must also lie inside the stacks
 * (kLeadInPlayM), and the colliders keep anything steeper from getting its end that far in. The
 * wheels pull the end in and the coral pivots into line (off a station's lip, it rests about 21
 * deg off the path against the end effector).
 */
const double kIntakeAlignCos = std::cos(30.0 * kPi / 180);
/** The wheel stacks either side of the coral path (CAD: 4 in wheels, inner edges +-0.044 m). */
constexpr double kStackInnerM = 0.060, kStackOuterM = 0.150;
/**
 * Each opening of the coral path: the first 5 cm in are open (no collider). The wheels grip a
 * coral once its end is 3 cm in, and lead it in while the part between them is inside the stacks'
 * inner edges: there a stack pushes it toward the axis as the spinning wheels pull it in; further
 * out it meets a stack's face and is turned away.
 */
constexpr double kLeadInM = 0.05;
constexpr double kGripDepthM = 0.03;
constexpr double kLeadInPlayM = kStackInnerM;
/**
 * What the arm can push a coral with before it gives (the wrist and pivot back-drive or hit their
 * current limits), and the drivetrain with its bumpers (traction: about 1.2 x the robot's weight).
 * A coral pinched against the carpet or a wall is squeezed or slips past, never thrown.
 * ESTIMATES: measure the wrist's push at the end effector.
 */
constexpr double kArmMaxForceN = 200.0;
constexpr double kBumperMaxForceN = 650.0;

CylinderPose PoseAlong(const Vec3& c, const Vec3& d) { return rs::CoralPoseAlong(c, d); }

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

}  // namespace

mayhem::sim::CylinderParams PhysicsWorld::CoralParams() {
  mayhem::sim::CylinderParams params;
  params.robotBoxTopM = kRobotBodyTopM;
  params.robotMaxForce = kBumperMaxForceN;
  return params;
}

void PhysicsWorld::SetupCoral() {
  auto& pieces = m_game->Coral();
  m_coralRobot = pieces.AddRobot(m_swerve.get());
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
    return pieces.AddCollider(c);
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
    m_coralColliders.held = pieces.AddCollider(held);
  }
  // Then the game's: the reef's pipes, the coral's field, the staged coral and the processors.
  m_game->PlaceFieldPieces();
}

void PhysicsWorld::PreloadCoral() {
  if (m_heldCoralPiece >= 0) {
    return;
  }
  m_coral = {Held::kSeated, 0.0};
  m_heldCoralPiece = m_game->Coral().Spawn(PoseAlong(HeldCoralCenter(), CoralDirectionWorld()));
  m_game->Coral().Hold(m_heldCoralPiece, kRobotOwner);
}

void PhysicsWorld::PlaceCoral(double x, double y, double yaw) {
  m_game->Coral().SpawnLying(x, y, yaw);
}

void PhysicsWorld::RemoveStagedCoral(double x, double y) { m_game->RemoveStagedCoral(x, y); }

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
  auto& pieces = m_game->Coral();
  {
    auto& c = pieces.Collider(m_coralColliders.elevator);
    // The stages end at the carriage, around the wrist axis (the end effector is past it).
    const double length = arm::kWristAlongM + a.extension;
    c.outline = {{0, -0.07}, {length, -0.07}, {length, -0.21}, {0, -0.21}};
    place(c, {arm::kPivotX, 0, arm::kPivotZ}, a.pivot, {0, 0, 0}, pivotRate);
  }
  place(pieces.Collider(m_coralColliders.eeBody), {wrist.x, 0, wrist.z}, b, wristVelocity, eeRate);
  place(pieces.Collider(m_coralColliders.eeLeft), {wrist.x, m_coralColliders.stackY, wrist.z}, b,
        wristVelocity, eeRate);
  place(pieces.Collider(m_coralColliders.eeRight), {wrist.x, -m_coralColliders.stackY, wrist.z}, b,
        wristVelocity, eeRate);
  {
    // The held coral, along the path (end-effector frame: x along, z up): from -s to L - s.
    auto& c = pieces.Collider(m_coralColliders.held);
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
  const auto& pieces = m_game->Coral().Pieces();
  for (std::size_t i = 0; i < pieces.size(); i++) {
    const auto& p = pieces[i];
    if (p.state == CylinderState::Held || p.state == CylinderState::Removed) {
      continue;
    }
    const Vec3 axis = p.Axis();
    if (std::abs(vec::Dot(axis, up)) < kIntakeAlignCos) {
      continue;
    }
    // Where it lies along the path: in through an opening at least as far as the wheels grip.
    const Vec3 rel = vec::Sub(p.position, openEnd);
    const double centreUp = vec::Dot(rel, up);
    const double lo = centreUp - kLength / 2, hi = centreUp + kLength / 2;
    const double in = std::max(lo, 0.0), deepest = std::min(hi, kLength);
    if (deepest - in < kGripDepthM) {
      continue;
    }
    // The wheels lead in only the part between them: it must be near the path's axis where it
    // enters and as deep as it goes (what sticks out of the opening can swing wider).
    const double cosine = vec::Dot(axis, up);
    bool onAxis = true;
    for (double along : {in, deepest}) {
      const Vec3 e = vec::Add(rel, vec::Scale(axis, (along - centreUp) / cosine));
      onAxis &= vec::Norm(vec::Sub(e, vec::Scale(up, along))) <= kLeadInPlayM;
    }
    if (!onAxis) {
      continue;
    }
    // Sticking out of an end, the wheels must pull it in that way (in through the open end:
    // positive; the far end: negative).
    if ((lo < -0.005 && volts < 0) || (hi > kLength + 0.005 && volts > 0)) {
      continue;
    }
    // The wheels have it: coral path coordinate s (centred 0, toward the open end positive).
    m_game->Coral().Hold(static_cast<int>(i), kRobotOwner);
    m_heldCoralPiece = static_cast<int>(i);
    m_coral = {Held::kEntering, kLength / 2 - centreUp};
    m_metrics.intaked++;
    // Taken standing off its spot: the algae on it falls off.
    m_game->OnCoralPickedUp(static_cast<int>(i));
    return true;
  }
  return false;
}

void PhysicsWorld::StepStation(double dt, double volts) {
  // The human player drops a coral down the chute once the end effector's opening is at its
  // opening (anywhere along the station's face), pulling in; it slides down the chute's floor, over
  // the lip and falls into the end effector (or wherever it goes).
  const arm::ArmState a = ArmTrue();
  const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
  const bool red = WeAreRed();
  const int at = m_game->NearChute(tip, sc::coral::kStationCaptureM, red);
  // The human player drops it once the robot has all but stopped there, pulling in (the delay
  // is their reaction and the coral's slide down the chute).
  const auto rv = m_swerve->FieldVelocity();
  const bool still = std::hypot(rv.vx, rv.vy) < 0.20 && std::abs(rv.omega) < 0.3;
  if (!m_game->StationReady(dt, at >= 0 && volts > 0 && m_coral.state == Held::kNone, still,
                            sc::coral::kStationLoadSeconds * m_perturbation.stationDelayScale)) {
    return;
  }
  // Down the chute (the field's slope), in line with the rollers: the human player drops it where
  // along the opening the robot waits.
  m_game->DropFromChute(at, red, tip);
}

double PhysicsWorld::HeldCoralPostOverlap(const arm::ArmState& state, double offset) const {
  if (!FieldEnabled())
    return 0.0;
  const Vec3 center = EeToWorld(state, {arm::kCoralCenterAlongM, arm::kCoralCenterUpM - offset, 0});
  const Vec3 end =
      EeToWorld(state, {arm::kCoralCenterAlongM, arm::kCoralCenterUpM - offset + 1, 0});
  return m_game->CoralPostOverlap(center, vec::Sub(end, center));
}

void PhysicsWorld::StepCoral(double dt) {
  UpdateCoralColliders(dt);
  const double volts = m_motors.LeaderVoltage(Mechanism::kCoralRollers);
  // Positive roller speed pulls the coral in (toward seated).
  const double surface = m_coralRoller.Velocity() * end_effector::kCoralWheelRadiusM;
  if (m_coral.state == Held::kNone) {
    m_coralInPost = false;
    if (FieldEnabled()) {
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
    m_game->Coral().SetHeldPose(m_heldCoralPiece, PoseAlong(center, out));
    // Pushed out over a pipe (either end), lined up: the pipe goes into the coral and the wheels
    // push it onto the branch.
    if (m_coral.state == Held::kLeaving &&
        m_game->TryBranch(m_heldCoralPiece, center, travel,
                          vec::Add(m_heldCoralVelocity, vec::Scale(travel, std::abs(surface))))) {
      m_coral = {};
      m_heldCoralPiece = -1;
      m_metrics.shotsFired++;
    } else if (m_coral.state == Held::kLeaving && std::abs(m_coral.s) >= kLength - kLeadInM) {
      ReleaseCoral(m_coral.s > 0 ? 1 : -1);  // past the last wheels
    }
  }
  m_game->StepLooseCoral();
  m_game->StepCoralOnBranches(dt);
}

void PhysicsWorld::ReleaseCoral(int side) {
  // Out of the wheels: it carries on along its axis at the wheels' surface speed, plus the end
  // effector's own motion (robot and arm).
  const Vec3 out = CoralDirectionWorld();
  const Vec3 d = vec::Scale(out, side);
  const double speed = std::abs(m_coralRoller.Velocity()) * end_effector::kCoralWheelRadiusM;
  const Vec3 v = vec::Add(m_heldCoralVelocity, vec::Scale(d, speed));
  m_game->Coral().Release(m_heldCoralPiece, PoseAlong(HeldCoralCenter(), out), v);
  m_game->TrackShot(m_heldCoralPiece);
  m_heldCoralPiece = -1;
  m_coral = {};
  m_metrics.shotsFired++;
}

}  // namespace sim
