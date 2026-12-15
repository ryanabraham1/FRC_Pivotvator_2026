// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

// The pivotvator's kinematics, mass model and setpoints against the field geometry: every scoring
// pose puts the piece where the field needs it, from where ScoringTargets stands the robot.

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "FieldConstants.h"
#include "mayhem/games/reefscape2025.hpp"
#include "subsystems/ReefClearance.h"
#include "subsystems/ScoringTargets.h"
#include "subsystems/StationClearance.h"
#include "subsystems/Superstructure.h"
#include "subsystems/arm/ArmKinematics.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"

namespace sp = arm_setpoints;
namespace reefscape = mayhem::games::reefscape2025;

namespace {
/** Robot-frame point to field frame at {@code robot}. */
reefscape::Point3 ToField(const frc::Pose2d& robot, arm::Point p) {
  const double c = robot.Rotation().Cos(), s = robot.Rotation().Sin();
  return {robot.X().value() + c * p.x, robot.Y().value() + s * p.x, p.z};
}
double Distance(reefscape::Point3 a, reefscape::Point3 b) {
  return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
                   (a.z - b.z) * (a.z - b.z));
}
}  // namespace

TEST(ArmKinematicsTest, SolveInvertsForwardKinematics) {
  for (const auto& s :
       {sp::kL2, sp::kL3, sp::kL4, sp::kStation, sp::kGroundCoral, sp::kAlgaeHigh}) {
    const arm::ArmState a = s.State();
    const arm::Point tip = arm::CoralTip(a);
    const auto solved =
        arm::Solve(tip, arm::EndEffectorAngle(a), arm::kCoralTipAlongM, arm::kCoralTipUpM);
    ASSERT_TRUE(solved) << s.name;
    EXPECT_NEAR(solved->pivot, a.pivot, 1e-9) << s.name;
    EXPECT_NEAR(solved->extension, a.extension, 1e-9) << s.name;
    EXPECT_NEAR(solved->wrist, a.wrist, 1e-9) << s.name;
  }
  // Beyond the elevator's travel: no solution.
  EXPECT_FALSE(arm::Solve({0.2, 2.6}, 0.0, arm::kCoralTipAlongM, arm::kCoralCenterUpM));
}

TEST(ArmKinematicsTest, StowedArmMatchesTheCad) {
  const arm::ArmState stowed{};
  // Wrist axis (the cycloidals' spline shaft) at CAD robot x 0.500, z 0.197.
  EXPECT_NEAR(arm::Wrist(stowed).x, 0.500, 0.002);
  EXPECT_NEAR(arm::Wrist(stowed).z, 0.197, 0.002);
  // 18 in per stage (the CAD configurations).
  EXPECT_NEAR(arm::kMaxExtensionM, 36 * 0.0254, 1e-9);
  // CAD gear trains.
  EXPECT_NEAR(pivot::kGearRatio, 110.22, 0.01);
  EXPECT_NEAR(elevator::kRotationsPerMeter, 23.148, 0.001);
  EXPECT_NEAR(wrist::kBeltRatio, 3.0, 1e-12);
}

TEST(ArmKinematicsTest, GravityPullsTheArmDownAndTheFeedforwardsHoldIt) {
  // Flat: gravity lowers the pivot; extended it is about twice as hard to hold.
  const double in = arm::PivotGravityTorque({0, 0, 0});
  const double out = arm::PivotGravityTorque({0, arm::kMaxExtensionM, 0});
  EXPECT_LT(in, 0);
  EXPECT_GT(std::abs(out), 1.8 * std::abs(in));
  // Vertical: no pivot torque from the elevator line, full elevator load.
  EXPECT_NEAR(arm::ElevatorGravityForce({arm::kPi / 2, 0.5, 0}),
              -arm::ElevatorMovingMass(0.5) * arm::kGravity, 1e-9);
  // Feedforwards push up, and stay small (well under a volt) for these motors and ratios.
  EXPECT_GT(Superstructure::PivotFeedforward({0, 0.4, 0}), 0);
  EXPECT_LT(Superstructure::PivotFeedforward({0, arm::kMaxExtensionM, 0}), 1.0);
  EXPECT_GT(Superstructure::ElevatorFeedforward(sp::kL4.State()), 0);
  EXPECT_LT(Superstructure::ElevatorFeedforward(sp::kL4.State()), 1.0);
}

TEST(ArmSetpointTest, EverySetpointIsInsideTheJointLimits) {
  for (const auto& s :
       {sp::kStow, sp::kStowAlgae, sp::kL1, sp::kL2, sp::kL3, sp::kL4, sp::kL2Back, sp::kL3Back,
        sp::kL4Back, sp::kStation, sp::kGroundCoral, sp::kMarkPunch, sp::kAlgaeLow, sp::kAlgaeHigh,
        sp::kAlgaeGround, sp::kAlgaeStaged, sp::kProcessor, sp::kBarge, sp::kBargeBack}) {
    EXPECT_GE(s.pivotDeg / 360.0, pivot::kMinRotations) << s.name;
    EXPECT_LE(s.pivotDeg / 360.0, pivot::kMaxRotations) << s.name;
    EXPECT_GE(s.extensionM, elevator::kMinMeters) << s.name;
    EXPECT_LE(s.extensionM, elevator::kMaxMeters) << s.name;
    EXPECT_GE(s.wristDeg / 360.0, wrist::kMinRotations) << s.name;
    EXPECT_LE(s.wristDeg / 360.0, wrist::kMaxRotations) << s.name;
  }
}

TEST(ArmSetpointTest, BranchPosesPutTheCoralOnEveryBranch) {
  for (bool red : {false, true}) {
    for (int face = 0; face < 6; face++) {
      for (bool left : {true, false}) {
        for (int level = 2; level <= 4; level++) {
          {
            const auto& s = level == 2 ? sp::kL2 : level == 3 ? sp::kL3 : sp::kL4;
            const auto robot = scoring_targets::BranchPose(face, left, s.standoffM, red);
            const auto tip = ToField(robot, arm::CoralTip(s.State()));
            const auto branch = reefscape::BranchTip(red, face, left, level);
            EXPECT_LT(Distance(tip, branch), 0.06)
                << "face " << face << " left " << left << " L" << level << " red " << red;
          }
        }
      }
    }
  }
}

TEST(ArmSetpointTest, BackPosesPutTheCoralsFarEndAtEveryBranch) {
  // Over the back the coral leaves through the end effector's far end, at (or just onto) the tip.
  for (bool red : {false, true}) {
    for (int face = 0; face < 6; face++) {
      for (bool left : {true, false}) {
        for (int level = 2; level <= 4; level++) {
          const auto& s = level == 2 ? sp::kL2Back : level == 3 ? sp::kL3Back : sp::kL4Back;
          const auto robot = scoring_targets::BranchPose(face, left, s.standoffM, red, true);
          const auto end = ToField(robot, arm::CoralFarEnd(s.State()));
          const auto branch = reefscape::BranchTip(red, face, left, level);
          EXPECT_LT(Distance(end, branch), 0.10)
              << "face " << face << " left " << left << " L" << level << " red " << red;
        }
      }
    }
  }
}

TEST(ArmSetpointTest, AlgaePosesReachTheReefAlgae) {
  namespace fc = field_constants;
  for (int face = 0; face < 6; face++) {
    const auto& s = field_constants::reef::kHighAlgae[face] ? sp::kAlgaeHigh : sp::kAlgaeLow;
    const auto robot = scoring_targets::FacePose(face, s.standoffM, false);
    const auto seat = ToField(robot, arm::AlgaeCenter(s.State()));
    const auto n = reefscape::FaceNormal(false, face);
    const reefscape::Point3 algae{
        field_constants::reef::kCenterX + n.x * field_constants::reef::kAlgaeRadialPosition,
        field_constants::reef::kCenterY + n.y * field_constants::reef::kAlgaeRadialPosition,
        field_constants::reef::kHighAlgae[face] ? field_constants::reef::kHighAlgaeHeight
                                                : field_constants::reef::kLowAlgaeHeight};
    EXPECT_LT(Distance(seat, algae), 0.12) << field_constants::reef::kFaceNames[face];
  }
}

TEST(ArmSetpointTest, StationPoseLinesUpWithTheChute) {
  for (bool left : {true, false}) {
    const auto robot = scoring_targets::StationPose(left, sp::kStation.standoffM, false);
    const auto tip = ToField(robot, arm::CoralTip(sp::kStation.State()));
    const auto chute = reefscape::ChuteExits(false)[left ? 0 : 1];
    EXPECT_LT(Distance(tip, chute), 0.15) << (left ? "left" : "right");
  }
}

// At the station pose the end effector is right under the chute's lip, a centimetre or two off the
// station's face: the keep-out lets the robot stop there, and not much further in.
TEST(StationClearanceTest, TheRobotMayStopAtTheStationPoseAndNoFurtherIn) {
  for (bool red : {false, true}) {
    for (bool left : {true, false}) {
      const auto robot = scoring_targets::StationPose(left, sp::kStation.standoffM, red);
      const auto k =
          station_clearance::For(robot.X().value(), robot.Y().value(),
                                 robot.Rotation().Radians().value(), {sp::kStation.State()});
      const std::string which = std::string{red ? "red " : "blue "} + (left ? "left" : "right");
      ASSERT_TRUE(k.active) << which;
      EXPECT_LT(k.lo, k.gap) << which << ": the keep-out stops it short of the station pose";
      EXPECT_GT(k.lo, k.gap - 0.025) << which << ": it lets it in past where the arm touches";
    }
  }
}

// Turned, a corner of the plates comes nearer the face: the robot is kept further out.
TEST(StationClearanceTest, ATurnedRobotIsKeptFurtherOut) {
  const auto robot = scoring_targets::StationPose(false, sp::kStation.standoffM, false);
  const double x = robot.X().value(), y = robot.Y().value(),
               yaw = robot.Rotation().Radians().value();
  const auto straight = station_clearance::For(x, y, yaw, {sp::kStation.State()});
  for (double turn : {-5.0, 5.0}) {
    const auto turned =
        station_clearance::For(x, y, yaw + turn * arm::kDeg, {sp::kStation.State()});
    EXPECT_GT(turned.lo, straight.lo + 0.005) << turn << " deg";
  }
}

// The arm on its way to the station pose counts as soon as it is the goal: the robot slows for
// where the arm is going, not only for where it is.
TEST(StationClearanceTest, TheGoalPoseCountsBeforeTheArmIsThere) {
  const auto robot = scoring_targets::StationPose(true, sp::kStation.standoffM, false);
  const double x = robot.X().value(), y = robot.Y().value(),
               yaw = robot.Rotation().Radians().value();
  const auto stowed = station_clearance::For(x, y, yaw, {sp::kStow.State()});
  const auto going = station_clearance::For(x, y, yaw, {sp::kStow.State(), sp::kStation.State()});
  EXPECT_LT(stowed.lo, going.lo - 0.2);
}

TEST(StationClearanceTest, AwayFromTheStationsNothingIsKeptOut) {
  EXPECT_FALSE(station_clearance::For(8.77, 4.03, 0, {sp::kStation.State()}).active);
  // In the corner a station fills (behind its face): nothing to keep out from.
  EXPECT_FALSE(station_clearance::For(0.3, 0.3, 0, {sp::kStation.State()}).active);
}

TEST(ArmSetpointTest, StowedArmFitsInsideTheFramePerimeter) {
  const auto a = sp::kStow.State();
  EXPECT_LT(arm::ArmTopHeight(a), 0.6);
}

TEST(ArmSetpointTest, AlgaeSeatsAgainstBothWheelRows) {
  // The seat is where the ball touches both rows of flex wheels, squished by kAlgaeSquishM, on
  // the mouth side.
  for (const auto& [along, up] :
       {std::pair{arm::kAlgaeBottomRollerAlongM, arm::kAlgaeBottomRollerUpM},
        std::pair{arm::kAlgaeTopRollerAlongM, arm::kAlgaeTopRollerUpM}}) {
    const double d = std::hypot(arm::kAlgaeCenterAlongM - along, arm::kAlgaeCenterUpM - up);
    EXPECT_NEAR(d, arm::kAlgaeRadiusM + arm::kAlgaeWheelRadiusM - arm::kAlgaeSquishM, 0.001);
  }
  const double mx = (arm::kAlgaeBottomRollerAlongM + arm::kAlgaeTopRollerAlongM) / 2;
  const double mu = (arm::kAlgaeBottomRollerUpM + arm::kAlgaeTopRollerUpM) / 2;
  EXPECT_NEAR(std::atan2(arm::kAlgaeCenterUpM - mu, arm::kAlgaeCenterAlongM - mx),
              arm::kAlgaeMouthAngle, 0.002);
}

TEST(ArmSetpointTest, EveryPoseKeepsTheEndEffectorOffTheCarpetAndBumpers) {
  for (const auto& s :
       {sp::kStow, sp::kL1, sp::kL2, sp::kL3, sp::kL4, sp::kL2Back, sp::kL3Back, sp::kStation,
        sp::kGroundCoral, sp::kMarkPunch, sp::kAlgaeLow, sp::kAlgaeHigh}) {
    EXPECT_GE(arm::EndEffectorClearance(s.State(), false), 0.0) << s.name;
  }
  // Poses that hold an algae: the ball too.
  for (const auto& s :
       {sp::kStowAlgae, sp::kAlgaeStaged, sp::kProcessor, sp::kBarge, sp::kBargeBack}) {
    EXPECT_GE(arm::EndEffectorClearance(s.State(), true), 0.0) << s.name;
  }
  // Taking an algae off the carpet: the end effector clear of it, the ball's seat 1.6 cm lower
  // than a ball on the carpet sits (it is taken that much high, and seats as the arm lifts).
  EXPECT_GE(arm::EndEffectorClearance(sp::kAlgaeGround.State(), false), 0.0);
  EXPECT_NEAR(arm::AlgaeCenter(sp::kAlgaeGround.State()).z, arm::kAlgaeRadiusM - 0.016, 0.002);
}

// 2025 G415 / R105: nothing more than 18 in beyond the frame perimeter. Every pose the arm holds
// is inside it (the ground poses at it, to what the CAD outline is good for).
TEST(ArmSetpointTest, EveryPoseIsInsideTheExtensionLimit) {
  for (const auto& s :
       {sp::kStow, sp::kStowAlgae, sp::kL1, sp::kL2, sp::kL3, sp::kL4, sp::kL2Back, sp::kL3Back,
        sp::kL4Back, sp::kStation, sp::kGroundCoral, sp::kMarkPunch, sp::kAlgaeLow, sp::kAlgaeHigh,
        sp::kAlgaeGround, sp::kAlgaeStaged, sp::kBarge, sp::kBargeBack}) {
    const double reach = arm::ReachBeyondFrame(s.State());
    std::printf("%-13s %5.2f in\n", std::string(s.name).c_str(), reach / 0.0254);
    EXPECT_LE(reach, arm::kMaxReachM + arm::kReachToleranceM) << s.name;
    EXPECT_GE(arm::MaxLegalExtension(s.State().pivot, s.State().wrist, -arm::kReachToleranceM),
              s.extensionM)
        << s.name;
  }
  // KNOWN OVER: the processor pose. With the ball level at the opening the end effector is
  // 19.7 in out, and no pose that does that is inside the limit (the wrist axis is already 6 in
  // out with the pivot that low). This pins the number, so a change to it shows up here.
  EXPECT_NEAR(arm::ReachBeyondFrame(sp::kProcessor.State()) / 0.0254, 19.7, 0.1);
}

// The elevator's limit for a pivot and wrist angle is where the end effector's outline reaches
// the extension limit, on the side the elevator points to.
TEST(ArmKinematicsTest, MaxLegalExtensionPutsTheEndEffectorAtTheLimit) {
  for (double pivotDeg : {0.0, 20.0, 45.0, 70.0, 110.0, 135.0}) {
    for (double wristDeg : {-120.0, -90.0, -30.0, 0.0, 55.0}) {
      const double pivot = pivotDeg * arm::kDeg, wrist = wristDeg * arm::kDeg;
      const double e = arm::MaxLegalExtension(pivot, wrist);
      if (e <= 0 || e >= arm::kMaxExtensionM) {
        continue;  // over the limit with the elevator in, or never reaching it
      }
      EXPECT_NEAR(arm::ReachBeyondFrame({pivot, e, wrist}), arm::kMaxReachM, 1e-6)
          << pivotDeg << ", " << wristDeg;
    }
  }
  // The ground pose: at the limit with the elevator all the way in.
  EXPECT_NEAR(arm::MaxLegalExtension(0, -90 * arm::kDeg), 0.0, arm::kReachToleranceM);
}

TEST(ArmSetpointTest, StagedAlgaePoseTakesTheAlgaeOverItsCoral) {
  namespace fc = field_constants;
  const auto a = sp::kAlgaeStaged.State();
  // The ball seated at the staged algae from the line-up pose, for every mark and alliance.
  for (bool red : {false, true}) {
    for (double y : fc::staged::kY) {
      const frc::Pose2d mark =
          red ? fc::FlipRotational(
                    frc::Pose2d{units::meter_t{fc::staged::kX}, units::meter_t{y}, {}})
              : frc::Pose2d{units::meter_t{fc::staged::kX}, units::meter_t{y}, {}};
      const auto pose = scoring_targets::StagedAlgaePose(mark, red);
      ASSERT_TRUE(pose.has_value());
      const auto seat = ToField(*pose, arm::AlgaeCenter(a));
      EXPECT_LT(Distance(seat, {mark.X().value(), mark.Y().value(), fc::staged::kAlgaeHeight}),
                0.02);
    }
  }
  // Nothing of the end effector or elevator comes within 3 cm of the standing coral under it.
  const double coralX = arm::AlgaeCenter(a).x, coralTop = arm::kCoralLengthM;
  const double coralR = 2.25 * 0.0254;  // 4.5 in OD pipe
  const auto check = [&](arm::Point p) {
    const double dx = std::abs(p.x - coralX) - coralR, dz = p.z - coralTop;
    const double outside = dx > 0 && dz > 0 ? std::hypot(dx, dz) : std::max(dx, dz);
    EXPECT_GT(outside, 0.03) << "(" << p.x << ", " << p.z << ")";
  };
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); i++) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 8; k++) {
      const double t = k / 8.0;
      check(arm::EndEffectorPoint(a, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t));
    }
  }
  // The bumpers stay off the coral too.
  EXPECT_GT(coralX - coralR - arm::kBumperHalfLengthM, 0.05);
}

// CapsuleAt scans only the samples near z; it gives exactly what scanning every sample gives.
TEST(ReefClearanceTest, CapsuleAtMatchesAFullScan) {
  namespace rc = reef_clearance;
  const auto fullScan = [](const rc::Pipe& p, double rho, double z, double& lo, double& hi) {
    lo = std::numeric_limits<double>::infinity();
    hi = -lo;
    for (int k = 0; k <= 32; k++) {
      const double t = static_cast<double>(k) / 32;
      const double r = p.r0 + (p.r1 - p.r0) * t, zs = p.z0 + (p.z1 - p.z0) * t;
      const double dz = zs - z;
      if (std::abs(dz) > rho) {
        continue;
      }
      const double w = std::sqrt(rho * rho - dz * dz);
      lo = std::min(lo, r - w);
      hi = std::max(hi, r + w);
    }
    return lo <= hi;
  };
  int hits = 0;
  for (const auto& pipe : rc::kBranchPipes) {
    for (double rho : {rc::kPipeRadiusM, rc::kPipeRadiusM + rc::kMarginM, 0.2}) {
      for (int i = 0; i <= 2500; i++) {
        const double z = -0.1 + 2.1 * i / 2500;
        double lo = 0, hi = 0, wantLo = 0, wantHi = 0;
        const bool want = fullScan(pipe, rho, z, wantLo, wantHi);
        ASSERT_EQ(rc::detail::CapsuleAt(pipe, rho, z, lo, hi), want) << z;
        if (want) {
          hits++;
          ASSERT_EQ(lo, wantLo) << z;  // exactly: the same samples, the same arithmetic
          ASSERT_EQ(hi, wantHi) << z;
        }
      }
    }
  }
  EXPECT_GT(hits, 1000);
}

// A wrist turning at a pose may be at any angle of its turn: AddWristTurn blocks every gap the end
// effector blocks at any angle on the turn (with the pose at its start, for the elevator).
TEST(ReefClearanceTest, WristTurnCoversEveryAngleOnTheTurn) {
  namespace rc = reef_clearance;
  struct Turn {
    double from, to;  // deg
  };
  int checked = 0;
  for (const sp::Setpoint* s :
       {&sp::kStow, &sp::kL1, &sp::kL2, &sp::kL3, &sp::kL4, &sp::kL2Back, &sp::kL3Back,
        &sp::kL4Back, &sp::kAlgaeLow, &sp::kAlgaeHigh, &sp::kStation}) {
    for (const Turn turn :
         {Turn{-31.9, 0}, Turn{-158.2, 0}, Turn{42, 0}, Turn{0, -90}, Turn{60, -15}, Turn{-5, 3}}) {
      for (double toward : {1.0, -1.0}) {
        for (double algae : {-1.0, field_constants::reef::kHighAlgaeHeight}) {
          for (bool coral : {false, true}) {
            const rc::Facing f{toward, algae, coral};
            arm::ArmState a = s->State();
            a.wrist = turn.from * arm::kDeg;
            rc::Blocked swept;
            rc::AddPose(a, f, swept);
            rc::AddWristTurn(a, turn.to * arm::kDeg, f, swept);
            const double step = turn.to > turn.from ? 1.0 : -1.0;
            for (double deg = turn.from; (deg - turn.to) * step <= 0; deg += step) {
              arm::ArmState at = a;
              at.wrist = deg * arm::kDeg;
              rc::Blocked blocked;
              rc::AddPose(at, f, blocked);
              for (double gap = -0.2; gap <= 1.0; gap += 0.003) {
                if (rc::IsBlocked(blocked, gap)) {
                  checked++;
                  ASSERT_TRUE(rc::IsBlocked(swept, gap))
                      << s->name << " turn " << turn.from << " -> " << turn.to << " at " << deg
                      << " toward " << toward << " algae " << algae << " gap " << gap;
                }
              }
            }
          }
        }
      }
    }
  }
  EXPECT_GT(checked, 10000);
}

// The pivot counts as near its goal inside the band, and stays near until beyond it by the
// hysteresis; a new goal far away is not near however near the last one was.
TEST(SuperstructureTest, PivotNearHasHysteresis) {
  const double within = sp::kPivotNearDeg, far = within + (sp::kPivotFarDeg - sp::kPivotNearDeg);
  EXPECT_TRUE(Superstructure::PivotNear(false, within, within));
  EXPECT_FALSE(Superstructure::PivotNear(false, within + 0.5, within));
  EXPECT_TRUE(Superstructure::PivotNear(true, far, within));
  EXPECT_FALSE(Superstructure::PivotNear(true, far + 0.5, within));
  EXPECT_FALSE(Superstructure::PivotNear(true, 60, within));
}

// Every reef scoring pose is clear of the reef's pipes and base at the standoff it scores from
// (ReefClearance.h, the robot's keep-out), so the keep-out never stops the robot short of it.
TEST(ReefClearanceTest, ScoringPosesAreFreeAtTheirStandoff) {
  namespace rc = reef_clearance;
  namespace sp = arm_setpoints;
  struct Case {
    const sp::Setpoint* setpoint;
    double toward;  // +1: the reef in front, -1: behind
  };
  for (const Case& c : {Case{&sp::kL2, 1}, Case{&sp::kL3, 1}, Case{&sp::kL4, 1},
                        Case{&sp::kL2Back, -1}, Case{&sp::kL3Back, -1}, Case{&sp::kL4Back, -1}}) {
    rc::Blocked b;
    rc::AddPose(c.setpoint->State(), {c.toward, -1}, b, rc::kPoseMarginM);
    const double gap = c.setpoint->standoffM + scoring_targets::kContactGapM;
    const auto free = rc::FreeAround(b, gap);
    std::printf("%-8s gap %.3f free [%.3f, %.3f]\n", std::string(c.setpoint->name).c_str(), gap,
                free.lo, free.hi);
    EXPECT_FALSE(rc::IsBlocked(b, gap)) << c.setpoint->name;
  }
  // Stowed, the end effector reaches 0.28 m out past the front bumper, low (CAD stow): the
  // reef's base keeps the front that far off; nothing reaches past the back bumper.
  rc::Blocked front, back;
  rc::AddPose(sp::kStow.State(), {1, field_constants::reef::kHighAlgaeHeight}, front);
  rc::AddPose(sp::kStow.State(), {-1, field_constants::reef::kHighAlgaeHeight}, back);
  EXPECT_FALSE(rc::IsBlocked(back, 0.0));
  EXPECT_NEAR(rc::FreeAround(front, 1.0).lo, 0.30, 0.03);
}
