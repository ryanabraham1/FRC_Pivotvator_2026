// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/ScoringTargets.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "FieldConstants.h"

namespace scoring_targets {
namespace fc = field_constants;
namespace sp = arm_setpoints;
using Goal = Superstructure::Goal;

namespace {
frc::Pose2d Make(double x, double y, double heading) {
  return {units::meter_t{x}, units::meter_t{y}, frc::Rotation2d{units::radian_t{heading}}};
}
/** Field-frame pose of a blue element, flipped for red. */
frc::Pose2d ForAlliance(const frc::Pose2d& blue, bool red) {
  return red ? fc::FlipRotational(blue) : blue;
}
double Distance(const frc::Pose2d& a, const frc::Pose2d& b) {
  return a.Translation().Distance(b.Translation()).value();
}
}  // namespace

frc::Pose2d BranchPose(int face, bool left, double standoff, bool red, bool back) {
  const double psi = fc::reef::FaceNormal(face, false);
  const double d = fc::reef::kFaceApothem + kBumperHalfM + kContactGapM + standoff;
  const double side = left ? 1.0 : -1.0;
  // Facing the reef (heading psi + pi), the robot's left is (sin psi, -cos psi).
  const double x =
      fc::reef::kCenterX + d * std::cos(psi) + side * fc::reef::kBranchHalfSpacing * std::sin(psi);
  const double y =
      fc::reef::kCenterY + d * std::sin(psi) - side * fc::reef::kBranchHalfSpacing * std::cos(psi);
  // Back side: same spot, the robot's back to the reef.
  return ForAlliance(Make(x, y, back ? psi : psi + std::numbers::pi), red);
}

bool ReefIsBehind(const frc::Pose2d& robot, bool red) {
  const frc::Translation2d toReef =
      (fc::reef::Center(red) - robot.Translation()).RotateBy(-robot.Rotation());
  return toReef.X().value() < 0;
}

double ReefBumperGap(const frc::Pose2d& robot, bool red) {
  const frc::Translation2d d = robot.Translation() - fc::reef::Center(red);
  double out = -std::numeric_limits<double>::infinity();
  for (int face = 0; face < fc::reef::kFaces; face++) {
    const double n = fc::reef::FaceNormal(face, red);
    out = std::max(out, d.X().value() * std::cos(n) + d.Y().value() * std::sin(n));
  }
  return out - fc::reef::kFaceApothem - kBumperHalfM;
}

int NearestReefFace(const frc::Pose2d& robot, bool red) {
  const frc::Translation2d d = robot.Translation() - fc::reef::Center(red);
  int best = 0;
  double out = -std::numeric_limits<double>::infinity();
  for (int face = 0; face < fc::reef::kFaces; face++) {
    const double n = fc::reef::FaceNormal(face, red);
    const double r = d.X().value() * std::cos(n) + d.Y().value() * std::sin(n);
    if (r > out) {
      out = r;
      best = face;
    }
  }
  return best;
}

frc::Pose2d FacePose(int face, double standoff, bool red) {
  const double psi = fc::reef::FaceNormal(face, false);
  const double d = fc::reef::kFaceApothem + kBumperHalfM + kContactGapM + standoff;
  return ForAlliance(Make(fc::reef::kCenterX + d * std::cos(psi),
                          fc::reef::kCenterY + d * std::sin(psi), psi + std::numbers::pi),
                     red);
}

frc::Pose2d StationPose(bool leftStation, double standoff, bool red) {
  namespace st = fc::station;
  const double ax = leftStation ? st::kLeftFaceAX : st::kRightFaceAX;
  const double ay = leftStation ? st::kLeftFaceAY : st::kRightFaceAY;
  const double bx = leftStation ? st::kLeftFaceBX : st::kRightFaceBX;
  const double by = leftStation ? st::kLeftFaceBY : st::kRightFaceBY;
  const double length = std::hypot(bx - ax, by - ay);
  // Normal into the field (positive x).
  double nx = (by - ay) / length, ny = -(bx - ax) / length;
  if (nx < 0) {
    nx = -nx;
    ny = -ny;
  }
  const double d = kBumperHalfM + kContactGapM + standoff;
  // The robot's back to the station: it loads over the back.
  return ForAlliance(Make((ax + bx) / 2 + nx * d, (ay + by) / 2 + ny * d, std::atan2(ny, nx)), red);
}

frc::Pose2d ProcessorPose(double standoff, bool red) {
  const double d = kBumperHalfM + kContactGapM + standoff;
  return ForAlliance(Make(fc::processor::kBlueX, fc::processor::kBlueY + d, -std::numbers::pi / 2),
                     red);
}

frc::Pose2d BargePose(const frc::Pose2d& robot, bool red, bool back) {
  // The rear shot releases farther from the robot center, so line up farther from the net.
  constexpr double kFrontStandoff = 0.764;
  constexpr double kRearStandoff = 1.024;
  const frc::Pose2d asBlue = red ? fc::FlipRotational(robot) : robot;
  const double y = std::clamp(asBlue.Y().value(), fc::barge::kBlueNetMinY + 0.45,
                              fc::barge::kBlueNetMaxY - 0.45);
  return ForAlliance(Make(fc::barge::kNetX - (back ? kRearStandoff : kFrontStandoff), y,
                          back ? std::numbers::pi : 0.0),
                     red);
}

std::optional<frc::Pose2d> StagedAlgaePose(const frc::Pose2d& robot, bool red) {
  std::optional<frc::Pose2d> best;
  double bestDistance = kStagedAlgaeRangeM;
  for (double y : fc::staged::kY) {
    // Coming from the reef side, facing the alliance wall: the ball straight ahead.
    const frc::Pose2d p =
        ForAlliance(Make(fc::staged::kX + sp::kAlgaeStagedReachM, y, std::numbers::pi), red);
    const double d = Distance(p, robot);
    if (d < bestDistance) {
      bestDistance = d;
      best = p;
    }
  }
  return best;
}

std::optional<Target> For(Goal goal, bool hasCoral, const frc::Pose2d& robot, bool red, bool back) {
  const auto nearestBranch = [&](const sp::Setpoint& level) {
    Target best{robot, ""};
    double bestDistance = std::numeric_limits<double>::infinity();
    for (int face = 0; face < fc::reef::kFaces; face++) {
      for (bool left : {true, false}) {
        const frc::Pose2d p = BranchPose(face, left, level.standoffM, red, back);
        const double d = Distance(p, robot);
        if (d < bestDistance) {
          bestDistance = d;
          best = {p,
                  std::string{fc::reef::kFaceNames[face]} + (left ? " left " : " right ") +
                      std::string{level.name},
                  back};
        }
      }
    }
    return best;
  };
  const auto nearestFace = [&](const sp::Setpoint& level) {
    Target best{robot, ""};
    double bestDistance = std::numeric_limits<double>::infinity();
    for (int face = 0; face < fc::reef::kFaces; face++) {
      const frc::Pose2d p = FacePose(face, level.standoffM, red);
      const double d = Distance(p, robot);
      if (d < bestDistance) {
        bestDistance = d;
        best = {p, std::string{fc::reef::kFaceNames[face]} + " " + std::string{level.name}};
      }
    }
    return best;
  };
  switch (goal) {
    case Goal::PREP_L1:
    case Goal::PREP_L2:
    case Goal::PREP_L3:
    case Goal::PREP_L4:
      return nearestBranch(Superstructure::SetpointFor(goal, back));
    case Goal::STOW:
      // Nothing to line up for until a level is picked: stowed, the end effector reaches 28 cm past
      // the bumper and would go into the reef.
      return std::nullopt;
    case Goal::INTAKE_ALGAE_LOW:
    case Goal::INTAKE_ALGAE_HIGH:
      return nearestFace(Superstructure::SetpointFor(goal));
    case Goal::INTAKE_STATION: {
      const frc::Pose2d left = StationPose(true, sp::kStation.standoffM, red);
      const frc::Pose2d right = StationPose(false, sp::kStation.standoffM, red);
      return Distance(left, robot) < Distance(right, robot) ? Target{left, "Left station", true}
                                                            : Target{right, "Right station", true};
    }
    case Goal::INTAKE_ALGAE_GROUND:
      // Right bumper: the nearest staged coral's algae (the carpet has no fixed spot).
      if (const auto p = StagedAlgaePose(robot, red)) {
        return Target{*p, "Staged algae"};
      }
      return std::nullopt;
    case Goal::PREP_PROCESSOR:
      return Target{ProcessorPose(sp::kProcessor.standoffM, red), "Processor"};
    case Goal::PREP_BARGE:
      return Target{BargePose(robot, red, back), back ? "Barge rear" : "Barge", back};
    default:
      return std::nullopt;
  }
}

}  // namespace scoring_targets
