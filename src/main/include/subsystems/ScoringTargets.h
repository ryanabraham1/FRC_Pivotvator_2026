// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <optional>
#include <string>

#include <frc/geometry/Pose2d.h>

#include "subsystems/Superstructure.h"

/**
 * Where the robot stands to do what the superstructure's goal is set up for: square to a reef
 * branch, a reef face (algae), a coral station, the processor or the barge, with its bumpers the
 * goal's standoff back from touching (ArmSetpoints.h). Blue-origin field frame, for either
 * alliance. The autos are built from the same poses (tools/mayhem/README.md).
 */
namespace scoring_targets {

/** Bumpers stop this far short of touching (m), so contact never loads the reef or the wall. */
inline constexpr double kContactGapM = 0.02;
inline constexpr double kBumperHalfM = 0.813 / 2;

/** Branch {@code left} (the robot's left when facing the face) of {@code face} (0..5, AB..KL). */
frc::Pose2d BranchPose(int face, bool left, double standoff, bool red, bool back = false);
/** Facing the centre of {@code face}. */
frc::Pose2d FacePose(int face, double standoff, bool red);
frc::Pose2d StationPose(bool leftStation, double standoff, bool red);
frc::Pose2d ProcessorPose(double standoff, bool red);
/** Barge throw spot at the robot's y, kept inside this alliance's net. */
frc::Pose2d BargePose(const frc::Pose2d& robot, bool red);

struct Target {
  frc::Pose2d pose;
  std::string name;
  /** The robot backs in (its back to the reef / station): the approach is ahead of the pose. */
  bool backIn = false;
};
/** The target for {@code goal}, nearest to {@code robot}; empty when the goal has none. */
std::optional<Target> For(Superstructure::Goal goal, bool hasCoral, const frc::Pose2d& robot,
                          bool red, bool back = false);
/** True when the robot's back points more toward this alliance's reef than its front. */
bool ReefIsBehind(const frc::Pose2d& robot, bool red);
/** Gap between the robot's bumpers and the nearest reef face (m; the hexagon, not its centre). */
double ReefBumperGap(const frc::Pose2d& robot, bool red);
/**
 * The pivot can swing without the arm reaching the reef (or a reef algae): the bumpers at least
 * this far from the reef, or the reef behind the robot (front-side swings only reach forward).
 */
inline constexpr double kReefSwingGapM = 0.43;

}  // namespace scoring_targets
