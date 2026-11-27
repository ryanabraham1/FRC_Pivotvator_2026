// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <optional>

#include <frc/geometry/Pose2d.h>

#include "subsystems/Superstructure.h"

/**
 * Which end of the robot the arm scores out of, and whether a ground algae is the one on a staged
 * coral: rules that depend on where the robot is and what the driver holds, not on the arm.
 * Pure functions; RobotContainer applies them each loop (Superstructure::SetBackSide,
 * SetStagedAlgae).
 */
namespace scoring_side {

/** Within about 10 degrees of sideways to the net the barge side does not change (cos 80 deg). */
inline constexpr double kBargeSideDeadband = 0.17;

struct Inputs {
  Superstructure::Goal goal;
  /** The goal the side was last chosen for: a different goal is a new choice. */
  Superstructure::Goal chosenFor;
  bool backSideNow;
  bool autoRunning;
  /** What the auto asked for (prepL4Back, bargeBack, ...). */
  bool autoBackSide;
  /** Barge only: the driver is aligning or scoring, so the side must not flip under them. */
  bool aimingOrScoring;
  frc::Pose2d robot;
  bool red;
};

/**
 * The side to score from, or empty to keep the one there is.
 *  - L2-L4: over the back if the reef is behind the robot when the level is picked, then kept
 *    (the arm never flips while lining up). Autos say which side they want.
 *  - Barge: the end that faces the net, with a deadband around sideways; held while aiming or
 *    scoring. Autos say which side.
 *  - Anything else: the front.
 */
std::optional<bool> BackSide(const Inputs& in);

/**
 * Ground algae taken off a staged coral (its algae, not the carpet's): set once the driver lines
 * up on one (right bumper with a target), kept for the rest of that intake so letting go of the
 * bumper never lowers the end effector onto the coral, cleared with any other goal. Empty: keep.
 */
std::optional<bool> StagedAlgae(Superstructure::Goal goal, bool autoRunning, bool aligning);

}  // namespace scoring_side
