// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <string_view>

#include "subsystems/arm/ArmKinematics.h"

/**
 * Every arm pose the robot uses. Each was solved with arm::Solve from the field geometry
 * (FieldConstants.h) and the CAD geometry (ArmKinematics.h) for the robot standing where
 * ScoringTargets puts it: square to the target, bumpers kStandoff metres back from touching it.
 * ArmSetpointTest checks that each one still puts the coral or algae where it has to go, so change
 * them together with that test.
 */
namespace arm_setpoints {

struct Setpoint {
  std::string_view name;
  double pivotDeg;
  double extensionM;
  double wristDeg;
  /** Robot bumpers this far back from touching the reef / station / wall (m). */
  double standoffM;

  arm::ArmState State() const { return {pivotDeg * arm::kDeg, extensionM, wristDeg * arm::kDeg}; }
};

/** The CAD pose: elevator flat on its hardstops, end effector in line with it. */
inline constexpr Setpoint kStow{"STOW", 0.0, 0.0, 0.0, 0.0};
/** Holding an algae: tilted up a little so the ball sits over the bumper. */
inline constexpr Setpoint kStowAlgae{"STOW_ALGAE", 14.0, 0.0, 50.0, 0.0};

// Coral: the open end of the coral (where it leaves) just above and outside the branch tip, the
// coral pointing down the pipe, so the rollers push it straight onto the pipe.
/** L1: coral end over the trough, 0.62 m up, pointing 17 deg down. */
inline constexpr Setpoint kL1{"L1", 22.16, 0.021, 50.84, 0.20};
/** L2: coral 35 deg down, in line with the L2 pipe. */
inline constexpr Setpoint kL2{"L2", 42.02, 0.020, 12.98, 0.04};
/** L3: coral 35 deg down, in line with the L3 pipe. */
inline constexpr Setpoint kL3{"L3", 60.44, 0.263, -5.44, 0.0};
/** L4: coral 50 deg down, its end 1.5 cm over the post (elevator 8 mm from its soft limit). */
inline constexpr Setpoint kL4{"L4", 71.93, 0.800, -31.93, 0.0};

/**
 * The same levels over the back of the robot: the pivot past vertical, the robot's back bumper to
 * the reef. The pivot sits at the back of the frame, so these reach farther: L4 drops the coral
 * straight down onto the post.
 */
inline constexpr Setpoint kL2Back{"L2_BACK", 140.07, 0.029, -195.07, 0.20};
inline constexpr Setpoint kL3Back{"L3_BACK", 114.36, 0.298, -169.36, 0.0};
inline constexpr Setpoint kL4Back{"L4_BACK", 109.3, 0.801, -109.3, 0.0};

/**
 * Coral station, loaded over the back (the robot's back to the station, 0.36 m off it): the open
 * end points up at the chute. Over the front the wrist would have to fold back into the carriage.
 */
inline constexpr Setpoint kStation{"STATION", 134.05, 0.031, 57.95, 0.36};
/** Coral on the carpet: elevator flat and 0.15 m out, end effector hanging straight down, so a
 * coral lying in front of the robot (0.80 m ahead of its centre, pointing at it) passes between
 * the wheel stacks 7 cm off the carpet. */
inline constexpr Setpoint kGroundCoral{"GROUND_CORAL", 0.3, 0.15, -90.3, 0.0};

// Algae: centre of the ball.
inline constexpr Setpoint kAlgaeLow{"ALGAE_LOW", 27.15, 0.026, 1.85, 0.12};
inline constexpr Setpoint kAlgaeHigh{"ALGAE_HIGH", 67.66, 0.087, -67.66, 0.0};
/** Algae on the carpet or on a staged coral, 0.5 m beyond the bumper. */
inline constexpr Setpoint kAlgaeGround{"ALGAE_GROUND", 0.47, 0.034, -35.47, 0.30};
inline constexpr Setpoint kProcessor{"PROCESSOR", 0.30, 0.026, -19.30, 0.25};
/** Barge: elevator near vertical and fully up, rollers 55 deg up to fling the algae over the net.
 */
inline constexpr Setpoint kBarge{"BARGE", 88.0, 0.80, -33.0, 0.0};

/**
 * Elevator extension below which the pivot may swing (m): long pivot moves happen with the
 * elevator in, so the end effector never sweeps the field at full reach.
 */
inline constexpr double kSafeExtensionM = 0.12;
/** The pivot is "near" its goal inside this band (deg), and stops being near outside the wider one
 * (hysteresis, so the sequencer does not flicker at the edge). */
inline constexpr double kPivotNearDeg = 6.0;
inline constexpr double kPivotFarDeg = 10.0;

}  // namespace arm_setpoints
