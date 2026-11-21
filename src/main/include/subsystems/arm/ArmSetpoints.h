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

/** Folded up inside the frame perimeter: elevator flat, rollers pointing up. */
inline constexpr Setpoint kStow{"STOW", 0.0, 0.0, 90.0, 0.0};
/** Holding an algae: tilted up a little so the ball sits over the bumper. */
inline constexpr Setpoint kStowAlgae{"STOW_ALGAE", 14.0, 0.0, 50.0, 0.0};

// Coral, leading end onto the branch tip (L2-L4) or over the trough (L1).
/** L1: coral end over the trough, 0.62 m up, tilted 32 deg down (the robot stands well back: the
 * pivot is at the back of the frame, so the arm cannot reach this close at this height). */
inline constexpr Setpoint kL1{"L1", 36.17, 0.023, -68.17, 0.46};
/** L2: coral 45 deg down onto the L2 tip (pipe at 35 deg). */
inline constexpr Setpoint kL2{"L2", 66.58, 0.022, -111.58, 0.08};
/** L3: coral 35 deg down, along the L3 pipe. */
inline constexpr Setpoint kL3{"L3", 79.05, 0.288, -114.05, 0.0};
/** L4: coral 17 deg down over the top of the L4 post (the elevator 3.5 cm from its top stop). */
inline constexpr Setpoint kL4{"L4", 82.87, 0.778, -99.87, 0.0};

/** Coral station: rollers 59 deg up, lined up with the chute, 0.10 m off the station face. */
inline constexpr Setpoint kStation{"STATION", 32.12, 0.021, 26.88, 0.10};
/** Coral off the carpet: rollers 66 deg down, leading end 2 cm above the carpet. */
inline constexpr Setpoint kGroundCoral{"GROUND_CORAL", 7.24, 0.023, -73.24, 0.0};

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
