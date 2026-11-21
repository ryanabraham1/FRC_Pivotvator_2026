// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <cmath>
#include <numbers>

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Rotation2d.h>

#include "subsystems/swerve/generated/TunerConstants.h"

namespace swerve_constants {

inline constexpr double deadbandMultiplier = 0.15;
inline constexpr double MaxSpeed = TunerConstants::kSpeedAt12Volts.value();
inline constexpr double MaxAngularRate = 1.5 * std::numbers::pi;
inline constexpr double SlowMaxSpeed = MaxSpeed * 0.3;
inline constexpr double SlowMaxAngular = MaxAngularRate * 0.3;
inline constexpr double SuperSlowMaxSpeed = MaxSpeed * 0.15;

/**
 * Driving with the arm up: the top speed and acceleration fall as the arm rises, so the robot does
 * not tip (the CoM climbs from 0.14 m to ~0.45 m at L4). Full speed below kArmHeightFullSpeed,
 * kArmUpSpeedFraction of it at kArmHeightSlow and above.
 */
namespace arm_up {
inline constexpr double kArmHeightFullSpeed = 0.75;
inline constexpr double kArmHeightSlow = 1.9;
inline constexpr double kArmUpSpeedFraction = 0.35;
inline constexpr double kArmUpAccelFraction = 0.35;
/** Driver translation slew limit with the arm down (m/s^2). */
inline constexpr double kMaxDriverAccel = 9.0;
}  // namespace arm_up

/** Auto-align (right bumper): PID straight to the target pose. */
namespace align {
inline constexpr double kTranslationKP = 6.0;
inline constexpr double kRotationKP = 5.0;
inline constexpr double kMaxSpeed = 3.0;
inline constexpr double kMaxOmega = 4.0;
/** Braking used to plan the stop at the target (m/s^2): well inside the anti-tip limit (6+ m/s^2
 * even with the arm at L2-L3) and the carpet's grip. */
inline constexpr double kBrakeAccel = 5.0;
/** Off the target's lane (sideways more than this, or past it), go to a point this far straight
 * out from the target first. */
inline constexpr double kLaneHalfWidth = 0.12;
inline constexpr double kApproachDistance = 0.6;
/** Until the arm reaches its goal, the align waits this far back from the target (m). */
inline constexpr double kArmWaitDistance = 0.45;
/** Within this of the target with the arm set, the align commits to it (m). */
inline constexpr double kCommitDistance = 0.05;
}  // namespace align

}  // namespace swerve_constants
