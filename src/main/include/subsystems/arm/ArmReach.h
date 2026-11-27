// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include "subsystems/arm/ArmKinematics.h"

/**
 * 2025 G415 / R105: nothing more than 18 in beyond the frame perimeter (arm::kMaxReachM). Each
 * loop this works out where the elevator and wrist may go next so the end effector stays inside.
 *
 * The elevator is the joint that takes the end effector out, so it is held to what the pivot and
 * wrist allow: where they are now, where the pivot will be in a moment
 * (arm_setpoints::kReachLookaheadS), and across the wrist's next stretch toward its target. The
 * wrist only turns as far as fits with the elevator and pivot where they are: it waits for the
 * elevator to come in and for the pivot to swing to where the turn fits. With the elevator in and
 * the pivot flat, arrived, or on its way to nowhere the turn fits, there is nothing to wait for,
 * and the wrist goes. Turning down to a ground pose and back up, the end effector's far corner
 * sweeps 19.5 in out by the CAD outline, for about a tenth of a second. No order of the joints
 * avoids that: the wrist axis is 6 in outside the frame with the pivot down, and the corner is
 * 13 in from it.
 *
 * Pure: no robot state. Superstructure::ApplyArm calls it and sends the result to the joints.
 */
namespace arm_reach {

/** The wrist's turn is checked in steps of this (deg). */
inline constexpr double kWristStepDeg = 2.0;
/** Points along the pivot's way where a blocked turn might fit. */
inline constexpr int kTurnFitSamples = 6;
/** Least-reach search around the wrist target: +/- this many steps of kWristStepDeg. */
inline constexpr int kLeastReachSteps = 20;
/** A nearby wrist angle replaces the target only if it reaches at least this much less (m). */
inline constexpr double kLeastReachGainM = 0.002;
/** The elevator's limit is checked at this many points across the wrist's next stretch. */
inline constexpr int kStretchSamples = 4;
/** Rear barge: the elevator stays at the high-algae height until the loaded wrist is within this
 * of its goal (deg), so it turns up before the carriage rises. */
inline constexpr double kRearBargeWristDeg = 18.0;

struct Request {
  /** The arm as measured (rad, m). */
  arm::ArmState now;
  /** Pivot velocity (rad/s), for where it will be in a moment. */
  double pivotVelocity;
  /** Where the pivot is going (rad), and where the elevator (m) and wrist (rad) are asked to. */
  double pivotTarget;
  double extension;
  double wristTarget;
  /** The goal pose's wrist (rad); only the rear barge reads it. */
  double goalWrist;
  bool rearBarge;
  bool holdingAlgae;
};

struct Plan {
  /** What to command this loop: the elevator (m, inside the limit) and the wrist (rad). */
  double extension;
  double wrist;
};

Plan Next(const Request& request);

}  // namespace arm_reach
