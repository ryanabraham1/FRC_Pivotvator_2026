// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include "subsystems/arm/JointSpec.h"

/** What a position-controlled joint (pivot, elevator, wrist) reports each loop. */
struct JointInputs {
  /** Mechanism units (rotations, or metres for the elevator). */
  double position = 0.0;
  double velocity = 0.0;
  /** Motion Magic's current setpoint (the profile, not the goal). */
  double profilePosition = 0.0;
  double leaderVoltage = 0.0;
  /** Summed over every motor of the joint. */
  double statorCurrent = 0.0;
  double supplyCurrent = 0.0;
};

/** The motors of a joint: real Talons (JointIOTalonFX) or the same Talons simulated (JointIOSim).
 */
class JointIO {
 public:
  virtual ~JointIO() = default;
  virtual void UpdateInputs(JointInputs& inputs) = 0;
  /**
   * Motion Magic to {@code position} with {@code feedforwardVolts} added (gravity). With
   * {@code cruise} and {@code acceleration} > 0 (mechanism units / s, / s^2), this request's own
   * profile (Dynamic Motion Magic) instead of the configured one.
   */
  virtual void SetPosition(double position, double feedforwardVolts, double cruise,
                           double acceleration) = 0;
  virtual void Off() = 0;
  virtual void ResetPosition(double position) = 0;
};
