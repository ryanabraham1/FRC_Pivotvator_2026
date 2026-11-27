// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <string>
#include <vector>

#include <units/frequency.h>
#include <ctre/phoenix6/TalonFX.hpp>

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

/** One joint: its motors (a leader and followers on one configuration) and its travel. */
struct JointSpec {
  std::string name;
  int leaderId = 0;
  struct Follower {
    int id;
    /** Turns opposite to the leader. */
    bool opposed;
  };
  std::vector<Follower> followers;
  ctre::phoenix6::configs::TalonFXConfiguration config;
  bool krakenX44 = false;
  bool useFoc = false;
  units::hertz_t updateFrequency = 100_Hz;
  /** Mechanism units: in position within {@code tolerance}, requests clamped to [min, max]. */
  double tolerance = 0.0;
  double minPosition = 0.0;
  double maxPosition = 0.0;

  /**
   * Followers get the same configuration without the soft limits: an opposed follower's own
   * position counts the other way, so the leader's limits would block it (and it would brake
   * against the leader). The leader enforces the limits for the whole joint.
   */
  ctre::phoenix6::configs::TalonFXConfiguration FollowerConfig() const {
    auto c = config;
    c.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
    c.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
    return c;
  }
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
