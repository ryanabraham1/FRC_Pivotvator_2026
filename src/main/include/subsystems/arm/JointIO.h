// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <string>
#include <utility>
#include <vector>

#include <ctre/phoenix6/TalonFX.hpp>

namespace sim {
enum class Mechanism;
}

/** What a position-controlled joint (pivot, elevator, wrist) reports each loop. */
struct JointIOInputs {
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

/** The motors of one joint: a leader and its followers, on one configuration. */
struct JointHardware {
  std::string name;
  int leaderId = 0;
  /** CAN ID, and whether that follower turns opposite to the leader. */
  std::vector<std::pair<int, bool>> followers;
  ctre::phoenix6::configs::TalonFXConfiguration config;
  bool useFoc = false;
  int configRetries = 5;
  units::hertz_t updateFrequency = 100_Hz;
  /** Simulation only: which plant the motors drive, and the motor model. */
  sim::Mechanism mechanism;
  bool krakenX44 = false;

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

class JointIO {
 public:
  virtual ~JointIO() = default;
  virtual void UpdateInputs(JointIOInputs& inputs) {}
  /** Motion Magic to {@code position} with {@code feedforwardVolts} added (gravity). */
  /**
   * Motion Magic to {@code position}. With {@code acceleration} > 0 (mechanism units / s^2), this
   * request's own cruise and acceleration (Dynamic Motion Magic) instead of the configured ones.
   */
  virtual void SetPosition(double position, double feedforwardVolts, double cruise = 0,
                           double acceleration = 0) {}
  virtual void SetVoltage(double volts) {}
  virtual void Off() {}
  virtual void ResetPosition(double position) {}
};
