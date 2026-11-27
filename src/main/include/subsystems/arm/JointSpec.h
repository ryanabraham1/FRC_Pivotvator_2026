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

/**
 * Everything about one joint's hardware, written out in its *Constants.h Spec(): every field is
 * set there (none has a default), so a reader sees each choice in one place.
 */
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
  /** Kraken X44 (else X60): the motor model the simulator uses. */
  bool krakenX44;
  /**
   * Field-oriented commutation for the configured Motion Magic profile, and for the per-request
   * profile (Dynamic Motion Magic: the pivot always, the wrist on the rear barge shot). FOC needs a
   * Phoenix Pro license on the real motors; without one those requests do not drive.
   */
  bool foc;
  bool dynamicProfileFoc;
  /** Position, velocity, profile, voltage and current signals. */
  units::hertz_t updateFrequency;
  /** Mechanism units: in position within {@code tolerance}, requests clamped to [min, max]. */
  double tolerance;
  double minPosition;
  double maxPosition;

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
