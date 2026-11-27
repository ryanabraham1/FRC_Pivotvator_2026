// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

/** What the rollers and their sensors report each loop. */
struct EndEffectorInputs {
  /** Roller rot/s; positive pulls a piece in. */
  double coralVelocity = 0.0;
  double coralVoltage = 0.0;
  double coralStatorCurrent = 0.0;
  /** Coral roller position (roller rotations; positive pulls in). */
  double coralPosition = 0.0;
  /** The coral CANranges at the open and far ends: distance to what each sees (m), and validity. */
  double coralOpenRangeM = 0.0;
  double coralFarRangeM = 0.0;
  bool coralRangesValid = false;
  double algaeVelocity = 0.0;
  double algaeVoltage = 0.0;
  double algaeStatorCurrent = 0.0;
};

/** The roller motors and coral CANranges: real (EndEffectorIOTalonFX) or simulated. */
class EndEffectorIO {
 public:
  virtual ~EndEffectorIO() = default;
  virtual void UpdateInputs(EndEffectorInputs& inputs) = 0;
  /**
   * Coral wheels at {@code volts}. The CANrange limits stop a coral coming in at the middle unless
   * {@code ignoreLimits} (scoring and ejecting push it out past them).
   */
  virtual void SetCoralVoltage(double volts, bool ignoreLimits) = 0;
  virtual void SetAlgaeVoltage(double volts) = 0;
  virtual void Off() = 0;
};
