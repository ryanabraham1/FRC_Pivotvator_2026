// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

struct EndEffectorIOInputs {
  /** Roller rot/s; positive pulls a piece in. */
  double coralVelocity = 0.0;
  double coralVoltage = 0.0;
  double coralStatorCurrent = 0.0;
  double algaeVelocity = 0.0;
  double algaeVoltage = 0.0;
  double algaeStatorCurrent = 0.0;
};

class EndEffectorIO {
 public:
  virtual ~EndEffectorIO() = default;
  virtual void UpdateInputs(EndEffectorIOInputs& inputs) {}
  virtual void SetCoralVoltage(double volts) {}
  virtual void SetAlgaeVoltage(double volts) {}
  virtual void Off() {}
};
