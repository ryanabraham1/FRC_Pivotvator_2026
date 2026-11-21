// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <memory>

#include <frc/Timer.h>
#include <frc/filter/Debouncer.h>

#include "logging/Logger.h"
#include "subsystems/endeffector/EndEffectorConstants.h"
#include "subsystems/endeffector/EndEffectorIO.h"
#include "utils/DisableSubsystem.h"

/**
 * Coral rollers and algae roller, with possession read from the rollers themselves (see
 * EndEffectorConstants.h). HasCoral()/HasAlgae() latch: they only change while voltage is applied,
 * so a piece held with the hold voltage stays "held".
 */
class EndEffector : public DisableSubsystem {
 public:
  EndEffector(bool enabled, std::unique_ptr<EndEffectorIO> io);

  void Periodic() override;

  // Requests: call every loop.
  void SetVoltages(double coralVolts, double algaeVolts);
  void Off();

  bool HasCoral() const { return m_hasCoral; }
  bool HasAlgae() const { return m_hasAlgae; }
  /** The robot starts the match with a coral (auto preload); confirmed by the next stall. */
  void AssumeCoralPreload();
  const EndEffectorIOInputs& Inputs() const { return m_inputs; }

 private:
  struct Detector {
    frc::Debouncer stall{end_effector::kDetectSeconds, frc::Debouncer::DebounceType::kRising};
    frc::Debouncer free{end_effector::kReleaseSeconds, frc::Debouncer::DebounceType::kRising};
  };
  /** Updates one latch from its roller: commanded volts, measured roller rot/s, free rot/s at 12 V.
   */
  static void Update(Detector& d, bool& held, double volts, double velocity, double freeRps);

  std::unique_ptr<EndEffectorIO> m_io;
  EndEffectorIOInputs m_inputs;
  double m_coralVolts = 0, m_algaeVolts = 0;
  bool m_hasCoral = false, m_hasAlgae = false;
  Detector m_coralDetector, m_algaeDetector;
  bool m_preloadPending = false;
  frc::Timer m_preloadTimer;

  logging::InputsLogger m_inputsLog{"EndEffector"};
  logging::Output<bool> m_hasCoralLog{"EndEffector/HasCoral"};
  logging::Output<bool> m_hasAlgaeLog{"EndEffector/HasAlgae"};
  logging::Output<double> m_coralVoltsLog{"EndEffector/reqCoralVolts"};
  logging::Output<double> m_algaeVoltsLog{"EndEffector/reqAlgaeVolts"};
};
