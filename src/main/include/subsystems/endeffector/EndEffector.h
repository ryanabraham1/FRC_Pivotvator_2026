// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <memory>

#include <frc/filter/Debouncer.h>

#include "logging/Logger.h"
#include "subsystems/endeffector/EndEffectorConstants.h"
#include "subsystems/endeffector/EndEffectorIO.h"

/**
 * Coral rollers and algae roller.
 * Coral: two CANranges just inside the ends of the coral path, which also stop the wheels (the
 * Talon's remote limits) when a coral coming in is centred. HasCoral(): both see it; it turns
 * false once both have seen nothing for kCoralGoneSeconds. CoralSeen(): either sees it.
 * Algae: latched from the roller stalling on the seated ball under hold voltage.
 */
class EndEffector {
 public:
  explicit EndEffector(std::unique_ptr<EndEffectorIO> io);
  EndEffector(const EndEffector&) = delete;
  EndEffector& operator=(const EndEffector&) = delete;

  /** Reads the sensors and updates possession. Call once per loop, before any request. */
  void Periodic();

  // Requests: one every loop.
  /** Coral and algae wheels; {@code coralIgnoreLimits} lets a coral out past the CANranges. */
  void SetVoltages(double coralVolts, double algaeVolts, bool coralIgnoreLimits = false);
  /** Both rollers to neutral (brake). Sent once: the Talons keep applying it. */
  void Off();

  bool HasCoral() const { return m_hasCoral; }
  bool HasAlgae() const { return m_hasAlgae; }
  /** Either CANrange sees a coral (one coming in, or held). */
  bool CoralSeen() const { return m_coralSeen; }
  /**
   * Which end a coral seen by only one CANrange is toward: +1 the open end, -1 the far end, 0 both
   * (or neither) see it.
   */
  int CoralSide() const { return m_coralSide; }
  const EndEffectorInputs& Inputs() const { return m_inputs; }

 private:
  struct Detector {
    frc::Debouncer stall{end_effector::kDetectSeconds, frc::Debouncer::DebounceType::kRising};
    frc::Debouncer free{end_effector::kReleaseSeconds, frc::Debouncer::DebounceType::kRising};
  };
  /** Updates one latch from its roller: commanded volts, measured roller rot/s, free rot/s at 12 V.
   */
  static void Update(Detector& d, bool& held, double volts, double velocity, double freeRps);
  void UpdateCoral();

  std::unique_ptr<EndEffectorIO> m_io;
  EndEffectorInputs m_inputs;
  double m_coralVolts = 0, m_algaeVolts = 0;
  bool m_neutral = false;
  bool m_hasCoral = false, m_hasAlgae = false;
  int m_coralSide = 0;
  Detector m_algaeDetector;
  frc::Debouncer m_coralGoneDebouncer{end_effector::kCoralGoneSeconds,
                                      frc::Debouncer::DebounceType::kRising};
  bool m_coralSeen = false;

  logging::InputsLogger m_inputsLog{"EndEffector"};
  logging::Output<bool> m_hasCoralLog{"EndEffector/HasCoral"};
  logging::Output<bool> m_hasAlgaeLog{"EndEffector/HasAlgae"};
  logging::Output<bool> m_coralSeenLog{"EndEffector/CoralSeen"};
  logging::Output<double> m_coralVoltsLog{"EndEffector/reqCoralVolts"};
  logging::Output<double> m_algaeVoltsLog{"EndEffector/reqAlgaeVolts"};
};
