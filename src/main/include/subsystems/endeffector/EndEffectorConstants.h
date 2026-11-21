// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <units/current.h>
#include <units/frequency.h>
#include <units/time.h>
#include <ctre/phoenix6/TalonFX.hpp>

/**
 * The end effector on the wrist (CAD "03. Wrist Assembly"):
 *  - coral rollers: two Kraken X44s (CAD x +/-0.128, mirrored) each through 12t:40t and 14t:40t
 *    spur stages to a 1/2 in ThunderHex with two 4 in compliant wheels; the coral rides between the
 *    left and right wheel stacks. 40/12 x 40/14 = 9.52 : 1.
 *  - algae roller: one Kraken X60 (CAD top centre) through 12t:52t spurs and a 14t:22t #25 chain
 *    to the 12.375 in shaft of nine 2 in flex wheels across the top. 52/12 x 22/14 = 6.81 : 1.
 * Positive voltage pulls a piece in. Mechanism velocity is roller rotations per second.
 *
 * The CAD has no game-piece sensors, so possession is read from the rollers: with hold voltage
 * applied a seated piece stalls them (velocity far below the free speed for that voltage), and an
 * empty end effector spins freely.
 */
namespace end_effector {

inline constexpr int kCoralLeaderId = 27;
inline constexpr int kCoralFollowerId = 28;
inline constexpr bool kCoralFollowerOpposed = true;
inline constexpr int kAlgaeMotorId = 29;

inline constexpr double kCoralGearRatio = (40.0 / 12.0) * (40.0 / 14.0);
inline constexpr double kAlgaeGearRatio = (52.0 / 12.0) * (22.0 / 14.0);
inline constexpr double kCoralWheelRadiusM = 2.0 * 0.0254;
inline constexpr double kAlgaeWheelRadiusM = 1.0 * 0.0254;
/** Free speed of each roller at 12 V [roller rot/s]: Kraken X44 7758 rpm, X60 6000 rpm. */
inline constexpr double kCoralFreeRps = 7758.0 / 60.0 / kCoralGearRatio;
inline constexpr double kAlgaeFreeRps = 6000.0 / 60.0 / kAlgaeGearRatio;

inline constexpr bool kUseFOC = false;
inline constexpr int kFlashConfigRetries = 5;
inline constexpr units::hertz_t kUpdateFrequency = 100_Hz;

// Roller voltages [V].
inline constexpr double kCoralStationIntakeVolts = 7.0;
inline constexpr double kCoralGroundIntakeVolts = 9.0;
inline constexpr double kCoralHoldVolts = 1.0;
inline constexpr double kCoralScoreVolts = -6.0;
inline constexpr double kCoralL1ScoreVolts = -3.0;
inline constexpr double kAlgaeIntakeVolts = 10.0;
inline constexpr double kAlgaeHoldVolts = 1.0;
inline constexpr double kAlgaeProcessorVolts = -6.0;
inline constexpr double kAlgaeBargeVolts = -12.0;
inline constexpr double kEjectVolts = -8.0;

/**
 * Possession: the rollers count as stalled on a piece below this fraction of their free speed at
 * the applied voltage, after kDetectSeconds; they count as free above kReleaseFraction after
 * kReleaseSeconds.
 */
inline constexpr double kStallFraction = 0.25;
inline constexpr double kReleaseFraction = 0.55;
inline constexpr double kMinDetectVolts = 0.6;
inline constexpr units::second_t kDetectSeconds = 0.08_s;
inline constexpr units::second_t kReleaseSeconds = 0.25_s;
/** A preload (auto start) must be confirmed by a stall within this long, or it is forgotten. */
inline constexpr units::second_t kPreloadConfirmSeconds = 0.5_s;

inline ctre::phoenix6::configs::TalonFXConfiguration CoralMotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      .WithCurrentLimits(configs::CurrentLimitsConfigs{}
                             .WithStatorCurrentLimitEnable(true)
                             .WithStatorCurrentLimit(40_A)
                             .WithSupplyCurrentLimitEnable(true)
                             .WithSupplyCurrentLimit(30_A))
      .WithFeedback(configs::FeedbackConfigs{}.WithSensorToMechanismRatio(kCoralGearRatio));
}

inline ctre::phoenix6::configs::TalonFXConfiguration AlgaeMotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      .WithCurrentLimits(configs::CurrentLimitsConfigs{}
                             .WithStatorCurrentLimitEnable(true)
                             .WithStatorCurrentLimit(60_A)
                             .WithSupplyCurrentLimitEnable(true)
                             .WithSupplyCurrentLimit(40_A))
      .WithFeedback(configs::FeedbackConfigs{}.WithSensorToMechanismRatio(kAlgaeGearRatio));
}

}  // namespace end_effector
