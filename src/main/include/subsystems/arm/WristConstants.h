// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/frequency.h>
#include <units/time.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "subsystems/arm/JointSpec.h"

/**
 * The wrist at the end of the carriage: one Kraken X44 (CAD x -0.036, on the carriage) through a
 * 12t to 36t HTD 5 mm belt (60T belt) into the 15T spline shaft that drives both Thrifty
 * cycloidals. Mechanism position in end-effector rotations relative to the elevator (0 = CAD pose,
 * rollers along the elevator; positive turns the rollers up).
 */
namespace wrist {

inline constexpr int kMotorId = 26;

inline constexpr double kBeltRatio = 36.0 / 12.0;
/**
 * The Thrifty cycloidal's reduction: 23:1 (ThriftyBot's spec for the Thrifty Cycloidal Gearbox;
 * the Onshape export models it as an envelope, so the CAD does not show it).
 */
inline constexpr double kCycloidalRatio = 23.0;
inline constexpr double kGearRatio = kBeltRatio * kCycloidalRatio;

/**
 * Software travel limits [rotations]. From the CAD meshes, the end effector hits the carriage and
 * elevator between +64 and +160 deg (folded back over the carriage), so the wrist lives in
 * [-200, +62] deg and never sweeps through that band (the CAD has no wrist hardstops).
 */
inline constexpr double kMinRotations = -200.0 / 360.0;
inline constexpr double kMaxRotations = 62.0 / 360.0;
/** In position within this much [rotations] (2 deg). */
inline constexpr double kToleranceRotations = 2.0 / 360.0;
/** Kraken X44 trapezoidal: volts per N m of rotor torque (12 V / 4.11 N m stall). */
inline constexpr double kVoltsPerRotorNm = 12.0 / 4.11;

inline ctre::phoenix6::configs::TalonFXConfiguration MotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithSlot0(configs::Slot0Configs{}
                     .WithKS(0.0)
                     .WithKV(6.4)
                     .WithKA(0.037)
                     .WithKP(170.0)
                     .WithKI(0.0)
                     .WithKD(2.0)
                     .WithKG(0.0))  // gravity: FeedForward from the end effector's CoM
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      .WithMotionMagic(configs::MotionMagicConfigs{}
                           // Sim characterization: a wheel unloads at 14 rot/s^2; 10 was clean.
                           .WithMotionMagicCruiseVelocity(1.6_tps)
                           .WithMotionMagicAcceleration(9.0_tr_per_s_sq))
      .WithCurrentLimits(configs::CurrentLimitsConfigs{}
                             .WithStatorCurrentLimitEnable(true)
                             .WithStatorCurrentLimit(60_A)
                             .WithSupplyCurrentLimitEnable(true)
                             .WithSupplyCurrentLimit(35_A)
                             .WithSupplyCurrentLowerLimit(25_A)
                             .WithSupplyCurrentLowerTime(1_s))
      .WithSoftwareLimitSwitch(configs::SoftwareLimitSwitchConfigs{}
                                   .WithForwardSoftLimitEnable(true)
                                   .WithForwardSoftLimitThreshold(units::turn_t{kMaxRotations})
                                   .WithReverseSoftLimitEnable(true)
                                   .WithReverseSoftLimitThreshold(units::turn_t{kMinRotations}))
      .WithFeedback(configs::FeedbackConfigs{}.WithSensorToMechanismRatio(kGearRatio));
}

inline JointSpec Spec() {
  return {.name = "Wrist",
          .leaderId = kMotorId,
          .followers = {},
          .config = MotorConfigs(),
          .krakenX44 = true,
          .foc = false,
          .dynamicProfileFoc = true,  // the rear barge shot's profile
          .updateFrequency = 100_Hz,
          .tolerance = kToleranceRotations,
          .minPosition = kMinRotations,
          .maxPosition = kMaxRotations};
}

}  // namespace wrist
