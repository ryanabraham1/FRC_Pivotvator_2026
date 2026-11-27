// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <numbers>

#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/frequency.h>
#include <units/time.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "subsystems/arm/JointSpec.h"

#include "subsystems/arm/ArmKinematics.h"

/**
 * The two-stage belt-in-tube elevator on the pivot: two Kraken X60s at its base. Mechanism
 * position is metres of carriage travel (SensorToMechanismRatio is rotor rotations per metre).
 *
 * Gearing from the CAD: each X60's 12t pinion drives a 50t gear; the two 50t gears mesh with each
 * other (so the motors turn opposite ways) and each turns a 36t HTD 5 mm pulley (0.180 m of belt
 * per turn). Continuous rigging: the carriage moves with the belt.
 */
namespace elevator {

inline constexpr int kLeaderMotorId = 24;
inline constexpr int kFollowerMotorId = 25;
/** The follower's 50t gear meshes with the leader's, so it turns the other way. */
inline constexpr bool kFollowerOpposed = true;

inline constexpr double kPulleyTeeth = 36;
inline constexpr double kBeltPitchM = 0.005;
inline constexpr double kPulleyCircumferenceM = kPulleyTeeth * kBeltPitchM;
inline constexpr double kGearRatio = 50.0 / 12.0;
/** Rotor rotations per metre of carriage travel. */
inline constexpr double kRotationsPerMeter = kGearRatio / kPulleyCircumferenceM;
inline constexpr double kPulleyRadiusM = kPulleyCircumferenceM / (2 * std::numbers::pi);
inline constexpr int kMotorCount = 2;

inline constexpr double kMinMeters = 0.0;
inline constexpr double kMaxMeters = arm::kMaxExtensionM - 0.005;
/** In position within this much [m]. */
inline constexpr double kToleranceMeters = 0.015;
/** Kraken X60 trapezoidal: volts per N m of rotor torque. */
inline constexpr double kVoltsPerRotorNm = 12.0 / 7.09;

inline ctre::phoenix6::configs::TalonFXConfiguration MotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithSlot0(configs::Slot0Configs{}
                     .WithKS(0.0)
                     .WithKV(2.75)
                     .WithKA(0.05)
                     .WithKP(55.0)
                     .WithKI(0.0)
                     .WithKD(0.8)
                     .WithKG(0.0))  // gravity: FeedForward from the mass model and pivot angle
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      // Motion Magic units are mechanism units: m/s and m/s^2 here.
      .WithMotionMagic(configs::MotionMagicConfigs{}
                           // Sim characterization (CharacterizeTest): clean to 4.3 m/s, 30 m/s^2
                           // with the arm reaction on the chassis; ~88% / 53% of that (20-25 sag
                           // the battery under 7.5 V with the drive in the staged autos).
                           .WithMotionMagicCruiseVelocity(3.8_tps)
                           .WithMotionMagicAcceleration(16.0_tr_per_s_sq))
      .WithCurrentLimits(configs::CurrentLimitsConfigs{}
                             .WithStatorCurrentLimitEnable(true)
                             .WithStatorCurrentLimit(80_A)
                             .WithSupplyCurrentLimitEnable(true)
                             .WithSupplyCurrentLimit(50_A)
                             .WithSupplyCurrentLowerLimit(35_A)
                             .WithSupplyCurrentLowerTime(1_s))
      .WithSoftwareLimitSwitch(configs::SoftwareLimitSwitchConfigs{}
                                   .WithForwardSoftLimitEnable(true)
                                   .WithForwardSoftLimitThreshold(units::turn_t{kMaxMeters})
                                   .WithReverseSoftLimitEnable(true)
                                   .WithReverseSoftLimitThreshold(units::turn_t{kMinMeters}))
      .WithFeedback(configs::FeedbackConfigs{}.WithSensorToMechanismRatio(kRotationsPerMeter));
}

inline JointSpec Spec() {
  return {.name = "Elevator",
          .leaderId = kLeaderMotorId,
          .followers = {{kFollowerMotorId, kFollowerOpposed}},
          .config = MotorConfigs(),
          .krakenX44 = false,
          .foc = false,
          .dynamicProfileFoc = true,  // unused: the elevator runs the configured profile
          .updateFrequency = 100_Hz,
          .tolerance = kToleranceMeters,
          .minPosition = kMinMeters,
          .maxPosition = kMaxMeters};
}

}  // namespace elevator
