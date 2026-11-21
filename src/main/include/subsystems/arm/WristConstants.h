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
 * The Thrifty cycloidal's reduction. NOT IN THE CAD: the Onshape export models each cycloidal as
 * an envelope (bore + housing), so its ratio cannot be measured there. Set this to the ratio of
 * the cycloidal on the robot (it is printed on the housing) and re-run the sim tests.
 */
inline constexpr double kCycloidalRatio = 25.0;
inline constexpr double kGearRatio = kBeltRatio * kCycloidalRatio;
inline constexpr bool kUseFOC = false;
inline constexpr int kFlashConfigRetries = 5;
inline constexpr units::hertz_t kUpdateFrequency = 100_Hz;

/** Software travel limits [rotations] (the CAD has no wrist hardstops). */
inline constexpr double kMinRotations = -130.0 / 360.0;
inline constexpr double kMaxRotations = 100.0 / 360.0;
/** In position within this much [rotations] (2 deg). */
inline constexpr double kToleranceRotations = 2.0 / 360.0;
/** Kraken X44 trapezoidal: volts per N m of rotor torque (12 V / 4.11 N m stall). */
inline constexpr double kVoltsPerRotorNm = 12.0 / 4.11;

inline ctre::phoenix6::configs::TalonFXConfiguration MotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithSlot0(configs::Slot0Configs{}
                     .WithKS(0.0)
                     .WithKV(6.9)
                     .WithKA(0.04)
                     .WithKP(170.0)
                     .WithKI(0.0)
                     .WithKD(2.0)
                     .WithKG(0.0))  // gravity: FeedForward from the end effector's CoM
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      .WithMotionMagic(configs::MotionMagicConfigs{}
                           .WithMotionMagicCruiseVelocity(1.4_tps)
                           .WithMotionMagicAcceleration(7.0_tr_per_s_sq))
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

}  // namespace wrist
