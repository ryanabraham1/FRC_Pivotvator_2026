// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>

#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/frequency.h>
#include <units/time.h>
#include <units/voltage.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "subsystems/arm/JointSpec.h"

/**
 * The pivot that tilts the whole elevator: four Kraken X60s (two each side of the gearbox under
 * the elevator), mechanism position in rotations of the elevator (0 = stowed flat).
 *
 * Gearing from the CAD: each pair of 12t pinions drives a 64t gear on the 15.8 in cross shaft,
 * whose 16t gears drive 62t gears, whose 12t #35 sprockets chain to the 64t plate sprockets on the
 * pivot tube: 64/12 x 62/16 x 64/12 = 110.2 : 1.
 */
namespace pivot {

/** Right-side motors (CAD x +0.238) and left-side motors (the mirrored pair, CAD x -0.238). */
inline constexpr int kLeaderMotorId = 20;
inline constexpr std::array<int, 3> kFollowerMotorIds = {21, 22, 23};
/** Followers 22 and 23 are the mirrored left-side motors and spin the other way. */
inline constexpr std::array<bool, 3> kFollowerOpposed = {false, true, true};

inline constexpr double kGearRatio = (64.0 / 12.0) * (62.0 / 16.0) * (64.0 / 12.0);
inline constexpr int kMotorCount = 4;

/**
 * Travel limits [mechanism rotations]: the stowed hardstop, and over the top to 145 deg for the
 * back-side reef levels (no rear hardstop in the CAD: check on the robot).
 */
inline constexpr double kMinRotations = -0.004;
inline constexpr double kMaxRotations = 145.0 / 360.0;
/**
 * Motion profile (rot/s, rot/s^2). The acceleration is set per loop (Dynamic Motion Magic) from the
 * robot's balance at the arm's pose (anti_tip::MaxPivotAccel), between these two: swinging the
 * arm pushes back on the frame, and at some poses that alone would use up the robot's margin.
 */
inline constexpr double kCruiseRotPerS = 0.60;
inline constexpr double kAccelRotPerS2 = 2.4;
inline constexpr double kMinAccelRotPerS2 = 0.3;
/** In position within this much [rotations] (1.5 deg). */
inline constexpr double kToleranceRotations = 1.5 / 360.0;
/**
 * Motor volts per N m of rotor torque (Kraken X60, trapezoidal commutation: 12 V / 7.09 N m stall),
 * for the gravity feedforward computed from the CAD mass model.
 */
inline constexpr double kVoltsPerRotorNm = 12.0 / 7.09;

inline ctre::phoenix6::configs::TalonFXConfiguration MotorConfigs() {
  using namespace ctre::phoenix6;
  return configs::TalonFXConfiguration{}
      .WithSlot0(configs::Slot0Configs{}
                     .WithKS(0.0)
                     .WithKV(13.0)
                     .WithKA(0.19)
                     .WithKP(260.0)
                     .WithKI(0.0)
                     .WithKD(9.0)
                     .WithKG(0.0))  // gravity: FeedForward from the mass model (ArmKinematics)
      .WithMotorOutput(configs::MotorOutputConfigs{}
                           .WithNeutralMode(signals::NeutralModeValue::Brake)
                           .WithInverted(signals::InvertedValue::CounterClockwise_Positive))
      .WithMotionMagic(configs::MotionMagicConfigs{}
                           // Sim characterization (with the arm's reaction on the chassis): above
                           // 2.4 rot/s^2 the robot tilts 1.5-13 deg and lifts a wheel; at 0.8 rot/s
                           // a wheel unloads. This is the tipping limit: don't raise it.
                           .WithMotionMagicCruiseVelocity(0.60_tps)
                           .WithMotionMagicAcceleration(2.4_tr_per_s_sq))
      .WithCurrentLimits(configs::CurrentLimitsConfigs{}
                             .WithStatorCurrentLimitEnable(true)
                             .WithStatorCurrentLimit(80_A)
                             .WithSupplyCurrentLimitEnable(true)
                             .WithSupplyCurrentLimit(40_A)
                             .WithSupplyCurrentLowerLimit(30_A)
                             .WithSupplyCurrentLowerTime(1_s))
      .WithSoftwareLimitSwitch(configs::SoftwareLimitSwitchConfigs{}
                                   .WithForwardSoftLimitEnable(true)
                                   .WithForwardSoftLimitThreshold(units::turn_t{kMaxRotations})
                                   .WithReverseSoftLimitEnable(true)
                                   .WithReverseSoftLimitThreshold(units::turn_t{kMinRotations}))
      .WithFeedback(configs::FeedbackConfigs{}.WithSensorToMechanismRatio(kGearRatio));
}

inline JointSpec Spec() {
  static_assert(kFollowerMotorIds.size() == 3 && kFollowerOpposed.size() == 3);
  return {.name = "Pivot",
          .leaderId = kLeaderMotorId,
          .followers = {{kFollowerMotorIds[0], kFollowerOpposed[0]},
                        {kFollowerMotorIds[1], kFollowerOpposed[1]},
                        {kFollowerMotorIds[2], kFollowerOpposed[2]}},
          .config = MotorConfigs(),
          .krakenX44 = false,
          .foc = false,
          // The anti-tip acceleration is per request, so the pivot always runs this profile.
          .dynamicProfileFoc = true,
          .updateFrequency = 100_Hz,
          .tolerance = kToleranceRotations,
          .minPosition = kMinRotations,
          .maxPosition = kMaxRotations};
}

}  // namespace pivot
