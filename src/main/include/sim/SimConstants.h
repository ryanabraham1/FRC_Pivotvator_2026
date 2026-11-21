// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include "subsystems/arm/ArmKinematics.h"

/**
 * Physical parameters of the simulated robot and the 2025 REEFSCAPE game pieces: what the physics
 * engine (mayhem::sim, vendored from Mayhem) needs that is not already in the robot's own
 * constants. Motor configs, gear ratios, gains and current limits always come from the real
 * constants files, so tuning those in simulation tunes the robot. The arm's geometry and mass
 * model are shared with the robot code (subsystems/arm/ArmKinematics.h).
 *
 * Masses are from the CAD (00. Main Unconstrained.glb: each part's volume x its material's
 * density, COTS motors at catalog weight). Items marked "not in CAD" are things the CAD does not
 * contain; measure them on the robot.
 */
namespace sim_constants {

inline constexpr double kLbToKg = 0.45359237;
inline constexpr double kInToM = 0.0254;

/** Fixed physics step. The robot loop (20 ms) runs 20 of these. */
inline constexpr double kPhysicsDt = 0.001;

namespace robot {
/**
 * Chassis from the CAD: frame tubes, bellypan, crossbars, the pivot gearbox and towers, 4 pivot
 * Krakens: 13.5 kg at 0.10 m. The four MK4n modules are placeholder blocks in the CAD, so they are
 * counted at the SDS module weight with two Kraken X60s each (2.45 kg).
 */
inline constexpr double kChassisMassKg = 13.52 + 4 * 2.45;
inline constexpr double kChassisCgHeightM = 0.096;
/** Battery (12.9 lb). Not in CAD: assumed on the bellypan at the centre. */
inline constexpr double kBatteryMassKg = 12.9 * kLbToKg;
inline constexpr double kBatteryCgHeightM = 0.13;
/** Bumpers (~15 lb with covers). Not in CAD. */
inline constexpr double kBumperMassKg = 15.0 * kLbToKg;
inline constexpr double kBumperCgHeightM = 0.09;
/** roboRIO, PDH, CAN wiring, radio. Not in CAD. */
inline constexpr double kElectronicsMassKg = 4.0;
inline constexpr double kElectronicsCgHeightM = 0.08;
/** The arm (pivot load) from ArmKinematics: fixed stage + stage 1 + carriage + end effector. */
inline constexpr double kArmMassKg =
    arm::kFixedStageMassKg + arm::kStage1MassKg + arm::kCarriageMassKg + arm::kEndEffectorMassKg;
inline constexpr double kMassKg =
    kChassisMassKg + kBatteryMassKg + kBumperMassKg + kElectronicsMassKg + kArmMassKg;
/**
 * The chassis model carries the arm at its stowed CoM (computed in PhysicsWorld); as the arm moves
 * the world applies the difference (gravity and inertia of the arm's CoM shift) as forces, so a
 * raised elevator changes load transfer and tipping.
 */
inline constexpr double kStowedArmCgHeightM = 0.25;
inline constexpr double kStowedArmCgForwardM = 0.22;
inline constexpr double kCgHeightM =
    (kChassisMassKg * kChassisCgHeightM + kBatteryMassKg * kBatteryCgHeightM +
     kBumperMassKg * kBumperCgHeightM + kElectronicsMassKg * kElectronicsCgHeightM +
     kArmMassKg * kStowedArmCgHeightM) /
    kMassKg;
inline constexpr double kCgForwardM = kArmMassKg * kStowedArmCgForwardM / kMassKg;
/** Yaw inertia: a 0.69 m square frame of the chassis mass plus the bumper ring and the arm. */
inline constexpr double kMoiKgM2 =
    (kChassisMassKg + kElectronicsMassKg + kBatteryMassKg) * (0.686 * 0.686 * 2) / 12 +
    kBumperMassKg * 0.813 * 0.813 / 6 + kArmMassKg * 0.30 * 0.30;
inline constexpr double kRollMoiKgM2 = kMassKg * (0.813 * 0.813 + 0.5 * 0.5) / 12;
inline constexpr double kPitchMoiKgM2 = kRollMoiKgM2;
/** Bellypan bottom above the carpet (CAD 0102_Drivebase_Bellypan bottom z = 0.041). */
inline constexpr double kFrameClearanceM = 0.041;
/** Frame 27 in square (CAD drivebase tubes outer edges +/-0.343 m); bumpers 32 in square. */
inline constexpr double kFrameLengthM = 0.686;
inline constexpr double kBumperLengthM = 0.813;
inline constexpr double kBumperWidthM = 0.813;
/** Height of the robot's collision box: the pivot towers and the folded end effector. */
inline constexpr double kCollisionHeightM = 0.60;
}  // namespace robot

namespace swerve {
/** Tread friction on carpet (MK4n with Colson/blue nitrile tread). measure */
inline constexpr double kMuStatic = 1.15;
inline constexpr double kMuKinetic = 1.0;
inline constexpr double kSlipVelocity = 0.05;
inline constexpr double kRollingResistance = 0.012;
inline constexpr double kDriveEfficiency = 0.95;
/** Wheel + gears + reflected Kraken rotor inertia, at the wheel (kg m^2). */
inline constexpr double kWheelInertia = 0.0035;
inline constexpr double kSteerInertia = 0.01;
}  // namespace swerve

namespace mechanisms {
/** Viscous friction at each joint (N m per rad/s, N per m/s). measure */
inline constexpr double kPivotViscous = 0.6;
inline constexpr double kElevatorViscous = 8.0;
inline constexpr double kElevatorCoulombN = 6.0;
inline constexpr double kWristViscous = 0.05;
/** Coral roller shaft: two 4 in compliant wheels + ThunderHex + gears, reflected. */
inline constexpr double kCoralRollerInertia = 0.0012;
/** Algae shaft: nine 2 in flex wheels on the 12.375 in ThunderHex. */
inline constexpr double kAlgaeRollerInertia = 0.0008;
/** A seated piece is a hard stop for rollers pulling in (N m at the roller, beyond the motors). */
inline constexpr double kSeatedLoadTorque = 500.0;
/** Roller load while a piece slides through the end effector (N m at the roller). */
inline constexpr double kSlidingLoadTorque = 0.05;
}  // namespace mechanisms

namespace coral {
/** Coral: 11.875 in x 4.5 in OD PVC tube. */
inline constexpr double kMassKg = 1.5 * kLbToKg;
/** Travel inside the end effector from first contact to seated. */
inline constexpr double kTravelM = 0.20;
/** Coral held by the end effector is scored on a branch if its tip is this close to the tip. */
inline constexpr double kBranchCaptureM = 0.10;
/** Ground coral within this of the rollers' tip (horizontally) is picked up. */
inline constexpr double kGroundCaptureM = 0.22;
inline constexpr double kGroundCaptureHeightM = 0.16;
/** The human player drops a coral this long after the robot is in place at the chute. */
inline constexpr double kStationLoadSeconds = 0.35;
/** The rollers' tip must be within this of the chute exit. */
inline constexpr double kStationCaptureM = 0.30;
}  // namespace coral

namespace algae {
/** Algae: 16.25 in playground ball. */
inline constexpr double kRadiusM = arm::kAlgaeRadiusM;
inline constexpr double kMassKg = 1.4 * kLbToKg;
inline constexpr double kRestitution = 0.55;
inline constexpr double kRollingFriction = 0.04;
inline constexpr double kDragCoefficient = 0.5;
inline constexpr double kMagnusCoefficient = 0.0;
/**
 * The flex wheels grip an algae they touch from the mouth side once their surface moves inward at
 * least this fast (m/s); slower, or touching from anywhere else, they just push it.
 */
inline constexpr double kGripSurfaceSpeed = 0.3;
/**
 * A reef or staged algae (wedged between two pipes / on its coral) comes off only when the end
 * effector pushes this far into it (m): a real shove, not a scrape.
 */
inline constexpr double kDislodgeDepthM = 0.05;
/** Launch speed per m/s of algae-roller surface speed (the ball leaves at the wheels' speed). */
inline constexpr double kLaunchSpeedRatio = 1.0;
}  // namespace algae

namespace battery {
inline constexpr double kOpenCircuitVolts = 12.6;
inline constexpr double kInternalResistanceOhms = 0.015;
inline constexpr double kWiringResistanceOhms = 0.008;
}  // namespace battery

}  // namespace sim_constants
