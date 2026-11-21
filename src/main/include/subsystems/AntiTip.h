// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <algorithm>
#include <cmath>

#include "subsystems/arm/ArmKinematics.h"

/**
 * The whole robot's mass model and what keeps it on its wheels. Shared by the robot code (the
 * drive and pivot limits) and the simulator (the chassis it simulates).
 *
 * The robot stays on its wheels while its zero-moment point (where the resultant of weight,
 * inertia and the arm's reaction meets the carpet) stays inside the wheels' contact patches. In
 * the robot's x-z plane, for a horizontal acceleration a and a pivot-reaction torque T:
 *   zmp = com_x - (h / g) a + T / (M g)
 * (T: the torque the pivot motors put on the frame, positive nose-down).
 */
namespace anti_tip {

inline constexpr double kLbToKg = 0.45359237;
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
/** Everything but the arm, centred left-right and front-back. */
inline constexpr double kBaseMassKg =
    kChassisMassKg + kBatteryMassKg + kBumperMassKg + kElectronicsMassKg;
inline constexpr double kBaseCgHeightM =
    (kChassisMassKg * kChassisCgHeightM + kBatteryMassKg * kBatteryCgHeightM +
     kBumperMassKg * kBumperCgHeightM + kElectronicsMassKg * kElectronicsCgHeightM) /
    kBaseMassKg;
/** Wheel contact patches (MK4n module centres, CAD): +-10.157 in each way. */
inline constexpr double kWheelHalfBaseM = 10.157 * 0.0254;
/** The zero-moment point keeps at least this far inside the wheels (m). */
inline constexpr double kMarginM = 0.08;
/** The pivot may use at most this share of what is left for its reaction torque. */
inline constexpr double kPivotShare = 0.5;

struct MassState {
  double massKg;
  double comX, comZ;    // robot frame (x forward, z up)
  double pivotInertia;  // the arm about the pivot (kg m^2)
};

inline MassState Compute(const arm::ArmState& a, const arm::Payload& payload = {}) {
  const arm::MassPoint arm = arm::PivotLoad(a, payload);
  const double m = kBaseMassKg + arm.mass;
  return {m, arm.mass * arm.com.x / m, (kBaseMassKg * kBaseCgHeightM + arm.mass * arm.com.z) / m,
          arm.pivotInertia};
}

/** Room for the zero-moment point to move forward / back before the margin (m, >= 0). */
inline double RoomForward(const MassState& s) {
  return std::max(0.0, kWheelHalfBaseM - kMarginM - s.comX);
}
inline double RoomBack(const MassState& s) {
  return std::max(0.0, kWheelHalfBaseM - kMarginM + s.comX);
}
inline double RoomSide(const MassState& /*s*/) { return kWheelHalfBaseM - kMarginM; }

/**
 * The pivot's largest acceleration (rad/s^2) whose reaction moves the zero-moment point no more
 * than kPivotShare of the room on the tighter side.
 */
inline double MaxPivotAccel(const MassState& s) {
  const double room = std::min(RoomForward(s), RoomBack(s));
  return kPivotShare * room * s.massKg * arm::kGravity / std::max(s.pivotInertia, 1e-3);
}

/**
 * The drive's largest acceleration (m/s^2) in a robot-frame direction (unit ux, uy), keeping room
 * for the pivot's reaction when it is swinging. Accelerating forward moves the zero-moment point
 * back.
 */
inline double MaxDriveAccel(const MassState& s, double ux, double uy, bool pivotSwinging,
                            double pivotAccel) {
  const double reserve =
      pivotSwinging ? s.pivotInertia * pivotAccel / (s.massKg * arm::kGravity) : 0.0;
  const double gh = arm::kGravity / std::max(s.comZ, 0.05);
  const double rx = (ux >= 0 ? RoomBack(s) : RoomForward(s)) - reserve;
  const double ry = RoomSide(s);
  // Each axis on its own (the support region is a square).
  const double ax = std::abs(ux) > 1e-6 ? std::max(rx, 0.0) * gh / std::abs(ux) : 1e9;
  const double ay = std::abs(uy) > 1e-6 ? ry * gh / std::abs(uy) : 1e9;
  return std::min(ax, ay);
}

}  // namespace anti_tip
