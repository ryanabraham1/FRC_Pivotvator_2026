// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

/**
 * The pivotvator's geometry and mass model, measured from the Onshape CAD (00. Main
 * Unconstrained.glb, robot frame: x forward, z up, origin at the frame centre on the carpet; the
 * CAD's -y is robot forward). Everything moves in the robot's x-z plane.
 *
 * Joints:
 *  - pivot: the elevator's angle above horizontal (rad). 0 = stowed flat on the 3D-printed
 *    hardstops (CAD pose), positive raises the front.
 *  - extension: carriage travel along the elevator (m), 0 = fully retracted (CAD pose).
 *  - wrist: the end effector's angle relative to the elevator (rad), 0 = CAD pose (rollers pointing
 *    along the elevator), positive turns the rollers up.
 * The end effector's angle in the robot frame is pivot + wrist.
 */
namespace arm {

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kDeg = kPi / 180.0;

// ------------------------------------------------------------------------------------- geometry
/** Main Pivot Tube / 3/8" hex pivot shaft centre (CAD y 0.238, z 0.343). */
inline constexpr double kPivotX = -0.238;
inline constexpr double kPivotZ = 0.343;
/**
 * Wrist axis (the 15T spline shaft through both Thrifty cycloidals, CAD y -0.500, z 0.197) with
 * the elevator retracted: kWristAlongM along the elevator from the pivot and kWristBelowM below
 * its centre line.
 */
inline constexpr double kWristAlongM = 0.738;
inline constexpr double kWristBelowM = 0.1455;
/**
 * Elevator travel, from the CAD hardstops: stage 1's rear bearing blocks (WCP-2113, y 0.205) to the
 * fixed rails' front stops (y -0.237) is 0.442 m; the carriage's blocks (y 0.116) to stage 1's
 * front stops (y -0.255) is 0.371 m. Continuous (belt-in-tube) rigging moves the carriage first.
 */
inline constexpr double kStage1TravelM = 0.442;
inline constexpr double kCarriageTravelM = 0.371;
inline constexpr double kMaxExtensionM = kStage1TravelM + kCarriageTravelM;

/**
 * Where a coral sits in the end effector (end-effector frame: "along" the end effector from the
 * wrist axis, "up" perpendicular to it). The coral runs through the end effector perpendicular to
 * its plates, squeezed between the left and right stacks of 4 in compliant wheels (0.088 m gap for
 * its 4.5 in OD, wheel centres 0.131 m along). Those wheels' inner edges move along "up", so they
 * drive the coral along its own axis; it goes in and comes back out the same open end, on the
 * "down" side (team-confirmed).
 */
inline constexpr double kCoralLengthM = 11.875 * 0.0254;
inline constexpr double kCoralCenterAlongM = 0.131;
/** The open end (where a coral comes in and leaves to score) sits level with the wrist axis. */
inline constexpr double kCoralTipUpM = 0.0;
inline constexpr double kCoralCenterUpM = kCoralTipUpM + kCoralLengthM / 2;
inline constexpr double kCoralTipAlongM = kCoralCenterAlongM;
/** Coral bore (ID) and the reef pipes' OD: a pipe fits in the coral with this much play. */
inline constexpr double kCoralBoreRadiusM = 4.0 / 2 * 0.0254;
inline constexpr double kPipeRadiusM = 1.66 / 2 * 0.0254;
/**
 * Where an algae (16.25 in ball) sits: against the nine 2 in flex wheels on the top shaft (CAD
 * along 0.055, up 0.238) and over the coral wheels.
 */
inline constexpr double kAlgaeRadiusM = 16.25 / 2 * 0.0254;
inline constexpr double kAlgaeCenterAlongM = 0.26;
inline constexpr double kAlgaeCenterUpM = 0.30;

// ----------------------------------------------------------------------------------- mass model
/**
 * Masses and centres of mass from the CAD (part volume x material density; COTS motors at their
 * catalog weight), in the elevator frame at pivot = 0 (along the elevator from the pivot, and below
 * its centre line).
 *  - fixed stage (rails, gearbox, 2 Kraken X60, 64t pivot sprockets): rotates with the pivot only.
 *  - stage 1: moves with the stage-1 travel.
 *  - carriage (tube, wrist Kraken X44, belt, cycloidal housings): moves with the extension.
 *    The two cycloidal plates (0301, 0351) turn with the wrist, so they count in the end effector.
 *  - end effector (3 rollers, 2 X44 + 1 X60, plates): turns with the wrist; its CoM is given from
 *    the wrist axis in the end-effector frame.
 */
inline constexpr double kFixedStageMassKg = 5.25;
inline constexpr double kFixedStageAlongM = 0.092;
inline constexpr double kFixedStageBelowM = 0.112;
inline constexpr double kStage1MassKg = 1.18;
inline constexpr double kStage1AlongM = 0.290;
inline constexpr double kStage1BelowM = 0.144;
inline constexpr double kCarriageMassKg = 2.31;
inline constexpr double kCarriageAlongM = 0.447;
inline constexpr double kCarriageBelowM = 0.122;
inline constexpr double kEndEffectorMassKg = 4.63;
inline constexpr double kEndEffectorComAlongM = 0.043;
inline constexpr double kEndEffectorComUpM = 0.1325;
/** End effector's own inertia about its CoM (plates and rollers, ~0.3 m x 0.3 m box). */
inline constexpr double kEndEffectorOwnInertia = 0.06;
inline constexpr double kGravity = 9.80665;

/** One joint configuration. */
struct ArmState {
  double pivot = 0;      // rad
  double extension = 0;  // m
  double wrist = 0;      // rad
};

/** A point in the robot's x-z plane. */
struct Point {
  double x = 0, z = 0;
};

inline double Stage1Travel(double extension) {
  const double e = std::clamp(extension, 0.0, kMaxExtensionM);
  return std::clamp(e - kCarriageTravelM, 0.0, kStage1TravelM);
}

/** Robot-frame point of something at (along, below) in the elevator frame. */
inline Point ElevatorPoint(double pivot, double along, double below) {
  const double c = std::cos(pivot), s = std::sin(pivot);
  return {kPivotX + along * c + below * s, kPivotZ + along * s - below * c};
}

inline Point Wrist(const ArmState& a) {
  return ElevatorPoint(a.pivot, kWristAlongM + a.extension, kWristBelowM);
}

/** End effector angle in the robot frame (rad above horizontal). */
inline double EndEffectorAngle(const ArmState& a) { return a.pivot + a.wrist; }

/** Robot-frame point of something at (along, up) in the end-effector frame. */
inline Point EndEffectorPoint(const ArmState& a, double along, double up) {
  const Point w = Wrist(a);
  const double b = EndEffectorAngle(a);
  const double c = std::cos(b), s = std::sin(b);
  return {w.x + along * c - up * s, w.z + along * s + up * c};
}

inline Point CoralCenter(const ArmState& a) {
  return EndEffectorPoint(a, kCoralCenterAlongM, kCoralCenterUpM);
}
inline Point CoralTip(const ArmState& a) {
  return EndEffectorPoint(a, kCoralTipAlongM, kCoralTipUpM);
}
/** Direction a coral leaves the end effector (rad, robot frame): out of the open end. */
inline double CoralExitAngle(const ArmState& a) { return EndEffectorAngle(a) - kPi / 2; }
inline Point AlgaeCenter(const ArmState& a) {
  return EndEffectorPoint(a, kAlgaeCenterAlongM, kAlgaeCenterUpM);
}

/**
 * Wrist placement for a goal point of the end effector: the joint angles that put the end-effector
 * point (along, up) at {@code target} with the end effector at {@code angle} (rad, robot frame).
 * Empty if the elevator cannot reach it.
 */
inline std::optional<ArmState> Solve(Point target, double angle, double along, double up) {
  const double c = std::cos(angle), s = std::sin(angle);
  const Point w{target.x - along * c + up * s, target.z - along * s - up * c};
  const double dx = w.x - kPivotX, dz = w.z - kPivotZ;
  const double r2 = dx * dx + dz * dz;
  if (r2 <= kWristBelowM * kWristBelowM) {
    return std::nullopt;
  }
  const double length = std::sqrt(r2 - kWristBelowM * kWristBelowM);
  ArmState a;
  a.extension = length - kWristAlongM;
  a.pivot = std::atan2(dz, dx) + std::atan2(kWristBelowM, length);
  a.wrist = angle - a.pivot;
  if (a.extension < -1e-9 || a.extension > kMaxExtensionM + 1e-9) {
    return std::nullopt;
  }
  return a;
}

/** Centre of mass of everything the pivot carries: mass (kg), robot-frame point. */
struct MassPoint {
  double mass = 0;
  Point com;
  /** Moment of inertia about the pivot axis (kg m^2). */
  double pivotInertia = 0;
};

inline MassPoint PivotLoad(const ArmState& a) {
  const double s1 = Stage1Travel(a.extension);
  const Point parts[4] = {
      ElevatorPoint(a.pivot, kFixedStageAlongM, kFixedStageBelowM),
      ElevatorPoint(a.pivot, kStage1AlongM + s1, kStage1BelowM),
      ElevatorPoint(a.pivot, kCarriageAlongM + a.extension, kCarriageBelowM),
      EndEffectorPoint(a, kEndEffectorComAlongM, kEndEffectorComUpM),
  };
  const double masses[4] = {kFixedStageMassKg, kStage1MassKg, kCarriageMassKg, kEndEffectorMassKg};
  MassPoint m;
  for (int i = 0; i < 4; i++) {
    m.mass += masses[i];
    m.com.x += masses[i] * parts[i].x;
    m.com.z += masses[i] * parts[i].z;
    const double dx = parts[i].x - kPivotX, dz = parts[i].z - kPivotZ;
    m.pivotInertia += masses[i] * (dx * dx + dz * dz);
  }
  m.com.x /= m.mass;
  m.com.z /= m.mass;
  m.pivotInertia += kEndEffectorOwnInertia;
  return m;
}

/** Gravity torque on the pivot (N m, positive raises the elevator) at robot pitch 0. */
inline double PivotGravityTorque(const ArmState& a) {
  const MassPoint m = PivotLoad(a);
  return -m.mass * kGravity * (m.com.x - kPivotX);
}

/** Mass the elevator lifts: carriage and end effector, plus stage 1 once it moves. */
inline double ElevatorMovingMass(double extension) {
  return kCarriageMassKg + kEndEffectorMassKg +
         (extension > kCarriageTravelM ? kStage1MassKg : 0.0);
}
/** Gravity force along the elevator (N, positive extends) at robot pitch 0. */
inline double ElevatorGravityForce(const ArmState& a) {
  return -ElevatorMovingMass(a.extension) * kGravity * std::sin(a.pivot);
}

/** Angle of the end effector's CoM from the wrist axis, in the end-effector frame. */
inline double EndEffectorComAngle() {
  return std::atan2(kEndEffectorComUpM, kEndEffectorComAlongM);
}
inline double EndEffectorComRadius() {
  return std::hypot(kEndEffectorComUpM, kEndEffectorComAlongM);
}
/** Gravity torque on the wrist (N m, positive turns the rollers up) at robot pitch 0. */
inline double WristGravityTorque(const ArmState& a) {
  return -kEndEffectorMassKg * kGravity * EndEffectorComRadius() *
         std::cos(EndEffectorAngle(a) + EndEffectorComAngle());
}
inline double WristInertia() {
  return kEndEffectorMassKg * EndEffectorComRadius() * EndEffectorComRadius() +
         kEndEffectorOwnInertia;
}

/** Highest point of the arm (m above the carpet): robot height for the 3D view and clearances. */
inline double ArmTopHeight(const ArmState& a) {
  const Point w = Wrist(a);
  double top = std::max(w.z, kPivotZ + 0.07);
  for (const auto& p : {EndEffectorPoint(a, 0.35, 0.20), EndEffectorPoint(a, 0.0, 0.30),
                        EndEffectorPoint(a, 0.35, 0.0), CoralTip(a)}) {
    top = std::max(top, p.z);
  }
  return top;
}

}  // namespace arm
