// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <algorithm>
#include <array>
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
 * Elevator travel: 18 in per stage, from the CAD's configurations (stage 1 and carriage "Offset Z"
 * -18 in at L4). NOTE: the hardstop parts as placed in the CAD would stop stage 1 at 0.442 m and the
 * carriage at 0.371 m; check the real stops allow the full 18 in. Continuous (belt-in-tube) rigging
 * moves the carriage first.
 */
inline constexpr double kStage1TravelM = 18 * 0.0254;
inline constexpr double kCarriageTravelM = 18 * 0.0254;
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
 * The algae is held between two rows of 2 in flex wheels driven by the algae motor:
 *  - the bottom row, on the shaft the CAD has (end-effector frame along 0.0545, up 0.2375), and
 *  - a top row on a shaft through the 1/2 in hex bearing holes at the top of the two outer plates
 *    (0308/0309, along -0.124, up 0.276). NOT IN THE CAD YET: the holes are there, the roller is
 *    not; it is assumed to be the same 2 in flex wheels across the same width.
 * The wheels span the plates' inner width (lateral +-0.157 m).
 */
inline constexpr double kAlgaeRadiusM = 16.25 / 2 * 0.0254;
inline constexpr double kAlgaeWheelRadiusM = 1.0 * 0.0254;
inline constexpr double kAlgaeWheelHalfWidthM = 0.157;
inline constexpr double kAlgaeBottomRollerAlongM = 0.0545;
inline constexpr double kAlgaeBottomRollerUpM = 0.2375;
inline constexpr double kAlgaeTopRollerAlongM = -0.124;
inline constexpr double kAlgaeTopRollerUpM = 0.276;
/** How far the ball squishes into the wheels when seated (m). */
inline constexpr double kAlgaeSquishM = 0.5 * 0.0254;
/**
 * The seat: the ball touching both rows, squished by kAlgaeSquishM, on the open side of the two
 * rollers (solved from the roller positions above; ArmTest checks it).
 */
inline constexpr double kAlgaeCenterAlongM = 0.00724;
inline constexpr double kAlgaeCenterUpM = 0.45142;
/**
 * The mouth: the direction (rad from the end effector's axis, end-effector frame) an algae comes in
 * against and leaves along, square to the line through the two rollers.
 */
inline constexpr double kAlgaeMouthAngle = 77.8285 * kPi / 180;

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
/** The coral's far end (it leaves here for the back-side levels). */
inline Point CoralFarEnd(const ArmState& a) {
  return EndEffectorPoint(a, kCoralTipAlongM, kCoralTipUpM + kCoralLengthM);
}
/** Direction a coral leaves the end effector (rad, robot frame): out of the open end. */
inline double CoralExitAngle(const ArmState& a) { return EndEffectorAngle(a) - kPi / 2; }
inline Point AlgaeCenter(const ArmState& a) {
  return EndEffectorPoint(a, kAlgaeCenterAlongM, kAlgaeCenterUpM);
}
/** Direction an algae leaves the end effector (rad, robot frame). */
inline double AlgaeMouthAngle(const ArmState& a) { return EndEffectorAngle(a) + kAlgaeMouthAngle; }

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

/** Game pieces (REEFSCAPE): coral 1.5 lb, algae 1.4 lb. */
inline constexpr double kCoralMassKg = 1.5 * 0.45359237;
inline constexpr double kAlgaeMassKg = 1.4 * 0.45359237;

/** A held game piece: its mass at a point in the end-effector frame (along, up). */
struct Payload {
  double mass = 0;
  double along = 0, up = 0;
};
/** The held coral (centred, or s m toward the open end) and/or algae as one payload. */
inline Payload HeldPayload(bool coral, bool algae, double coralOffset = 0.0) {
  Payload p;
  double along = 0, up = 0;
  if (coral) {
    p.mass += kCoralMassKg;
    along += kCoralMassKg * kCoralCenterAlongM;
    up += kCoralMassKg * (kCoralCenterUpM - coralOffset);
  }
  if (algae) {
    p.mass += kAlgaeMassKg;
    along += kAlgaeMassKg * kAlgaeCenterAlongM;
    up += kAlgaeMassKg * kAlgaeCenterUpM;
  }
  if (p.mass > 0) {
    p.along = along / p.mass;
    p.up = up / p.mass;
  }
  return p;
}

/** Centre of mass of everything the pivot carries: mass (kg), robot-frame point. */
struct MassPoint {
  double mass = 0;
  Point com;
  /** Moment of inertia about the pivot axis (kg m^2). */
  double pivotInertia = 0;
};

/** The arm's parts (and a held piece) as point masses, robot frame: for loads and dynamics. */
struct ArmParts {
  std::array<Point, 5> at;
  std::array<double, 5> mass;
};
inline ArmParts Parts(const ArmState& a, const Payload& payload = {}) {
  const double s1 = Stage1Travel(a.extension);
  return {{ElevatorPoint(a.pivot, kFixedStageAlongM, kFixedStageBelowM),
           ElevatorPoint(a.pivot, kStage1AlongM + s1, kStage1BelowM),
           ElevatorPoint(a.pivot, kCarriageAlongM + a.extension, kCarriageBelowM),
           EndEffectorPoint(a, kEndEffectorComAlongM, kEndEffectorComUpM),
           EndEffectorPoint(a, payload.along, payload.up)},
          {kFixedStageMassKg, kStage1MassKg, kCarriageMassKg, kEndEffectorMassKg, payload.mass}};
}

inline MassPoint PivotLoad(const ArmState& a, const Payload& payload = {}) {
  const ArmParts p = Parts(a, payload);
  const auto& parts = p.at;
  const auto& masses = p.mass;
  MassPoint m;
  for (int i = 0; i < 5; i++) {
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
inline double PivotGravityTorque(const ArmState& a, const Payload& payload = {}) {
  const MassPoint m = PivotLoad(a, payload);
  return -m.mass * kGravity * (m.com.x - kPivotX);
}

/** Mass the elevator lifts: carriage and end effector, plus stage 1 once it moves. */
inline double ElevatorMovingMass(double extension, double payloadMass = 0.0) {
  return kCarriageMassKg + kEndEffectorMassKg + payloadMass +
         (extension > kCarriageTravelM ? kStage1MassKg : 0.0);
}
/** Gravity force along the elevator (N, positive extends) at robot pitch 0. */
inline double ElevatorGravityForce(const ArmState& a, const Payload& payload = {}) {
  return -ElevatorMovingMass(a.extension, payload.mass) * kGravity * std::sin(a.pivot);
}

/** Angle of the end effector's CoM from the wrist axis, in the end-effector frame. */
inline double EndEffectorComAngle() {
  return std::atan2(kEndEffectorComUpM, kEndEffectorComAlongM);
}
inline double EndEffectorComRadius() {
  return std::hypot(kEndEffectorComUpM, kEndEffectorComAlongM);
}
/** Gravity torque on the wrist (N m, positive turns the rollers up) at robot pitch 0. */
inline double WristGravityTorque(const ArmState& a, const Payload& payload = {}) {
  const double payloadRadius = std::hypot(payload.along, payload.up);
  const double payloadAngle = std::atan2(payload.up, payload.along);
  return -kEndEffectorMassKg * kGravity * EndEffectorComRadius() *
             std::cos(EndEffectorAngle(a) + EndEffectorComAngle()) -
         payload.mass * kGravity * payloadRadius * std::cos(EndEffectorAngle(a) + payloadAngle);
}
/** The end effector plus a held piece about the wrist axis: mass, CoM radius and angle. */
struct WristLoadResult {
  double mass, radius, angle, inertia;
};
inline WristLoadResult WristLoad(const Payload& payload = {}) {
  const double m = kEndEffectorMassKg + payload.mass;
  const double along = (kEndEffectorMassKg * kEndEffectorComAlongM + payload.mass * payload.along) / m;
  const double up = (kEndEffectorMassKg * kEndEffectorComUpM + payload.mass * payload.up) / m;
  return {m, std::hypot(along, up), std::atan2(up, along),
          kEndEffectorMassKg * (kEndEffectorComAlongM * kEndEffectorComAlongM +
                                kEndEffectorComUpM * kEndEffectorComUpM) +
              payload.mass * (payload.along * payload.along + payload.up * payload.up) +
              kEndEffectorOwnInertia};
}
inline double WristInertia() {
  return kEndEffectorMassKg * EndEffectorComRadius() * EndEffectorComRadius() +
         kEndEffectorOwnInertia;
}

// ------------------------------------------------------------------------------------ clearance
/**
 * The end effector's outline in its own frame (along, up): the convex hull of every end-effector
 * part in the CAD, wheels and plates included (a held coral stays inside it).
 */
inline constexpr std::array<std::array<double, 2>, 10> kEndEffectorHull = {{{-0.1439, 0.0906},
                                                                             {-0.0408, -0.0380},
                                                                             {0.0678, -0.0380},
                                                                             {0.0896, -0.0306},
                                                                             {0.1874, 0.0928},
                                                                             {0.1902, 0.1355},
                                                                             {0.1902, 0.1525},
                                                                             {0.1874, 0.1946},
                                                                             {0.1517, 0.3015},
                                                                             {-0.1439, 0.3015}}};
/**
 * Distance from an end-effector-frame point (along, up) to the hull's outline: negative inside.
 */
inline double EndEffectorHullDistance(double along, double up) {
  double best = 1e9;
  bool inside = true;
  for (std::size_t i = 0; i < kEndEffectorHull.size(); i++) {
    const auto& p = kEndEffectorHull[i];
    const auto& q = kEndEffectorHull[(i + 1) % kEndEffectorHull.size()];
    const double ex = q[0] - p[0], ez = q[1] - p[1];
    const double t = std::clamp(((along - p[0]) * ex + (up - p[1]) * ez) / (ex * ex + ez * ez), 0.0,
                                1.0);
    best = std::min(best, std::hypot(along - p[0] - t * ex, up - p[1] - t * ez));
    // Counter-clockwise hull: inside is left of every edge.
    inside &= ex * (up - p[1]) - ez * (along - p[0]) >= 0;
  }
  return inside ? -best : best;
}

/**
 * The bumpers, as a keep-out box in the robot's x-z plane: +-(frame 0.343 + bumper) long, up to
 * the 2025 rules' bumper-zone top. NOT IN THE CAD (no bumpers): measure the real ones.
 */
inline constexpr double kBumperHalfLengthM = 0.4065;
inline constexpr double kBumperTopM = 0.19;

/**
 * How far the end effector (and a held algae) is from the carpet and the bumpers (m); negative
 * when it is inside them. Checks the hull's corners and points along its edges.
 */
inline double EndEffectorClearance(const ArmState& a, bool holdingAlgae) {
  double clear = 1e9;
  const auto check = [&](Point p, double radius) {
    clear = std::min(clear, p.z - radius);
    const double dx = std::abs(p.x) - kBumperHalfLengthM, dz = p.z - kBumperTopM;
    const double outside = dx > 0 && dz > 0 ? std::hypot(dx, dz) : std::max(dx, dz);
    clear = std::min(clear, outside - radius);
  };
  constexpr int kPerEdge = 4;
  for (std::size_t i = 0; i < kEndEffectorHull.size(); i++) {
    const auto& p = kEndEffectorHull[i];
    const auto& q = kEndEffectorHull[(i + 1) % kEndEffectorHull.size()];
    for (int k = 0; k < kPerEdge; k++) {
      const double t = static_cast<double>(k) / kPerEdge;
      check(EndEffectorPoint(a, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t), 0.0);
    }
  }
  if (holdingAlgae) {
    check(AlgaeCenter(a), kAlgaeRadiusM);
  }
  return clear;
}

// ------------------------------------------------------------------------------ extension limit
/**
 * The frame perimeter: the drivebase tubes' outer edges, 27 in square (CAD), so +-0.343 m along
 * the robot's x. The bumpers are outside it and do not count.
 */
inline constexpr double kFrameHalfLengthM = 0.343;
/**
 * 2025 G415 / R105: no part of the robot more than 1 ft 6 in beyond the vertical projection of
 * its frame perimeter, at any time in the match. A held coral or algae is not the robot.
 */
inline constexpr double kMaxReachM = 18 * 0.0254;
/** What the CAD outline is good to (m): the ground pose, elevator in and end effector straight
 * down, comes out 1.3 mm over the limit and is taken as at it. */
inline constexpr double kReachToleranceM = 0.002;
/**
 * How far the end effector reaches beyond the frame perimeter, front or back (m): the furthest
 * corner of its CAD outline. (The elevator's own tubes end short of the wrist axis.)
 */
inline double ReachBeyondFrame(const ArmState& a) {
  double reach = -1e9;
  for (const auto& h : kEndEffectorHull) {
    reach = std::max(reach, std::abs(EndEffectorPoint(a, h[0], h[1]).x) - kFrameHalfLengthM);
  }
  return reach;
}
/**
 * The longest the elevator may be (m) with the pivot and wrist at these angles, for the end
 * effector to stay inside the extension limit less {@code margin}. Extending moves the end
 * effector cos(pivot) of the way forward (back, past vertical), so only the side the elevator
 * points to limits it. Below 0: over the limit at these angles even with the elevator all the way
 * in.
 */
inline double MaxLegalExtension(double pivot, double wrist, double margin = 0.0) {
  double front = -1e9, back = -1e9;
  for (const auto& h : kEndEffectorHull) {
    const double x = EndEffectorPoint({pivot, 0.0, wrist}, h[0], h[1]).x;
    front = std::max(front, x - kFrameHalfLengthM);
    back = std::max(back, -x - kFrameHalfLengthM);
  }
  const double c = std::cos(pivot);
  if (std::abs(c) < 0.02) {
    return kMaxExtensionM;
  }
  return (kMaxReachM - margin - (c > 0 ? front : back)) / std::abs(c);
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
