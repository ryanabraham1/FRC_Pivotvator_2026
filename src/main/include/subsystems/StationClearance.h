// Copyright (c) FRC 3256. Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "FieldConstants.h"
#include "subsystems/arm/ArmKinematics.h"

/**
 * The coral stations against the arm. At the station pose the end effector reaches back over the
 * bumper to about 1.5 cm off the station's face (it has to be right under the chute's lip), so a
 * robot that stops a little in, or turned, puts it into the face. Near a station the drive keeps
 * the robot's centre far enough out that no point of the arm (where it is, and where it is going)
 * is past the face: Drivetrain::SetStationKeepOut, the same speed cap the reef has.
 */
namespace station_clearance {

/**
 * Kept between the arm and a station's face, on top of where the pose estimate puts it (m): about
 * the estimate's loop-to-loop jitter, and less than the 1.5 cm the station pose itself leaves.
 */
inline constexpr double kMarginM = 0.01;
/** The keep-out applies with the robot's centre this close to a face (m)... */
inline constexpr double kNearM = 2.0;
/** ...and no further than this past either end of it, along it (m). */
inline constexpr double kPastEndM = 0.6;
/** How high a station stands (the field model's obstacle): an arm point above it passes. */
inline constexpr double kTopM = 1.5;
/** Half the width of the end effector's plates and the elevator's tubes (the sim's colliders). */
inline constexpr double kHalfWidthM = 0.12;

/** A station face: from (ax, ay) to (bx, by), field frame. */
struct Face {
  double ax, ay, bx, by;
};

/** The four coral stations' faces: blue right, blue left, and the same for red. */
inline std::array<Face, 4> Faces() {
  namespace st = field_constants::station;
  const auto red = [](const Face& f) {
    return Face{field_constants::kFieldLength - f.ax, field_constants::kFieldWidth - f.ay,
                field_constants::kFieldLength - f.bx, field_constants::kFieldWidth - f.by};
  };
  const Face right{st::kRightFaceAX, st::kRightFaceAY, st::kRightFaceBX, st::kRightFaceBY};
  const Face left{st::kLeftFaceAX, st::kLeftFaceAY, st::kLeftFaceBX, st::kLeftFaceBY};
  return {right, left, red(right), red(left)};
}

/**
 * How far out from a face (m) a robot's centre has to stay for an arm at pose {@code a}, with the
 * robot at yaw {@code yaw} and the face's normal (into the field) {@code (nx, ny)}: the furthest
 * any point of the arm reaches toward the face, across the plates' and tubes' width (so a turned
 * robot's corner counts). Below zero: the arm reaches no way toward the face.
 */
inline double ReachToward(const arm::ArmState& a, double yaw, double nx, double ny) {
  // A robot-frame point (ahead, left) toward the face is along -(nx, ny).
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double aheadToward = -(nx * c + ny * s), leftToward = -(-nx * s + ny * c);
  double reach = -1e9;
  const auto add = [&](const arm::Point& p) {
    if (p.z > kTopM) {
      return;
    }
    reach = std::max(reach, p.x * aheadToward + kHalfWidthM * std::abs(leftToward));
  };
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); i++) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 4; k++) {
      const double t = k / 4.0;
      add(arm::EndEffectorPoint(a, p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t));
    }
  }
  // The elevator's tubes, 0.07-0.21 m below its line, from the pivot to 4 cm past the wrist.
  const double length = arm::kWristAlongM + a.extension + 0.04;
  for (int k = 0; k <= 16; k++) {
    for (double below : {0.07, 0.21}) {
      add(arm::ElevatorPoint(a.pivot, length * k / 16, below));
    }
  }
  return reach;
}

/** Where the drive has to keep a robot near a station (Drivetrain::StationKeepOut's fields). */
struct KeepOut {
  bool active = false;
  /** The face's normal into the field. */
  double nx = 1, ny = 0;
  /** The robot's centre out from the face now, and the least it may be (m). */
  double gap = 0, lo = -1e9;
};

/**
 * The nearest station face a robot's centre at (x, y) is in front of, if it is near one: its
 * normal and the gap (KeepOut without lo).
 */
inline KeepOut Nearest(double x, double y) {
  KeepOut best;
  double bestGap = kNearM;
  for (const Face& f : Faces()) {
    const double length = std::hypot(f.bx - f.ax, f.by - f.ay);
    const double ux = (f.bx - f.ax) / length, uy = (f.by - f.ay) / length;
    // Into the field: away from the corner the station fills.
    double nx = uy, ny = -ux;
    if (nx * (field_constants::kFieldLength / 2 - f.ax) +
            ny * (field_constants::kFieldWidth / 2 - f.ay) <
        0) {
      nx = -nx;
      ny = -ny;
    }
    const double gap = (x - f.ax) * nx + (y - f.ay) * ny;
    const double along = (x - f.ax) * ux + (y - f.ay) * uy;
    if (gap < 0 || gap >= bestGap || along < -kPastEndM || along > length + kPastEndM) {
      continue;
    }
    bestGap = gap;
    best = {true, nx, ny, gap};
  }
  return best;
}

/**
 * The keep-out for a robot at (x, y, yaw) whose arm takes {@code poses} (where it is, and samples
 * of the rest of its move: Superstructure::RemainingArmPath), at the nearest station face.
 */
inline KeepOut For(double x, double y, double yaw, const std::vector<arm::ArmState>& poses) {
  KeepOut k = Nearest(x, y);
  if (!k.active) {
    return k;
  }
  double reach = -1e9;
  for (const auto& a : poses) {
    reach = std::max(reach, ReachToward(a, yaw, k.nx, k.ny));
  }
  k.lo = reach + kMarginM;
  return k;
}

}  // namespace station_clearance
