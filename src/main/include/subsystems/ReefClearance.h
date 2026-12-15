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
#include <limits>
#include <vector>

#include "FieldConstants.h"
#include "subsystems/arm/ArmKinematics.h"

/**
 * Where the arm can be relative to the reef, from the reef's real pipes (the 2025 field model,
 * the same ones the sim's arm-in-the-reef check uses), its base and its algae.
 *
 * Instead of one fixed "stay this far away while the arm moves" distance, this works out, for an
 * arm pose (or the rest of an arm move), which bumper-to-reef gaps would put some part of the arm
 * (elevator stages, end effector outline) into a pipe: a set of blocked gap intervals. The robot
 * may then drive straight in while the arm moves, as long as it never drives into a blocked gap;
 * the drivetrain slows it only when the arm is late (Drivetrain::SetReefKeepOut).
 *
 * The arm is in the robot's x-z plane; the robot is taken as lined up on a branch (the branch's
 * pipes in that plane: the worst case), at an angle to the face normal of `facing`.
 */
namespace reef_clearance {

/** Clearance kept from every pipe, the base and an algae while the arm moves (m). */
inline constexpr double kMarginM = 0.02;
/**
 * At the scoring pose itself: the CAD poses sit closer than that (front L4: the elevator's
 * bottom stage 6 mm off the post; front L3: the end effector's open end 3 mm off the pipe tip the
 * coral goes onto), and the robot only drives that last bit in once the arm is set.
 */
inline constexpr double kPoseMarginM = 0.002;
/**
 * How far the pose estimate wanders while the robot sits still (vision updates: about +-1 cm in
 * the sim). A move already under way stops only when its pose touches something even with the
 * robot this much farther out than the estimate says: the scoring poses sit within millimetres of
 * a pipe, so estimate noise alone would otherwise stop and restart the arm every few loops.
 */
inline constexpr double kPoseNoiseM = 0.015;
// The reef's pipes and base, as the field has them (Mayhem's game, the same the simulator uses).
inline constexpr double kPipeRadiusM = mayhem::games::reefscape2025::reef::kPipeRadiusM;
/** The base under the trough: flats 0.82 m from the centre, up to 0.47 m. */
inline constexpr double kBaseApothemM = mayhem::games::reefscape2025::reef::kBaseApothemM,
                        kBaseTopM = mayhem::games::reefscape2025::reef::kBaseTopM;

/** One branch's pipes (r out from the reef centre along the face normal, z up). */
using Pipe = mayhem::games::reefscape2025::reef::Pipe;
inline constexpr auto kBranchPipes = mayhem::games::reefscape2025::reef::kBranchPipes;
inline constexpr std::size_t kL4Post = mayhem::games::reefscape2025::reef::kL4Post;

struct Interval {
  double lo, hi;
};

/** Blocked bumper gaps (m), unsorted, may overlap. */
using Blocked = std::vector<Interval>;

/** How the arm sits relative to the nearest reef face. */
struct Facing {
  /** cos of the angle between the robot's +x and the direction into the reef (face normal). */
  double towardReef = 0;
  /** That face's algae height (m), or < 0 for none to count. */
  double algaeHeight = -1;
  /**
   * The end effector holds a coral. The L4 post can then only go into the coral's bore, lined up
   * with it, which no move does: the channel between the wheel stacks is not open to the post.
   */
  bool holdingCoral = false;
};

namespace detail {
/** r-extent at height z of a capsule (segment, radius rho) in the r-z plane; false if none. */
inline bool CapsuleAt(const Pipe& p, double rho, double z, double& lo, double& hi) {
  lo = std::numeric_limits<double>::infinity();
  hi = -lo;
  constexpr int kSamples = 32;
  // Only the samples within rho of z can count: start and stop one sample beyond where the line
  // crosses z -+ rho (each sample is still checked below, so the result is the same as scanning
  // them all; this runs ~10^5 times a loop).
  int first = 0, last = kSamples;
  if (p.z1 != p.z0) {
    const double ta = (z - rho - p.z0) / (p.z1 - p.z0), tb = (z + rho - p.z0) / (p.z1 - p.z0);
    first = std::max(0, static_cast<int>(std::floor(std::min(ta, tb) * kSamples)) - 1);
    last = std::min(kSamples, static_cast<int>(std::ceil(std::max(ta, tb) * kSamples)) + 1);
  }
  for (int k = first; k <= last; k++) {
    const double t = static_cast<double>(k) / kSamples;
    const double r = p.r0 + (p.r1 - p.r0) * t, zs = p.z0 + (p.z1 - p.z0) * t;
    const double dz = zs - z;
    if (std::abs(dz) > rho) {
      continue;
    }
    const double w = std::sqrt(rho * rho - dz * dz);
    lo = std::min(lo, r - w);
    hi = std::max(hi, r + w);
  }
  return lo <= hi;
}

/** Adds the gaps at which a point (u toward the reef from the robot centre, z) is in something. */
inline void AddPoint(double u, double z, bool inChannel, const Facing& f, double margin,
                     Blocked& out) {
  // Robot centre at r = apothem + half bumper + gap, so the point is at r = that - u.
  const double offset = u - field_constants::reef::kFaceApothem - arm::kBumperHalfLengthM;
  for (std::size_t i = 0; i < kBranchPipes.size(); i++) {
    if (inChannel && i == kL4Post && !f.holdingCoral) {
      continue;  // the post goes in between the wheel stacks (where a scored coral was)
    }
    double lo = 0, hi = 0;
    if (CapsuleAt(kBranchPipes[i], kPipeRadiusM + margin, z, lo, hi)) {
      out.push_back({lo + offset, hi + offset});
    }
  }
  // (Within the bumpers' footprint the bumpers meet the base first.)
  if (z < kBaseTopM + margin && u > arm::kBumperHalfLengthM) {
    out.push_back({-1e9, kBaseApothemM + margin + offset});
  }
  if (f.algaeHeight > 0) {
    const double rho = arm::kAlgaeRadiusM + margin, dz = z - f.algaeHeight;
    if (std::abs(dz) < rho) {
      const double w = std::sqrt(rho * rho - dz * dz);
      out.push_back({field_constants::reef::kAlgaeRadialPosition - w + offset,
                     field_constants::reef::kAlgaeRadialPosition + w + offset});
    }
  }
}
}  // namespace detail

namespace detail {
/**
 * Adds the gaps blocked for the end effector at pose {@code a}, each point of it with the margin
 * widened by its distance from the wrist axis times {@code perRadius}.
 */
inline void AddEndEffector(const arm::ArmState& a, const Facing& f, double margin, double perRadius,
                           Blocked& out) {
  // The end effector's CAD outline (a held coral stays inside it).
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); i++) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 4; k++) {
      const double t = k / 4.0;
      const double along = p[0] + (q[0] - p[0]) * t, across = p[1] + (q[1] - p[1]) * t;
      const arm::Point w = arm::EndEffectorPoint(a, along, across);
      AddPoint(w.x * f.towardReef, w.z, along > 0.06 && along < 0.20, f,
               margin + std::hypot(along, across) * perRadius, out);
    }
  }
}
}  // namespace detail

/** Adds the gaps blocked for one arm pose. */
inline void AddPose(const arm::ArmState& a, const Facing& f, Blocked& out,
                    double margin = kMarginM) {
  // The elevator stages (0.07-0.21 m below the elevator line, the wrist side; CAD).
  const double length = arm::kWristAlongM + a.extension + 0.04;
  for (int k = 0; k <= 16; k++) {
    for (double below : {0.07, 0.14, 0.21}) {
      const arm::Point p = arm::ElevatorPoint(a.pivot, length * k / 16, below);
      detail::AddPoint(p.x * f.towardReef, p.z, false, f, margin, out);
    }
  }
  detail::AddEndEffector(a, f, margin, 0.0, out);
}

/** How far the end effector's outline reaches from the wrist axis (m): about 0.34. */
inline const double kEndEffectorReachM = [] {
  double reach = 0;
  for (const auto& p : arm::kEndEffectorHull) {
    reach = std::max(reach, std::hypot(p[0], p[1]));
  }
  return reach;
}();

/**
 * The longest step (rad) AddWristTurn takes along a turn, and the most steps it takes (a longer
 * turn takes longer steps; the check runs every loop).
 */
inline constexpr double kWristTurnStepRad = 3.0 * arm::kDeg;
inline constexpr int kWristTurnMaxSteps = 10;

/**
 * Adds the gaps blocked for the end effector anywhere on a wrist turn from {@code a.wrist} to
 * {@code toWrist}, the rest of pose {@code a} as it is (the wrist turns at its own speed, so it may
 * be at any angle of the turn there). The turn is taken in equal steps, each point of the end
 * effector with the margin widened by the furthest it gets from where it is at the nearest step:
 * its distance from the wrist axis times half a step. (The elevator is AddPose's: it is the same
 * at any wrist angle.)
 */
inline void AddWristTurn(const arm::ArmState& a, double toWrist, const Facing& f, Blocked& out,
                         double margin = kMarginM) {
  const double turn = std::abs(toWrist - a.wrist);
  const int steps =
      std::clamp(static_cast<int>(std::ceil(turn / kWristTurnStepRad)), 1, kWristTurnMaxSteps);
  const double perRadius = (turn / steps) / 2;
  // Nothing within the end effector's reach round the wrist (with the widest margin): nothing
  // on the turn touches anything.
  const arm::Point w = arm::Wrist(a);
  const double u = w.x * f.towardReef, reach = margin + kEndEffectorReachM * (1 + perRadius);
  Blocked near;
  detail::AddPoint(u, w.z, false, f, reach, near);
  if (near.empty() && !(w.z - reach < kBaseTopM && u + reach > arm::kBumperHalfLengthM)) {
    return;
  }
  for (int i = 0; i <= steps; i++) {
    arm::ArmState at = a;
    at.wrist = a.wrist + (toWrist - a.wrist) * i / steps;
    detail::AddEndEffector(at, f, margin, perRadius, out);
  }
}

/** True if gap g is in a blocked interval. */
inline bool IsBlocked(const Blocked& b, double g) {
  return std::any_of(b.begin(), b.end(), [g](const Interval& i) { return g >= i.lo && g <= i.hi; });
}

/**
 * The free stretch of gaps around g: the robot may move between lo and hi (m) without the arm
 * reaching into anything. lo = hi = g when g itself is blocked.
 */
inline Interval FreeAround(const Blocked& b, double g) {
  if (IsBlocked(b, g)) {
    return {g, g};
  }
  Interval free{-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
  for (const auto& i : b) {
    if (i.hi < g) {
      free.lo = std::max(free.lo, i.hi);
    } else if (i.lo > g) {
      free.hi = std::min(free.hi, i.lo);
    }
  }
  return free;
}

}  // namespace reef_clearance
