// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>

#include <frc/geometry/Pose2d.h>

#include "subsystems/ReefClearance.h"
#include "subsystems/swerve/Drivetrain.h"

/**
 * Where the robot is against its alliance's reef, for the arm's reef keep-out
 * (Superstructure::SetReefContext) and the drive's (Drivetrain::SetReefKeepOut). It also remembers
 * which faces' algae the arm has knocked off, so the arm's later moves are not planned around an
 * algae that is gone. That memory lasts until the robot is disabled (a new match).
 */
class ReefTracker {
 public:
  /** Closer than this (bumper gap, m) the robot is "at" the reef: the keep-out is on. */
  static constexpr double kNearM = 1.0;
  /** At the reef the drive keeps the bumpers at least this far off it (m). Scoring poses stand
   * scoring_targets::kContactGapM (2 cm) off. */
  static constexpr double kMinBumperGapM = 0.012;

  struct View {
    /** Bumper gap to the nearest face (m) and that face (0..5). */
    double gap;
    int face;
    /** The face's outward normal (rad, field frame). */
    double normal;
    reef_clearance::Facing facing;
    bool Near() const { return gap < kNearM; }
  };

  /** The reef as seen from {@code robot} now. Forgets knocked-off algae while disabled. */
  View Update(const frc::Pose2d& robot, bool red, bool disabled);
  /** The arm has gone through the near face's algae: from now on it is gone. */
  void AlgaeKnockedOff(const View& view);

  /** The drive's keep-out for the arm's free stretch of gaps {@code free}. */
  static subsystems::Drivetrain::ReefKeepOut KeepOut(const View& view,
                                                     const reef_clearance::Interval& free);

 private:
  std::array<bool, 6> m_algaeGone{};
};
