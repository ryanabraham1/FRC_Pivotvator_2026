// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <optional>
#include <string>

#include <frc/geometry/Pose2d.h>
#include <frc/smartdashboard/FieldObject2d.h>

#include "logging/Logger.h"

class Superstructure;
namespace subsystems {
class Drivetrain;
}

/**
 * Auto-align (right bumper held): drives to the superstructure goal's target, which is the nearest
 * branch for a level, the nearest reef face for algae, the nearest coral station, the processor,
 * or the barge spot (scoring_targets::For).
 *
 * It comes in square: from off to the side of the target's lane it first goes to a point backed
 * out along the target's heading, so the straight line in never clips the reef or a station
 * corner. Until the arm has reached its goal it waits back in the lane wherever the arm still
 * needs room; once in with the arm set it commits and stays in.
 */
class AutoAlign {
 public:
  /** {@code fieldObject}: where the target is drawn on the dashboard field. */
  explicit AutoAlign(frc::FieldObject2d* fieldObject) : m_fieldObject{fieldObject} {}

  /** Picks the target for the goal as it is now. Call once per loop. */
  void UpdateTarget(const Superstructure& superstructure, const frc::Pose2d& robot, bool red);
  /** The pose the right bumper drives to right now, if the goal has one. */
  const std::optional<frc::Pose2d>& Target() const { return m_target; }
  /** Last loop's drive reached the target (within DriveToPose's tolerances). */
  bool Aligned() const { return m_aligned; }

  /** One loop of driving to the target (Target() must be set), at most {@code maxSpeed} m/s. */
  void Drive(subsystems::Drivetrain& drive, const Superstructure& superstructure, double maxSpeed,
             bool red);
  /** The driver has the drive: the next align starts over. */
  void Release();

 private:
  frc::FieldObject2d* m_fieldObject;
  std::optional<frc::Pose2d> m_target;
  /** The target is backed into (station, reef back side): its outside is ahead of it. */
  bool m_backIn = false;
  /** Driven in with the arm at its goal: no more waiting back for the arm on this target. */
  bool m_committed = false;
  bool m_aligned = false;
  logging::Output<std::string> m_targetNameLog{"AutoAlign/TargetName"};
  logging::Output<bool> m_alignedLog{"AutoAlign/Aligned"};
};
