// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/ReefTracker.h"

#include <algorithm>
#include <cmath>

#include "FieldConstants.h"
#include "subsystems/ScoringTargets.h"

ReefTracker::View ReefTracker::Update(const frc::Pose2d& robot, bool red, bool disabled) {
  namespace reef = field_constants::reef;
  if (disabled) {
    m_algaeGone.fill(false);
  }
  View v;
  v.gap = scoring_targets::ReefBumperGap(robot, red);
  v.face = scoring_targets::NearestReefFace(robot, red);
  v.normal = reef::FaceNormal(v.face, red);
  // Into the reef is against the face's outward normal.
  v.facing.towardReef = -std::cos(robot.Rotation().Radians().value() - v.normal);
  v.facing.algaeHeight = reef::kHighAlgae[v.face] ? reef::kHighAlgaeHeight : reef::kLowAlgaeHeight;
  if (m_algaeGone[static_cast<std::size_t>(v.face)]) {
    v.facing.algaeHeight = -1;
  }
  return v;
}

void ReefTracker::AlgaeKnockedOff(const View& view) {
  m_algaeGone[static_cast<std::size_t>(view.face)] = true;
}

subsystems::Drivetrain::ReefKeepOut ReefTracker::KeepOut(const View& v,
                                                         const reef_clearance::Interval& free) {
  const bool near = v.Near();
  return {near,
          std::cos(v.normal),
          std::sin(v.normal),
          v.gap,
          near ? std::max(free.lo, kMinBumperGapM) : free.lo,
          free.hi};
}
