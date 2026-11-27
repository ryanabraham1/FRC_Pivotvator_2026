// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "AutoAlign.h"

#include <cmath>
#include <span>

#include <frc/geometry/Transform2d.h>

#include "subsystems/ScoringTargets.h"
#include "subsystems/Superstructure.h"
#include "subsystems/swerve/Drivetrain.h"
#include "subsystems/swerve/SwerveConstants.h"

namespace align = swerve_constants::align;

void AutoAlign::UpdateTarget(const Superstructure& ss, const frc::Pose2d& robot, bool red) {
  const auto target = scoring_targets::For(ss.GetGoal(), ss.HasCoral(), robot, red, ss.BackSide());
  if (!target) {
    m_target.reset();
    m_targetNameLog.Set("");
    m_fieldObject->SetPoses(std::span<const frc::Pose2d>{});
    return;
  }
  if (!m_target || m_backIn != target->backIn ||
      m_target->Translation().Distance(target->pose.Translation()).value() > 0.05) {
    m_committed = false;  // a new target
  }
  m_target = target->pose;
  m_backIn = target->backIn;
  m_targetNameLog.Set(target->name);
  m_fieldObject->SetPose(target->pose);
}

void AutoAlign::Drive(subsystems::Drivetrain& drive, const Superstructure& ss, double maxSpeed,
                      bool red) {
  const frc::Pose2d& target = *m_target;
  const frc::Pose2d& pose = drive.State().Pose;
  const frc::Translation2d rel =
      (pose.Translation() - target.Translation()).RotateBy(-target.Rotation());
  // Outward from the target (away from the reef / station / wall), in its own frame: behind it
  // when the robot faces in, ahead of it when it backs in.
  const double outward = m_backIn ? 1.0 : -1.0;
  const double out = outward * rel.X().value();
  const auto backedOut = [&](double distance) {
    return target.TransformBy(
        frc::Transform2d{units::meter_t{outward * distance}, 0_m, frc::Rotation2d{}});
  };
  const bool highAlgae = ss.GetGoal() == Superstructure::Goal::INTAKE_ALGAE_HIGH;
  // High algae: room for the elevator to pass the branch tips before driving in.
  constexpr double kHighAlgaeWaitM = 0.30;
  const double armWaitDistance = highAlgae ? kHighAlgaeWaitM : align::kArmWaitDistance;
  const bool armReady = highAlgae ? ss.NearGoal() : ss.AtGoal();
  const bool inLane = out > -0.05 && std::abs(rel.Y().value()) < align::kLaneHalfWidth;
  if (!inLane && pose.Translation().Distance(target.Translation()).value() > 0.10) {
    drive.DriveToPose(backedOut(align::kApproachDistance), maxSpeed, align::kMaxOmega, 0.08, 0.1);
    m_aligned = false;
  } else if (!m_committed && !armReady &&
             (highAlgae ||
              (out < armWaitDistance && scoring_targets::ReefBumperGap(target, red) > 0.5))) {
    // Wait in the lane for the arm to clear the structure (the reef keep-out also limits the
    // approach as the arm passes the pipes).
    drive.DriveToPose(backedOut(armWaitDistance), maxSpeed, align::kMaxOmega);
    m_aligned = false;
  } else {
    m_aligned = drive.DriveToPose(target, maxSpeed, align::kMaxOmega);
    // In with the arm set: stay in while the arm finishes (lowering onto a staged coral, say)
    // instead of backing out to wait again.
    if (ss.AtGoal() && out < align::kCommitDistance) {
      m_committed = true;
    }
  }
  m_alignedLog.Set(m_aligned);
}

void AutoAlign::Release() {
  m_aligned = false;
  m_alignedLog.Set(false);
  m_committed = false;
}
