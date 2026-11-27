// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/ScoringSide.h"

#include "subsystems/ScoringTargets.h"

namespace scoring_side {

using Goal = Superstructure::Goal;

std::optional<bool> BackSide(const Inputs& in) {
  const bool level =
      in.goal == Goal::PREP_L2 || in.goal == Goal::PREP_L3 || in.goal == Goal::PREP_L4;
  const bool newGoal = in.goal != in.chosenFor;
  if (in.goal == Goal::PREP_BARGE) {
    if (in.autoRunning) {
      return in.autoBackSide;
    }
    if (!newGoal && in.aimingOrScoring) {
      return std::nullopt;
    }
    const auto facingNet = scoring_targets::BargePose(in.robot, in.red).Rotation();
    const double forward = (in.robot.Rotation() - facingNet).Cos();
    const double threshold = in.backSideNow ? kBargeSideDeadband : -kBargeSideDeadband;
    return forward < (newGoal ? 0.0 : threshold);
  }
  if (level) {
    if (!newGoal) {
      return std::nullopt;
    }
    return in.autoRunning ? in.autoBackSide : scoring_targets::ReefIsBehind(in.robot, in.red);
  }
  return false;
}

std::optional<bool> StagedAlgae(Goal goal, bool autoRunning, bool aligning) {
  if (goal != Goal::INTAKE_ALGAE_GROUND) {
    return false;
  }
  if (!autoRunning && aligning) {
    return true;
  }
  return std::nullopt;
}

}  // namespace scoring_side
