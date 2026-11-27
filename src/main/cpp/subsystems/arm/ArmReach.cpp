// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "subsystems/arm/ArmReach.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/arm/WristConstants.h"

namespace arm_reach {

namespace sp = arm_setpoints;

Plan Next(const Request& r) {
  const arm::ArmState& now = r.now;
  const double pivotTarget = r.pivotTarget;
  const double wristTarget = r.wristTarget;
  double extension = r.extension;
  const double pivotAhead = now.pivot + r.pivotVelocity * sp::kReachLookaheadS;
  if (r.rearBarge && std::abs(now.wrist - r.goalWrist) > kRearBargeWristDeg * arm::kDeg) {
    // The loaded wrist has to turn up before the carriage can rise at the rear shot.
    extension = std::min(extension, sp::kAlgaeHigh.extensionM);
  }
  const bool elevatorIn = now.extension <= sp::kReachElevatorInM;
  const bool pivotArrived =
      std::abs(now.pivot - pivotTarget) < sp::kReachPivotArrivedDeg * arm::kDeg;
  double turnTo = now.wrist;
  const double step = (wristTarget > now.wrist ? kWristStepDeg : -kWristStepDeg) * arm::kDeg;
  bool blocked = false;
  while (turnTo != wristTarget) {
    const double next =
        std::abs(wristTarget - turnTo) <= std::abs(step) ? wristTarget : turnTo + step;
    const double room =
        arm::MaxLegalExtension(now.pivot, next, elevatorIn ? 0.0 : sp::kReachMarginM);
    if (room < (elevatorIn ? -arm::kReachToleranceM : now.extension - 0.01)) {
      blocked = true;
      break;
    }
    turnTo = next;
  }
  // Waiting for the pivot only helps if the turn fits somewhere on the pivot's way.
  bool fitsOnTheWay = false;
  if (blocked && elevatorIn) {
    const double stuck =
        std::abs(wristTarget - turnTo) <= std::abs(step) ? wristTarget : turnTo + step;
    for (int k = 1; k <= kTurnFitSamples && !fitsOnTheWay; k++) {
      fitsOnTheWay = arm::MaxLegalExtension(now.pivot + (pivotTarget - now.pivot) * k /
                                                            static_cast<double>(kTurnFitSamples),
                                            stuck) >= -arm::kReachToleranceM;
    }
  }
  if (blocked && elevatorIn &&
      (pivotArrived || !fitsOnTheWay || now.pivot < sp::kReachFlatPivotDeg * arm::kDeg)) {
    turnTo = wristTarget;
  } else if (!blocked && elevatorIn && !pivotArrived &&
             arm::MaxLegalExtension(pivotAhead, wristTarget) < -arm::kReachToleranceM) {
    // At its target already, but where the pivot is taking it that is over the limit: the
    // angle nearby that reaches least, until the pivot is through.
    double best = arm::ReachBeyondFrame({pivotAhead, 0.0, wristTarget});
    for (int k = -kLeastReachSteps; k <= kLeastReachSteps; k++) {
      const double w = std::clamp(wristTarget + k * kWristStepDeg * arm::kDeg,
                                  wrist::kMinRotations * 2 * std::numbers::pi,
                                  wrist::kMaxRotations * 2 * std::numbers::pi);
      const double reach = arm::ReachBeyondFrame({pivotAhead, 0.0, w});
      if (reach < best - kLeastReachGainM &&
          arm::EndEffectorClearance({pivotAhead, 0.0, w}, r.holdingAlgae) >= sp::kSwingClearanceM &&
          arm::EndEffectorClearance({now.pivot, 0.0, w}, r.holdingAlgae) >= sp::kSwingClearanceM) {
        best = reach;
        turnTo = w;
      }
    }
  }
  double limit = arm::kMaxExtensionM;
  const double stretch = std::clamp(wristTarget - now.wrist, -sp::kReachWristAheadDeg * arm::kDeg,
                                    sp::kReachWristAheadDeg * arm::kDeg);
  for (double pivot : {now.pivot, pivotAhead}) {
    for (int k = 0; k <= kStretchSamples; k++) {
      limit =
          std::min(limit, arm::MaxLegalExtension(
                              pivot, now.wrist + stretch * k / static_cast<double>(kStretchSamples),
                              sp::kReachMarginM));
    }
  }
  return {std::max(0.0, std::min(extension, limit)), turnTo};
}

}  // namespace arm_reach
