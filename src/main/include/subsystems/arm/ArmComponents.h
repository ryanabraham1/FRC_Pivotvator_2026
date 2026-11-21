// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <frc/geometry/Pose3d.h>

#include "subsystems/arm/ArmKinematics.h"

namespace arm {

/**
 * The arm's moving parts in the AdvantageScope robot model (tools/sim/robot-cad.json, in this
 * order). Each part's mesh is stored in the robot frame at its CAD pose with its joint origin
 * subtracted, so its logged pose is: the joint origin moved by the joint, and the part's rotation.
 */
enum class Component { kFixedStage, kStage1, kCarriage, kEndEffector };

/** Wrist axis with the arm at its CAD pose (pivot 0, extension 0): the end effector's origin. */
inline Point WristAtCadPose() { return Wrist(ArmState{}); }

inline frc::Pose3d ComponentPose(const ArmState& a, Component c) {
  // A positive pivot raises the front: a rotation about the robot's -y axis (negative pitch).
  const double c0 = std::cos(a.pivot), s0 = std::sin(a.pivot);
  auto pose = [](double x, double z, double pitchUp) {
    return frc::Pose3d{units::meter_t{x}, 0_m, units::meter_t{z},
                       frc::Rotation3d{0_rad, units::radian_t{-pitchUp}, 0_rad}};
  };
  switch (c) {
    case Component::kFixedStage:
      return pose(kPivotX, kPivotZ, a.pivot);
    case Component::kStage1: {
      const double s = Stage1Travel(a.extension);
      return pose(kPivotX + s * c0, kPivotZ + s * s0, a.pivot);
    }
    case Component::kCarriage:
      return pose(kPivotX + a.extension * c0, kPivotZ + a.extension * s0, a.pivot);
    case Component::kEndEffector:
    default: {
      const Point w = Wrist(a);
      return pose(w.x, w.z, EndEffectorAngle(a));
    }
  }
}

}  // namespace arm
