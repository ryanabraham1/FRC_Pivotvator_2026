// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <numbers>
#include <string_view>

#include <frc/apriltag/AprilTagFieldLayout.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Transform3d.h>
#include <units/angle.h>
#include <units/length.h>

namespace vision {

/** The 2025 REEFSCAPE welded field. Loaded once on first use. */
const frc::AprilTagFieldLayout& AprilTagLayout();

/**
 * Cameras. NOT IN THE CAD (00. Main Unconstrained has no camera mounts): these are the front
 * corners of the frame, 8 in up, looking 30 deg outward and 15 deg up so the reef tags are in view
 * while lining up. Set them to the real mounts (PhotonVision camera names and robot-to-camera
 * transforms) before trusting vision on the robot.
 */
struct Camera {
  /** The camera's name in PhotonVision. */
  std::string_view name;
  frc::Transform3d robotToCamera;
};
inline const frc::Transform3d kRobotToFrontLeftCam{11.0_in, 11.0_in, 8.0_in,
                                                   frc::Rotation3d{0_deg, -15_deg, 30_deg}};
inline const frc::Transform3d kRobotToFrontRightCam{11.0_in, -11.0_in, 8.0_in,
                                                    frc::Rotation3d{0_deg, -15_deg, -30_deg}};
inline const std::array<Camera, 2> kCameras = {Camera{"frontLeft", kRobotToFrontLeftCam},
                                               Camera{"frontRight", kRobotToFrontRightCam}};

inline constexpr double kMaxAmbiguity = 0.3;
inline constexpr double kMaxZError = 0.75;

/** Pose standard deviations for one tag at 1 m (m, rad); scaled by distance^2 / tag count. */
inline constexpr double kLinearStdDevBaseline = 0.02;
inline constexpr double kAngularStdDevBaseline = 0.99;
/** Per camera, to trust some more than others. */
inline constexpr std::array<double, 2> kCameraStdDevFactors = {1, 1};

/** Tags that are not on a reef (stations, processors, barge); observations using any of them are
 * trusted 1.3x less. Reef tags are 6-11 (red) and 17-22 (blue). */
inline constexpr std::array<short, 10> kNonReef = {1, 2, 3, 4, 5, 12, 13, 14, 15, 16};

namespace sim {
inline constexpr units::degree_t kHorizontalFov = 80_deg;
inline constexpr units::degree_t kVerticalFov = 64_deg;
inline constexpr units::meter_t kMaxRange = 6_m;
/** Tags seen more than this far off their facing direction are not detected. */
inline constexpr units::degree_t kMaxViewAngle = 70_deg;
inline constexpr double kSingleTagAmbiguity = 0.05;
}  // namespace sim

}  // namespace vision
