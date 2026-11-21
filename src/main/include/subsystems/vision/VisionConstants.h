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

// Camera names, must match names configured on coprocessor
/**
 * Cameras. NOT IN THE CAD (00. Main Unconstrained has no camera mounts): these are the front
 * corners of the frame, 8 in up, looking 30 deg outward and 15 deg up so the reef tags are in view
 * while lining up. Set them to the real mounts (PhotonVision camera names and robot-to-camera
 * transforms) before trusting vision on the robot.
 */
inline constexpr std::string_view kFrontLeftCam = "frontLeft";
inline constexpr std::string_view kFrontRightCam = "frontRight";

inline const frc::Transform3d kRobotToFrontLeftCam{11.0_in, 11.0_in, 8.0_in,
                                                   frc::Rotation3d{0_deg, -15_deg, 30_deg}};
inline const frc::Transform3d kRobotToFrontRightCam{11.0_in, -11.0_in, 8.0_in,
                                                    frc::Rotation3d{0_deg, -15_deg, -30_deg}};

inline constexpr double kMaxAmbiguity = 0.3;
inline constexpr double kMaxZError = 0.75;

// Standard deviation baselines, for 1 meter distance and 1 tag
// (Adjusted automatically based on distance and # of tags)
inline constexpr double kLinearStdDevBaseline = 0.02;   // Meters
inline constexpr double kAngularStdDevBaseline = 0.99;  // Radians

// Standard deviation multipliers for each camera
// (Adjust to trust some cameras more than others)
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
