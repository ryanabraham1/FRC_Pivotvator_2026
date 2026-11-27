// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <optional>

#include <frc/DriverStation.h>

/**
 * Our alliance, from the Driver Station. Field poses in this code are blue-origin; red's are the
 * blue ones rotated 180 degrees about the field centre (field_constants::FlipRotational).
 */
namespace alliance {

/** Red; false when blue or not known yet (the field pose math then assumes blue). */
inline bool IsRed() {
  return frc::DriverStation::GetAlliance() == frc::DriverStation::Alliance::kRed;
}

/** Red or blue, or empty until the Driver Station has said. */
inline std::optional<bool> Red() {
  const auto a = frc::DriverStation::GetAlliance();
  return a ? std::optional<bool>{*a == frc::DriverStation::Alliance::kRed} : std::nullopt;
}

}  // namespace alliance
