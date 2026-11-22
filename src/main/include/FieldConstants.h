// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <cmath>
#include <numbers>

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>

/**
 * 2025 REEFSCAPE field geometry (welded field), blue-origin metres and radians. Values are from
 * the 2025 field drawings (the same numbers WPILib's 2025-reefscape-welded AprilTag layout and
 * Mayhem's reefscape-2025.json field use). The field is rotationally symmetric: the red copy of
 * any blue element is FlipRotational(blue).
 */
namespace field_constants {

inline constexpr double kFieldLength = 17.548;
inline constexpr double kFieldWidth = 8.052;
inline constexpr double kInch = 0.0254;

/** Red copy of a blue point: rotated 180 degrees about the field centre. */
inline frc::Translation2d FlipRotational(const frc::Translation2d& blue) {
  return {units::meter_t{kFieldLength} - blue.X(), units::meter_t{kFieldWidth} - blue.Y()};
}
inline frc::Pose2d FlipRotational(const frc::Pose2d& blue) {
  return {FlipRotational(blue.Translation()), blue.Rotation() + frc::Rotation2d{180_deg}};
}

/** Blue starting line (robots start with bumpers touching it, on the barge side). */
inline constexpr double kStartingLineX = 7.6057;

namespace reef {
/** Blue reef centre (176.746 in, 158.501 in). */
inline constexpr double kCenterX = 4.4893;
inline constexpr double kCenterY = 4.0259;
/** Centre to each of the six flat faces (65.5 in across flats). */
inline constexpr double kFaceApothem = 32.75 * kInch;
/** Centre to the branch pipes' tips (L2-L4), along a face normal. */
inline constexpr double kBranchRadius = 30.738 * kInch;
/** Each face's two branches sit this far either side of the face centre. */
inline constexpr double kBranchHalfSpacing = 6.469 * kInch;
/** Branch tip heights above the carpet. L2/L3 pipes point 35 deg up toward the robot; L4 is a
 * vertical post. */
inline constexpr double kL2TipHeight = 31.875 * kInch;
inline constexpr double kL3TipHeight = 47.625 * kInch;
inline constexpr double kL4TipHeight = 72.0 * kInch;
inline constexpr double kBranchPitchDeg = 35.0;
/** L1 trough: front lip height and how far it stands out from the face. */
inline constexpr double kTroughHeight = 18.0 * kInch;
inline constexpr double kTroughTopHeight = 25.5 * kInch;
inline constexpr double kTroughDepth = 6.0 * kInch;
/** Algae rest between the branches of each face: low (L2-L3) and high (L3-L4) centres. */
inline constexpr double kAlgaeRadialPosition = 0.83;
inline constexpr double kLowAlgaeHeight = 0.95;
inline constexpr double kHighAlgaeHeight = 1.35;

/**
 * The six faces, by the outward normal's field angle (blue reef): AB faces the blue driver station
 * (180 deg), then counter-clockwise seen from above: KL (120), IJ (60), GH (0, facing the barge),
 * EF (-60), CD (-120). The first letter of each pair is the branch on the robot's left when it
 * faces the reef.
 */
inline constexpr int kFaces = 6;
inline constexpr std::array<double, kFaces> kFaceNormalDeg = {180, 240, 300, 0, 60, 120};
inline constexpr std::array<const char*, kFaces> kFaceNames = {"AB", "CD", "EF", "GH", "IJ", "KL"};
/** Which faces hold their algae high (L3-L4): AB, EF and IJ. */
inline constexpr std::array<bool, kFaces> kHighAlgae = {true, false, true, false, true, false};

inline frc::Translation2d Center(bool red) {
  const frc::Translation2d blue{units::meter_t{kCenterX}, units::meter_t{kCenterY}};
  return red ? FlipRotational(blue) : blue;
}
/** Outward face normal angle (rad) for face {@code face} of this alliance's reef. */
inline double FaceNormal(int face, bool red) {
  const double a = kFaceNormalDeg[face] * std::numbers::pi / 180.0;
  return red ? a + std::numbers::pi : a;
}
}  // namespace reef

namespace station {
/**
 * Blue coral stations: the right one (as the blue drivers see it) in the y = 0 corner, the left one
 * in the y = 8.052 corner. Each face runs between two points on the walls; robots load facing it.
 */
inline constexpr double kRightFaceAX = 0.0, kRightFaceAY = 1.312;
inline constexpr double kRightFaceBX = 1.703, kRightFaceBY = 0.0;
inline constexpr double kLeftFaceAX = 0.0, kLeftFaceAY = 6.740;
inline constexpr double kLeftFaceBX = 1.703, kLeftFaceBY = 8.052;
/** Coral leaves the chute at this height (bottom of the opening). */
inline constexpr double kChuteHeight = 37.5 * kInch;
}  // namespace station

namespace processor {
/** Blue processor opening on the y = 0 wall (robots face -y to score). */
inline constexpr double kBlueX = 5.988;
inline constexpr double kBlueY = 0.0;
inline constexpr double kOpeningBottom = 7.0 * kInch;
inline constexpr double kOpeningTop = 27.0 * kInch;
inline constexpr double kOpeningHalfWidth = 14.0 * kInch;
}  // namespace processor

namespace barge {
/** Centre line of the barge (the nets hang over it). */
inline constexpr double kNetX = kFieldLength / 2;
// Welded field CAD, GE-25216 (outer tubes) and GE-25228 (sagging net).
inline constexpr double kBlueNetMinY = kFieldWidth / 2 + 0.165;
inline constexpr double kBlueNetMaxY = kFieldWidth / 2 + 3.822;
inline constexpr double kRimHalfWidth = 0.508;
inline constexpr double kRimHeight = 2.224;
inline constexpr double kRimRadius = 0.015;
inline constexpr double kNetBottomHeight = 1.908;
}  // namespace barge

namespace staged {
/** Blue staged pieces ("lollipops": a coral standing up, an algae on top). */
inline constexpr double kX = 48.0 * kInch;
inline constexpr std::array<double, 3> kY = {5.855, 4.026, 2.197};
inline constexpr double kAlgaeHeight = 0.51;
}  // namespace staged

}  // namespace field_constants
