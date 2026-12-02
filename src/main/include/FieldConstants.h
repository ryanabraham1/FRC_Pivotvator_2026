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

#include "mayhem/games/reefscape2025.hpp"

/**
 * 2025 REEFSCAPE field geometry (welded field), blue-origin metres and radians, for the robot code.
 * The numbers are Mayhem's (mayhem::games::reefscape2025, from the 2025 field drawings), the same
 * field the simulator plays on: change them there. The field is rotationally symmetric: the red
 * copy of any blue element is FlipRotational(blue).
 */
namespace field_constants {

inline constexpr double kFieldLength = mayhem::games::reefscape2025::kFieldLength;
inline constexpr double kFieldWidth = mayhem::games::reefscape2025::kFieldWidth;
inline constexpr double kInch = mayhem::games::reefscape2025::kInch;

/** Red copy of a blue point: rotated 180 degrees about the field centre. */
inline frc::Translation2d FlipRotational(const frc::Translation2d& blue) {
  return {units::meter_t{kFieldLength} - blue.X(), units::meter_t{kFieldWidth} - blue.Y()};
}
inline frc::Pose2d FlipRotational(const frc::Pose2d& blue) {
  return {FlipRotational(blue.Translation()), blue.Rotation() + frc::Rotation2d{180_deg}};
}

/** Blue starting line (robots start with bumpers touching it, on the barge side). */
inline constexpr double kStartingLineX = mayhem::games::reefscape2025::kStartingLineX;

namespace reef {
/** Blue reef centre (176.746 in, 158.501 in). */
inline constexpr double kCenterX = mayhem::games::reefscape2025::reef::kCenterX;
inline constexpr double kCenterY = mayhem::games::reefscape2025::reef::kCenterY;
/** Centre to each of the six flat faces (65.5 in across flats). */
inline constexpr double kFaceApothem = mayhem::games::reefscape2025::reef::kFaceApothem;
/** Centre to the branch pipes' tips (L2-L4), along a face normal. */
inline constexpr double kBranchRadius = mayhem::games::reefscape2025::reef::kBranchRadius;
/** Each face's two branches sit this far either side of the face centre. */
inline constexpr double kBranchHalfSpacing = mayhem::games::reefscape2025::reef::kBranchHalfSpacing;
/** Branch tip heights above the carpet. L2/L3 pipes point 35 deg up toward the robot; L4 is a
 * vertical post. */
inline constexpr double kL2TipHeight = mayhem::games::reefscape2025::reef::kL2TipHeight;
inline constexpr double kL3TipHeight = mayhem::games::reefscape2025::reef::kL3TipHeight;
inline constexpr double kL4TipHeight = mayhem::games::reefscape2025::reef::kL4TipHeight;
inline constexpr double kBranchPitchDeg = mayhem::games::reefscape2025::reef::kBranchPitchDeg;
/** L1 trough: front lip height and how far it stands out from the face. */
inline constexpr double kTroughHeight = mayhem::games::reefscape2025::reef::kTroughHeight;
inline constexpr double kTroughTopHeight = mayhem::games::reefscape2025::reef::kTroughTopHeight;
inline constexpr double kTroughDepth = mayhem::games::reefscape2025::reef::kTroughDepth;
/** Algae rest between the branches of each face: low (L2-L3) and high (L3-L4) centres. */
inline constexpr double kAlgaeRadialPosition =
    mayhem::games::reefscape2025::reef::kAlgaeRadialPosition;
inline constexpr double kLowAlgaeHeight = mayhem::games::reefscape2025::reef::kLowAlgaeHeight;
inline constexpr double kHighAlgaeHeight = mayhem::games::reefscape2025::reef::kHighAlgaeHeight;

/**
 * The six faces, by the outward normal's field angle (blue reef): AB faces the blue driver station
 * (180 deg), then counter-clockwise seen from above: KL (120), IJ (60), GH (0, facing the barge),
 * EF (-60), CD (-120). The first letter of each pair is the branch on the robot's left when it
 * faces the reef.
 */
inline constexpr int kFaces = mayhem::games::reefscape2025::reef::kFaces;
inline constexpr std::array<double, kFaces> kFaceNormalDeg =
    mayhem::games::reefscape2025::reef::kFaceNormalDeg;
inline constexpr std::array<const char*, kFaces> kFaceNames =
    mayhem::games::reefscape2025::reef::kFaceNames;
/** Which faces hold their algae high (L3-L4): AB, EF and IJ. */
inline constexpr std::array<bool, kFaces> kHighAlgae =
    mayhem::games::reefscape2025::reef::kHighAlgae;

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
inline constexpr double kRightFaceAX = mayhem::games::reefscape2025::station::kRightFaceAX,
                        kRightFaceAY = mayhem::games::reefscape2025::station::kRightFaceAY;
inline constexpr double kRightFaceBX = mayhem::games::reefscape2025::station::kRightFaceBX,
                        kRightFaceBY = mayhem::games::reefscape2025::station::kRightFaceBY;
inline constexpr double kLeftFaceAX = mayhem::games::reefscape2025::station::kLeftFaceAX,
                        kLeftFaceAY = mayhem::games::reefscape2025::station::kLeftFaceAY;
inline constexpr double kLeftFaceBX = mayhem::games::reefscape2025::station::kLeftFaceBX,
                        kLeftFaceBY = mayhem::games::reefscape2025::station::kLeftFaceBY;
/** Coral leaves the chute at this height (bottom of the opening). */
inline constexpr double kChuteHeight = mayhem::games::reefscape2025::station::kChuteHeight;
}  // namespace station

namespace processor {
/** Blue processor opening on the y = 0 wall (robots face -y to score). */
inline constexpr double kBlueX = mayhem::games::reefscape2025::processor::kBlueX;
inline constexpr double kBlueY = mayhem::games::reefscape2025::processor::kBlueY;
inline constexpr double kOpeningBottom = mayhem::games::reefscape2025::processor::kOpeningBottom;
inline constexpr double kOpeningTop = mayhem::games::reefscape2025::processor::kOpeningTop;
inline constexpr double kOpeningHalfWidth =
    mayhem::games::reefscape2025::processor::kOpeningHalfWidth;
}  // namespace processor

namespace barge {
/** Centre line of the barge (the nets hang over it). */
inline constexpr double kNetX = mayhem::games::reefscape2025::barge::kNetX;
// Welded field CAD, GE-25216 (outer tubes) and GE-25228 (sagging net).
inline constexpr double kBlueNetMinY = mayhem::games::reefscape2025::barge::kBlueNetMinY;
inline constexpr double kBlueNetMaxY = mayhem::games::reefscape2025::barge::kBlueNetMaxY;
inline constexpr double kRimHalfWidth = mayhem::games::reefscape2025::barge::kRimHalfWidth;
inline constexpr double kRimHeight = mayhem::games::reefscape2025::barge::kRimHeight;
inline constexpr double kRimRadius = mayhem::games::reefscape2025::barge::kRimRadius;
inline constexpr double kNetBottomHeight = mayhem::games::reefscape2025::barge::kNetBottomHeight;
}  // namespace barge

namespace staged {
/** Blue staged pieces ("lollipops": a coral standing up, an algae on top). */
inline constexpr double kX = mayhem::games::reefscape2025::staged::kX;
inline constexpr std::array<double, 3> kY = mayhem::games::reefscape2025::staged::kY;
inline constexpr double kAlgaeHeight = mayhem::games::reefscape2025::staged::kAlgaeHeight;
}  // namespace staged

}  // namespace field_constants
