// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <array>
#include <string>
#include <vector>

#include "mayhem/sim/field.hpp"

/** The 2025 REEFSCAPE field for the physics engine, built from FieldConstants.h. */
namespace reefscape {

inline constexpr const char* kPerimeterName = "perimeter";
inline constexpr const char* kReefPrefix = "reef";
inline constexpr const char* kStationPrefix = "station";
inline constexpr const char* kBargePrefix = "barge";

/** Walls, reefs, coral stations and the barge structure. */
void BuildField(mayhem::sim::Terrain& terrain, mayhem::sim::Obstacles& obstacles);

struct Point3 {
  double x, y, z;
};
/** Tip of branch {@code left} of {@code face} at level 2..4 (blue-origin field frame). */
Point3 BranchTip(bool red, int face, bool left, int level);
/** Outward face normal (unit, field frame) and the face centre on the carpet. */
Point3 FaceNormal(bool red, int face);
Point3 FaceCenter(bool red, int face);
/** Where a coral comes out of each coral station's chute: [left station, right station]. */
std::array<Point3, 2> ChuteExits(bool red);
/** Reef algae (12, both reefs) and staged algae (6), with which alliance's side they are on. */
std::vector<Point3> StartingAlgae();
/** Staged coral standing under the staged algae. */
std::vector<Point3> StagedCoral();

}  // namespace reefscape
