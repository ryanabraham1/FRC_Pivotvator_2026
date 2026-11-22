// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "sim/Reefscape2025.h"

#include <cmath>
#include <numbers>

#include "FieldConstants.h"

namespace reefscape {
namespace fc = field_constants;
using mayhem::sim::Vec2;

namespace {
Point3 Flip(Point3 p, bool red) {
  return red ? Point3{fc::kFieldLength - p.x, fc::kFieldWidth - p.y, p.z} : p;
}
}  // namespace

void BuildField(mayhem::sim::Terrain& terrain, mayhem::sim::Obstacles& obstacles) {
  (void)terrain;  // REEFSCAPE has no ramps or bumps on the carpet
  obstacles.SetPerimeter(0, 0, fc::kFieldLength, fc::kFieldWidth, 0.0, 0.5, kPerimeterName);
  namespace barge = fc::barge;
  // GE-25200: overhead truss, center tower, net rims and end panels. Leave the lanes below open.
  const auto box = [&](const char* name, double x, double y, double dx, double dy, double bottom,
                       double top) {
    obstacles.AddBox(std::string{kBargePrefix} + "/" + name, barge::kNetX + x,
                     fc::kFieldWidth / 2 + y, 0.0, dx, dy, bottom, top);
  };
  box("truss", 0, 0, 0.305, fc::kFieldWidth, 1.57, 1.881);
  box("center_support", 0, 0, 0.305, 0.305, 0.0, 1.57);
  for (double side : {-1.0, 1.0}) {
    box("rim", side * barge::kRimHalfWidth, 0, 2 * barge::kRimRadius, 7.797,
        barge::kRimHeight - barge::kRimRadius, barge::kRimHeight + barge::kRimRadius);
    box("divider", 0, side * 0.156, 1.118, 0.007, 1.881, 2.567);
    box("end_panel", 0, side * 3.881, 1.118, 0.010, 1.881, 2.262);
  }
  // Thin strips approximate the net's curved cross-section, leaving the top unobstructed.
  constexpr int kStrips = 24;
  constexpr double kNetHalfWidth = barge::kRimHalfWidth - barge::kRimRadius;
  constexpr double kStripWidth = 2 * kNetHalfWidth / kStrips;
  constexpr double kNetLength = barge::kBlueNetMaxY - barge::kBlueNetMinY;
  const double netY = (barge::kBlueNetMaxY + barge::kBlueNetMinY - fc::kFieldWidth) / 2;
  for (int i = 0; i < kStrips; i++) {
    const double x = -kNetHalfWidth + (i + 0.5) * kStripWidth;
    const double z = barge::kNetBottomHeight + 1.18 * x * x;
    for (double side : {-1.0, 1.0}) {
      box("net", x, side * netY, kStripWidth, kNetLength, z - 0.012, z + 0.012);
    }
  }
  for (bool red : {false, true}) {
    // Reef base: a hexagon with its flats at the face apothem (vertices at apothem / cos 30).
    const double r = fc::reef::kFaceApothem / std::cos(std::numbers::pi / 6);
    std::vector<Vec2> hexagon;
    for (int i = 0; i < 6; i++) {
      const double a = fc::reef::FaceNormal(i, red) + std::numbers::pi / 6;
      const auto c = fc::reef::Center(red);
      hexagon.push_back({c.X().value() + r * std::cos(a), c.Y().value() + r * std::sin(a)});
    }
    obstacles.AddPolygon(std::string{kReefPrefix} + (red ? "_red" : "_blue"), hexagon, 0.0, 2.0);
    // Coral stations fill the field corners on each alliance's wall.
    namespace st = fc::station;
    const std::vector<Vec2> right{{st::kRightFaceAX, 0.0},
                                  {st::kRightFaceBX, st::kRightFaceBY},
                                  {st::kRightFaceAX, st::kRightFaceAY}};
    const std::vector<Vec2> left{{st::kLeftFaceAX, fc::kFieldWidth},
                                 {st::kLeftFaceAX, st::kLeftFaceAY},
                                 {st::kLeftFaceBX, st::kLeftFaceBY}};
    for (const auto* corner : {&right, &left}) {
      std::vector<Vec2> v = *corner;
      if (red) {
        for (auto& p : v) {
          p = {fc::kFieldLength - p[0], fc::kFieldWidth - p[1]};
        }
      }
      obstacles.AddPolygon(std::string{kStationPrefix} + (red ? "_red" : "_blue") +
                               (corner == &right ? "_right" : "_left"),
                           v, 0.0, 1.5);
    }
  }
}

Point3 FaceNormal(bool red, int face) {
  const double a = fc::reef::FaceNormal(face, red);
  return {std::cos(a), std::sin(a), 0};
}

Point3 FaceCenter(bool red, int face) {
  const auto c = fc::reef::Center(red);
  const Point3 n = FaceNormal(red, face);
  return {c.X().value() + n.x * fc::reef::kFaceApothem,
          c.Y().value() + n.y * fc::reef::kFaceApothem, 0};
}

Point3 BranchTip(bool red, int face, bool left, int level) {
  const auto c = fc::reef::Center(red);
  const Point3 n = FaceNormal(red, face);
  // Facing the reef, the robot's left is (n.y, -n.x).
  const double side = left ? 1.0 : -1.0;
  const double height = level == 2   ? fc::reef::kL2TipHeight
                        : level == 3 ? fc::reef::kL3TipHeight
                                     : fc::reef::kL4TipHeight;
  return {c.X().value() + n.x * fc::reef::kBranchRadius + side * fc::reef::kBranchHalfSpacing * n.y,
          c.Y().value() + n.y * fc::reef::kBranchRadius - side * fc::reef::kBranchHalfSpacing * n.x,
          height};
}

std::array<Point3, 2> ChuteExits(bool red) {
  namespace st = fc::station;
  const Point3 left{(st::kLeftFaceAX + st::kLeftFaceBX) / 2,
                    (st::kLeftFaceAY + st::kLeftFaceBY) / 2, st::kChuteHeight};
  const Point3 right{(st::kRightFaceAX + st::kRightFaceBX) / 2,
                     (st::kRightFaceAY + st::kRightFaceBY) / 2, st::kChuteHeight};
  return {Flip(left, red), Flip(right, red)};
}

std::vector<Point3> StartingAlgae() {
  std::vector<Point3> algae;
  for (bool red : {false, true}) {
    const auto c = fc::reef::Center(red);
    for (int face = 0; face < fc::reef::kFaces; face++) {
      const Point3 n = FaceNormal(red, face);
      algae.push_back(
          {c.X().value() + n.x * fc::reef::kAlgaeRadialPosition,
           c.Y().value() + n.y * fc::reef::kAlgaeRadialPosition,
           fc::reef::kHighAlgae[face] ? fc::reef::kHighAlgaeHeight : fc::reef::kLowAlgaeHeight});
    }
    for (double y : fc::staged::kY) {
      algae.push_back(Flip({fc::staged::kX, y, fc::staged::kAlgaeHeight}, red));
    }
  }
  return algae;
}

std::vector<Point3> StagedCoral() {
  std::vector<Point3> coral;
  for (bool red : {false, true}) {
    for (double y : fc::staged::kY) {
      coral.push_back(Flip({fc::staged::kX, y, 0.0}, red));
    }
  }
  return coral;
}

}  // namespace reefscape
