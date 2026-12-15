// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <cstdint>
#include <functional>
#include <random>
#include <utility>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Transform3d.h>

#include "subsystems/vision/VisionIO.h"

/**
 * Simulated AprilTag camera. Each loop it finds the tags of the field layout that the camera would
 * see from the robot's pose (in front of the lens, inside the field of view and range, facing the
 * camera) and reports a pose observation the way the PhotonVision IO does: a multi-tag estimate
 * when two or more are visible, a single-tag estimate otherwise.
 *
 * It replaces PhotonLib's VisionSystemSim, which is much heavier (and whose desktop libraries are
 * not available to the desktop build). Optional Gaussian noise; zero by default so simulation runs
 * are deterministic. The noise is the same numbers on every platform (the standard library's
 * normal_distribution is not: libstdc++ and MSVC draw different values from the same seed), and
 * the seed picks which numbers, so a test can try several.
 */
class VisionIOSim : public VisionIO {
 public:
  VisionIOSim(frc::Transform3d robotToCamera, std::function<frc::Pose2d()> poseSupplier,
              double linearNoiseStdDev = 0.0, std::uint32_t noiseSeed = kDefaultNoiseSeed);
  void UpdateInputs(VisionInputs& inputs) override;

  /** Tags the camera would see from {@code robotPose} (for tests). */
  std::vector<int> VisibleTags(const frc::Pose2d& robotPose) const;

  static constexpr std::uint32_t kDefaultNoiseSeed = 3256;

  /**
   * Two independent standard normal values from {@code rng} (Marsaglia's polar method on the
   * engine's raw 32-bit outputs, which the standard fixes for mt19937), the same on every platform.
   */
  static std::pair<double, double> StandardNormalPair(std::mt19937& rng);

 private:
  struct Tag {
    int id;
    frc::Pose3d pose;
  };
  frc::Transform3d m_robotToCamera;
  std::function<frc::Pose2d()> m_poseSupplier;
  double m_noise;
  /** Per camera, so a test's noise does not depend on what ran before it. */
  std::mt19937 m_rng;
  std::vector<Tag> m_tags;
  mutable std::vector<int> m_visible;
};
