// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <source_location>
#include <string>
#include <thread>
#include <vector>

#include <frc/DataLogManager.h>
#include <frc/apriltag/AprilTagFieldLayout.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <gtest/gtest.h>
#include <wpi/DataLogReader.h>
#include <wpi/MemoryBuffer.h>
#include <wpi/json.h>
#include <ctre/phoenix6/TalonFX.hpp>

#include "TestUtil.h"
#include "logging/Logger.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"
#include "subsystems/endeffector/EndEffectorConstants.h"
#include "subsystems/vision/Vision.h"
#include "subsystems/vision/VisionConstants.h"
#include "subsystems/vision/VisionIOSim.h"
#include "utils/DisableSubsystem.h"
#include "utils/InterpolatingMap.h"
#include "utils/PhoenixUtil.h"
#include "utils/Util.h"
// ----------------------------------------------------------------------------------------- utils
TEST(InterpolatingMapTest, MatchesInterpolatingDoubleTreeMap) {
  constexpr util::InterpolatingMap<3> m{
      {{{2.0, 20.0}, {1.0, 10.0}, {4.0, 0.0}}}};  // unsorted input
  EXPECT_DOUBLE_EQ(m.Get(0.0), 10.0);             // below range: first value
  EXPECT_DOUBLE_EQ(m.Get(1.0), 10.0);             // exact keys
  EXPECT_DOUBLE_EQ(m.Get(2.0), 20.0);
  EXPECT_DOUBLE_EQ(m.Get(1.5), 15.0);  // linear
  EXPECT_DOUBLE_EQ(m.Get(3.0), 10.0);
  EXPECT_DOUBLE_EQ(m.Get(4.0), 0.0);
  EXPECT_DOUBLE_EQ(m.Get(100.0), 0.0);  // above range: last value
  // compile-time evaluation works too (no runtime cost for the tables)
  static_assert(util::InterpolatingMap<2>{{{{0.0, 0.0}, {1.0, 2.0}}}}.Get(0.25) == 0.5);
}

TEST(UtilTest, MatchesJavaUtil) {
  EXPECT_EQ(util::Gcd(12, 18), 6);
  EXPECT_EQ(util::Lcm(4, 6), 12);
  EXPECT_TRUE(util::EpsilonEquals(1.0, 1.04, 0.05));
  EXPECT_FALSE(util::EpsilonEquals(1.0, 1.06, 0.05));
  EXPECT_DOUBLE_EQ(util::Limit(5.0, 2.0), 2.0);
  EXPECT_DOUBLE_EQ(util::Interpolate(0, 10, 1.5), 10);
  EXPECT_DOUBLE_EQ(util::HandleDeadband(0.05, 0.1), 0.0);
  EXPECT_NEAR(util::HandleDeadband(0.55, 0.1), 0.5, 1e-12);
  EXPECT_NEAR(util::HandleDeadband(-0.55, 0.1), -0.5, 1e-12);
  EXPECT_DOUBLE_EQ(util::HandleDeadband(0.7, 1.0), 0.0);
  const std::vector<double> zones{0.0, 1.0, 2.0};
  EXPECT_DOUBLE_EQ(util::SnapToClosest(zones, 1.4), 1.0);
  EXPECT_DOUBLE_EQ(util::SnapToZone(zones, 1.4, 0.2), 1.4);
  EXPECT_DOUBLE_EQ(util::SnapToZone(zones, 1.1, 0.2), 1.0);
  EXPECT_DOUBLE_EQ(util::Signum(-3.0), -1.0);
  EXPECT_DOUBLE_EQ(util::Signum(0.0), 0.0);
}

namespace {
class TestSubsystem : public DisableSubsystem {
 public:
  explicit TestSubsystem(bool enabled) : DisableSubsystem(enabled, "TestSubsystem") {}
  void Periodic() override {}
  void SetVelocity(double v) {
    if (Request()) {
      last = v;
    }
  }
  void Off() {
    if (Request() && GoalChanged()) {
      last = 0;
      offs++;
    }
  }
  double last = -1;
  int offs = 0;
};
}  // namespace

TEST(DisableSubsystemTest, GoalsAreNamedAfterTheirRequestMethod) {
  TestSubsystem s{true};
  EXPECT_EQ(s.GoalName(), "none");
  s.SetVelocity(1);
  EXPECT_EQ(s.GoalName(), "setVelocity");
  EXPECT_DOUBLE_EQ(s.last, 1);
  s.Off();
  EXPECT_EQ(s.GoalName(), "off");
  EXPECT_DOUBLE_EQ(s.last, 0);
}

TEST(DisableSubsystemTest, OffOnlyReachesTheMotorsWhenTheGoalChanges) {
  TestSubsystem s{true};
  s.Off();
  s.Off();
  EXPECT_EQ(s.offs, 1);
  s.SetVelocity(2);
  s.Off();
  EXPECT_EQ(s.offs, 2);
}

TEST(DisableSubsystemTest, DisabledSubsystemsIgnoreRequests) {
  TestSubsystem s{false};
  EXPECT_TRUE(s.disabled);
  s.SetVelocity(3);
  EXPECT_DOUBLE_EQ(s.last, -1);
  EXPECT_EQ(s.GoalName(), "none");
}

namespace {
class FakeVisionIO : public VisionIO {
 public:
  void UpdateInputs(VisionIOInputs& in) override {
    in.connected = connected;
    in.poseObservations = observations;
    in.tagIds.clear();
  }
  bool connected = true;
  std::vector<PoseObservation> observations;
};

PoseObservation Obs(double x, double y, double z, double ambiguity, int tags, double dist,
                    std::vector<short> ids) {
  PoseObservation o;
  o.timestamp = 1.0;
  o.pose = frc::Pose3d{units::meter_t{x}, units::meter_t{y}, units::meter_t{z}, frc::Rotation3d{}};
  o.ambiguity = ambiguity;
  o.tagCount = tags;
  o.averageTagDistance = dist;
  o.tagIds = std::move(ids);
  return o;
}
}  // namespace

TEST(VisionTest, RejectsBadObservationsAndScalesStdDevs) {
  struct Got {
    frc::Pose2d pose;
    double t;
    std::array<double, 3> sd;
  };
  std::vector<Got> got;
  auto io = std::make_unique<FakeVisionIO>();
  auto* fake = io.get();
  std::vector<std::unique_ptr<VisionIO>> ios;
  ios.push_back(std::move(io));
  Vision v{[&](const frc::Pose2d& p, units::second_t t, const std::array<double, 3>& sd) {
             got.push_back({p, t.value(), sd});
           },
           std::move(ios)};
  fake->observations = {
      Obs(2, 3, 0, 0.1, 2, 2.0, {18, 21}),    // good, reef tags: factor 4/2 = 2
      Obs(2, 3, 0, 0.5, 1, 1.0, {18}),        // single tag, ambiguous -> rejected
      Obs(2, 3, 1.0, 0.0, 2, 1.0, {18, 21}),  // z error -> rejected
      Obs(-1, 3, 0, 0.0, 2, 1.0, {18, 21}),   // off the field -> rejected
      Obs(2, 30, 0, 0.0, 2, 1.0, {18, 21}),   // off the field -> rejected
      Obs(2, 3, 0, 0.0, 0, 1.0, {}),          // no tags -> rejected
      Obs(5, 4, 0, 0.2, 1, 3.0, {12}),        // station tag (not reef): x1.3
  };
  v.Periodic();
  ASSERT_EQ(got.size(), 2u);
  EXPECT_EQ(v.AcceptedCount(), 2);
  EXPECT_EQ(v.RejectedCount(), 5);
  EXPECT_NEAR(got[0].sd[0], vision::kLinearStdDevBaseline * 2.0, 1e-12);
  EXPECT_NEAR(got[0].sd[2], vision::kAngularStdDevBaseline * 2.0, 1e-12);
  EXPECT_NEAR(got[1].sd[0], vision::kLinearStdDevBaseline * 9.0 * 1.3, 1e-12);
  EXPECT_NEAR(got[1].pose.X().value(), 5.0, 1e-12);
}

TEST(VisionTest, SimulatedCameraSeesTagsInItsFieldOfView) {
  // Lined up on the blue reef's AB face (facing +x from x = 3.0 m): its reef tags are in view.
  frc::Pose2d pose{3.0_m, 4.03_m, frc::Rotation2d{}};
  VisionIOSim sim{vision::kRobotToFrontLeftCam, [&] { return pose; }};
  auto tags = sim.VisibleTags(pose);
  EXPECT_FALSE(tags.empty());
  // turned around, the front camera faces the blue wall: none of the reef tags
  auto facingAway = sim.VisibleTags(frc::Pose2d{3.0_m, 4.03_m, frc::Rotation2d{180_deg}});
  for (int id : facingAway) {
    EXPECT_FALSE(std::find(tags.begin(), tags.end(), id) != tags.end()) << id;
  }
  VisionIOInputs in;
  sim.UpdateInputs(in);
  ASSERT_EQ(in.poseObservations.size(), 1u);
  EXPECT_NEAR(in.poseObservations[0].pose.X().value(), 3.0, 1e-9);
  EXPECT_EQ(static_cast<size_t>(in.poseObservations[0].tagCount), tags.size());
}

// ------------------------------------------------------------------------------------- phoenix
TEST(PhoenixTest, AppliedConfigsReadBackEqual) {
  ctre::phoenix6::hardware::TalonFX motor{61};
  for (const auto& config :
       {pivot::MotorConfigs(), elevator::MotorConfigs(), wrist::MotorConfigs(),
        end_effector::CoralMotorConfigs(), end_effector::AlgaeMotorConfigs()}) {
    ASSERT_TRUE(phoenix_util::ApplyMotorConfigs(motor, config, 5));
    EXPECT_TRUE(phoenix_util::ReadAndVerifyConfiguration(motor, config));
  }
  // a different config does not verify
  auto other = pivot::MotorConfigs();
  other.Slot0.kP = 5.0;
  EXPECT_FALSE(phoenix_util::ReadAndVerifyConfiguration(motor, other));
}

TEST(PhoenixTest, SignalsAreRefreshedTogether) {
  phoenix_util::ClearRegisteredSignals();
  ctre::phoenix6::hardware::TalonFX motor{62};
  phoenix_util::RegisterSignals(false, {&motor.GetVelocity(false), &motor.GetPosition(false)});
  EXPECT_EQ(phoenix_util::RegisteredSignalCount(), 2u);
  phoenix_util::RefreshAll();  // must not throw or block
  phoenix_util::ClearRegisteredSignals();
}

// ------------------------------------------------------------------------------------- logging
TEST(LoggingTest, ValuesReachTheLogFileWithAdvantageKitKeys) {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / ("robot-log-test-" + std::to_string(::getpid()));
  fs::remove_all(dir);
  logging::Logger::Start(dir.string());
  ASSERT_NE(logging::Logger::GetLog(), nullptr);
  {
    logging::Output<double> out{"Test/Value"};
    logging::Output<frc::Pose2d> pose{"Test/Pose"};
    double input = 0;
    logging::InputsLogger inputs{"TestInputs"};
    inputs.Add("field", &input);
    for (int i = 0; i < 5; i++) {
      out.Set(i * 1.5);
      pose.Set(frc::Pose2d{units::meter_t{1.0 * i}, 2_m, frc::Rotation2d{}});
      input = i;
      inputs.Publish();
    }
    out.Set(6.0);
    out.Set(6.0);  // unchanged values are not written again
  }
  logging::Logger::GetLog()->Flush();
  std::this_thread::sleep_for(std::chrono::milliseconds(600));

  std::set<std::string> names;
  std::map<int, std::string> ids;
  int valueRecords = 0;
  for (const auto& f : fs::directory_iterator{dir}) {
    auto buf = wpi::MemoryBuffer::GetFile(f.path().string());
    ASSERT_TRUE(buf) << f.path();
    wpi::log::DataLogReader reader{std::move(*buf)};
    ASSERT_TRUE(reader.IsValid());
    for (const auto& rec : reader) {
      wpi::log::StartRecordData start;
      if (rec.GetStartData(&start)) {
        names.insert(std::string{start.name});
        ids[start.entry] = std::string{start.name};
      } else if (!rec.IsControl() && ids[rec.GetEntry()] == "/RealOutputs/Test/Value") {
        valueRecords++;
      }
    }
  }
  EXPECT_TRUE(names.contains("/RealOutputs/Test/Value"));
  EXPECT_TRUE(names.contains("/RealOutputs/Test/Pose"));
  EXPECT_TRUE(names.contains("/TestInputs/field"));
  EXPECT_EQ(valueRecords, 5);  // 0, 1.5, 3, 4.5, 6.0; the two repeated 6.0s are not written
}
