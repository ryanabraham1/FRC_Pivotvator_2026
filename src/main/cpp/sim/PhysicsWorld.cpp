// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "sim/PhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <stdexcept>

#include <frc/DriverStation.h>
#include <frc/Timer.h>
#include <frc/simulation/RoboRioSim.h>

#include "FieldConstants.h"
#include "mayhem/sim/phoenix6.hpp"
#include "mayhem/sim/swerve_requests.hpp"
#include "mayhem/sim/wpilib_sim.hpp"
#include "sim/Reefscape2025.h"
#include "sim/SimConstants.h"
#include "subsystems/arm/ArmComponents.h"
#include "subsystems/arm/ArmSetpoints.h"
#include "subsystems/arm/ElevatorConstants.h"
#include "subsystems/arm/PivotConstants.h"
#include "subsystems/arm/WristConstants.h"
#include "subsystems/endeffector/EndEffectorConstants.h"
#include "subsystems/swerve/generated/TunerConstants.h"

namespace sim {
namespace {
namespace sc = sim_constants;
namespace fc = field_constants;
using mayhem::sim::DcMotor;
using mayhem::sim::TalonFx;
using mayhem::sim::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kDt = sc::kPhysicsDt;
constexpr int kTicksPerControl = 4;  // Phoenix's odometry/control thread: 250 Hz
constexpr double kBrownoutVolts = 4.75;
/** A contact step with more impulse than this (N s per 1 ms, i.e. 300 N) counts as a hit. */
constexpr double kHitImpulse = 0.3;
constexpr double kGravity = 9.80665;

std::unique_ptr<PhysicsWorld> g_world;
Perturbation g_nextPerturbation;
bool g_nextField = true;

arm::Point StowedArmCom() { return arm::PivotLoad(arm_setpoints::kStow.State()).com; }

mayhem::sim::SwerveParams MakeSwerveParams(const Perturbation& p) {
  mayhem::sim::SwerveParams s;
  const auto& m = TunerConstants::FrontLeft;
  // The chassis carries the arm at its stowed centre of mass (ArmKinematics, the CAD mass model);
  // ApplyArmLoadToChassis adds the shift as the arm moves.
  const arm::Point arm = StowedArmCom();
  const double total = sc::robot::kMassKg;
  const double cg =
      (sc::robot::kCgHeightM * total - sc::robot::kArmMassKg * sc::robot::kStowedArmCgHeightM +
       sc::robot::kArmMassKg * arm.z) /
      total;
  s.massKg = total * p.massScale;
  s.moiKgM2 = sc::robot::kMoiKgM2 * p.massScale;
  s.rollMoiKgM2 = sc::robot::kRollMoiKgM2 * p.massScale;
  s.pitchMoiKgM2 = sc::robot::kPitchMoiKgM2 * p.massScale;
  s.cgHeightM = cg;
  s.comX = sc::robot::kArmMassKg * arm.x / total;
  for (const auto* module : {&TunerConstants::FrontLeft, &TunerConstants::FrontRight,
                             &TunerConstants::BackLeft, &TunerConstants::BackRight}) {
    s.modulePositions.push_back({module->LocationX.value(), module->LocationY.value()});
  }
  s.wheelRadius = m.WheelRadius.value();
  s.driveGearing = m.DriveMotorGearRatio;
  s.steerGearing = m.SteerMotorGearRatio;
  s.couplingRatio = m.CouplingGearRatio;
  s.driveMotor = DcMotor::KrakenX60();
  s.driveMotorFoc = DcMotor::KrakenX60Foc();
  s.steerMotor = DcMotor::KrakenX60();
  s.steerMotorFoc = DcMotor::KrakenX60Foc();
  s.wheelInertia = sc::swerve::kWheelInertia;
  s.steerInertia = sc::swerve::kSteerInertia;
  s.muStatic = sc::swerve::kMuStatic * p.muScale;
  s.muKinetic = sc::swerve::kMuKinetic * p.muScale;
  s.slipVelocity = sc::swerve::kSlipVelocity;
  s.rollingResistance = sc::swerve::kRollingResistance;
  s.driveEfficiency = sc::swerve::kDriveEfficiency;
  s.bumperLengthX = sc::robot::kBumperLengthM;
  s.bumperLengthY = sc::robot::kBumperWidthM;
  s.frameLengthX = sc::robot::kFrameLengthM;
  s.frameLengthY = sc::robot::kFrameLengthM;
  s.frameClearanceM = sc::robot::kFrameClearanceM;
  s.robotHeightM =
      std::min(arm::ArmTopHeight(arm_setpoints::kStow.State()), sc::robot::kCollisionHeightM);
  return s;
}

mayhem::sim::BallParams MakeAlgaeParams() {
  mayhem::sim::BallParams b;
  b.radius = sc::algae::kRadiusM;
  b.mass = sc::algae::kMassKg;
  b.restitution = sc::algae::kRestitution;
  b.rollingFriction = sc::algae::kRollingFriction;
  b.dragCd = sc::algae::kDragCoefficient;
  b.magnus = sc::algae::kMagnusCoefficient;
  return b;
}

double Dist(const Vec3& a, double x, double y, double z) {
  return std::sqrt((a[0] - x) * (a[0] - x) + (a[1] - y) * (a[1] - y) + (a[2] - z) * (a[2] - z));
}
}  // namespace

// ------------------------------------------------------------------------------------------------

struct PhysicsWorld::MotorEntry {
  ctre::phoenix6::hardware::TalonFX* device;
  int id;
  Mechanism mechanism;
  TalonFx emulator;
  bool follower = false;
};

PhysicsWorld& PhysicsWorld::Get() {
  if (!g_world) {
    g_world.reset(new PhysicsWorld());
  }
  return *g_world;
}

bool PhysicsWorld::Exists() { return g_world != nullptr; }
void PhysicsWorld::Destroy() { g_world.reset(); }
void PhysicsWorld::SetNextPerturbation(const Perturbation& p) { g_nextPerturbation = p; }
void PhysicsWorld::SetNextFieldEnabled(bool enabled) { g_nextField = enabled; }

PhysicsWorld::PhysicsWorld()
    : m_perturbation{g_nextPerturbation},
      m_battery{sc::battery::kOpenCircuitVolts + g_nextPerturbation.batteryVoltageOffset,
                sc::battery::kInternalResistanceOhms * g_nextPerturbation.batteryResistanceScale,
                sc::battery::kWiringResistanceOhms} {
  namespace mech = sc::mechanisms;
  const arm::ArmState stow = arm_setpoints::kStow.State();
  // Pivot: gearing is rotor rotations per elevator rotation; mass, CoM and inertia are set from
  // the arm's pose every step (StepMechanisms). Hard stops: the 3D-printed stow stops, and the
  // pivot's chain sprocket at 105 deg.
  m_pivotPlant = {arm::PivotLoad(stow).pivotInertia,
                  pivot::kGearRatio,
                  arm::PivotLoad(stow).mass,
                  0.5,
                  -0.005,
                  105.0 * arm::kDeg,
                  0,
                  stow.pivot,
                  mech::kPivotViscous,
                  0.5};
  m_elevatorPlant = {arm::ElevatorMovingMass(0),
                     elevator::kPulleyRadiusM,
                     elevator::kGearRatio,
                     0.0,
                     arm::kMaxExtensionM,
                     0.0,
                     0,
                     stow.extension,
                     mech::kElevatorViscous,
                     mech::kElevatorCoulombN};
  m_wristPlant = {arm::WristInertia(),
                  wrist::kGearRatio,
                  arm::kEndEffectorMassKg,
                  arm::EndEffectorComRadius(),
                  -140.0 * arm::kDeg,
                  110.0 * arm::kDeg,
                  0,
                  stow.wrist,
                  mech::kWristViscous,
                  0.05};
  m_coralRoller = {mech::kCoralRollerInertia, end_effector::kCoralGearRatio, 0.01};
  m_algaeRoller = {mech::kAlgaeRollerInertia, end_effector::kAlgaeGearRatio, 0.01};
  m_stowedArmCom = StowedArmCom();

  m_swerve = std::make_unique<mayhem::sim::SwerveSim>(MakeSwerveParams(m_perturbation));
  const auto& m = TunerConstants::FrontLeft;
  auto constants = mayhem::sim::swerve::DrivetrainConstants::From(
      MakeSwerveParams(m_perturbation), TunerConstants::kSpeedAt12Volts.value());
  mayhem::sim::swerve::ConfigureLikePhoenix(
      *m_swerve, constants, mayhem::sim::FromPhoenix(m.SteerMotorGains),
      mayhem::sim::FromPhoenix(m.DriveMotorGains), m.SlipCurrent.value(),
      mayhem::sim::FromPhoenix(m.DriveMotorInitialConfigs),
      mayhem::sim::FromPhoenix(m.SteerMotorInitialConfigs));

  m_fieldEnabled = g_nextField;
  m_algaeBalls = std::make_unique<mayhem::sim::GamePieces>(MakeAlgaeParams());
  m_robotIndex = m_algaeBalls->AddRobot(m_swerve.get());
  if (m_fieldEnabled) {
    reefscape::BuildField(m_terrain, m_obstacles);
    for (const auto& a : reefscape::StartingAlgae()) {
      m_fixedAlgae.push_back({a.x, a.y, a.z, true});
    }
    for (const auto& c : reefscape::StagedCoral()) {
      m_groundCoral.push_back({c.x, c.y, 0.0});
    }
    // The match preload.
    PreloadCoral();
  }
  // Goals: each alliance's barge net (algae falling in from above, behind the rim) and processor.
  for (bool red : {false, true}) {
    mayhem::sim::GoalVolume net;
    net.name = red ? "net_red" : "net_blue";
    net.shape = mayhem::sim::GoalVolume::Shape::Box;
    const double y = (fc::barge::kBlueNetMinY + fc::barge::kBlueNetMaxY) / 2;
    net.cx = red ? fc::kFieldLength - (fc::barge::kNetX + 0.18) : fc::barge::kNetX + 0.18;
    net.cy = red ? fc::kFieldWidth - y : y;
    net.halfX = 0.24;
    net.halfY = (fc::barge::kBlueNetMaxY - fc::barge::kBlueNetMinY) / 2;
    net.zMin = fc::barge::kNetTopHeight - 0.25;
    net.zMax = fc::barge::kNetTopHeight + 0.35;
    net.entryDirection = {0, 0, -1};
    net.removeOnScore = true;
    net.onScore = [this, red](int, int) {
      if (red == WeAreRed()) {
        m_metrics.algaeNet++;
        m_metrics.scoredOwnHub++;
        AddPoints(4, "algae in the net");
      }
    };
    m_algaeBalls->AddGoal(net);
    mayhem::sim::GoalVolume proc;
    proc.name = red ? "processor_red" : "processor_blue";
    proc.shape = mayhem::sim::GoalVolume::Shape::Box;
    proc.cx = red ? fc::kFieldLength - fc::processor::kBlueX : fc::processor::kBlueX;
    proc.cy = red ? fc::kFieldWidth - 0.16 : 0.16;
    proc.halfX = fc::processor::kOpeningHalfWidth + 0.1;
    proc.halfY = 0.18;
    proc.zMin = 0.0;
    proc.zMax = fc::processor::kOpeningTop + 0.25;
    proc.entryDirection = {0, 0, 0};
    proc.removeOnScore = true;
    proc.onScore = [this, red](int, int) {
      if (red == WeAreRed()) {
        m_metrics.algaeProcessor++;
        m_metrics.scoredOwnHub++;
        AddPoints(6, "algae in the processor");
      }
    };
    m_algaeBalls->AddGoal(proc);
  }

  // Starting pose: open carpet in the blue alliance zone, facing the reef.
  SetTruePose(frc::Pose2d{3_m, 2_m, frc::Rotation2d{}});
  m_wasAuto = false;
}

void PhysicsWorld::AttachMotor(Mechanism mechanism, ctre::phoenix6::hardware::TalonFX& device,
                               const ctre::phoenix6::configs::TalonFXConfiguration& config,
                               const DcMotor& trapezoidal, const DcMotor& foc) {
  auto motor = std::make_unique<MotorEntry>(
      MotorEntry{&device, device.GetDeviceID(), mechanism,
                 TalonFx{trapezoidal, foc, mayhem::sim::FromPhoenix(config)}});
  m_motors.push_back(std::move(motor));
}

PhysicsWorld::MotorEntry* PhysicsWorld::Find(
    const ctre::phoenix6::hardware::TalonFX& device) const {
  for (const auto& m : m_motors) {
    if (m->device == &device) {
      return m.get();
    }
  }
  return nullptr;
}

const TalonFx& PhysicsWorld::Motor(const ctre::phoenix6::hardware::TalonFX& device) const {
  const auto* m = Find(device);
  if (!m) {
    throw std::logic_error("PhysicsWorld: motor was never attached");
  }
  return m->emulator;
}

void PhysicsWorld::SetMechanismPosition(const ctre::phoenix6::hardware::TalonFX& device,
                                        double rotations) {
  if (auto* m = Find(device)) {
    m->emulator.SetMechanismPosition(rotations);
  }
}

frc::Pose2d PhysicsWorld::TruePose() const { return mayhem::sim::ToPose2d(m_swerve->Pose()); }
frc::Pose3d PhysicsWorld::TruePose3d() const { return mayhem::sim::ToPose3d(m_swerve->Pose3()); }

void PhysicsWorld::SetTruePose(const frc::Pose2d& pose) {
  m_swerve->SetPose(pose.X().value(), pose.Y().value(), pose.Rotation().Radians().value(),
                    &m_terrain);
}

void PhysicsWorld::OnOdometryReset(const frc::Pose2d& pose) {
  if (m_keepPoseOnReset) {
    return;
  }
  SetTruePose(
      frc::Pose2d{pose.X() + units::meter_t{m_perturbation.startX},
                  pose.Y() + units::meter_t{m_perturbation.startY},
                  pose.Rotation() + frc::Rotation2d{units::radian_t{m_perturbation.startYaw}}});
}

arm::ArmState PhysicsWorld::ArmTrue() const {
  auto& self = const_cast<PhysicsWorld&>(*this);
  return {self.m_pivotPlant.Angle(), self.m_elevatorPlant.Position(), self.m_wristPlant.Angle()};
}

void PhysicsWorld::PreloadCoral() { m_coral = {Held::kSeated, 0.0}; }
void PhysicsWorld::PreloadAlgae() { m_algae = {Held::kSeated, 0.0}; }
void PhysicsWorld::PlaceCoral(double x, double y) { m_groundCoral.push_back({x, y, 0.0}); }
void PhysicsWorld::PlaceAlgae(double x, double y) { m_algaeBalls->Spawn(x, y); }

bool PhysicsWorld::BranchScored(bool red, int face, bool left, int level) const {
  return m_branches[red ? 1 : 0][face][left ? 0 : 1][level - 2];
}

bool PhysicsWorld::WeAreRed() const {
  return frc::DriverStation::GetAlliance().value_or(frc::DriverStation::Alliance::kBlue) ==
         frc::DriverStation::Alliance::kRed;
}

double PhysicsWorld::RollerVolts(Mechanism mechanism) const {
  for (const auto& m : m_motors) {
    if (m->mechanism == mechanism && !m->follower) {
      return m->emulator.MotorVoltage();
    }
  }
  return 0;
}

Vec3 PhysicsWorld::ArmPointWorld(arm::Point p) const {
  const auto pose = m_swerve->Pose3();
  // Robot frame (x forward, y 0, z up) to world, with the chassis' pitch and roll.
  const frc::Pose3d robot = mayhem::sim::ToPose3d(pose);
  const frc::Translation3d world =
      robot
          .TransformBy(frc::Transform3d{
              frc::Translation3d{units::meter_t{p.x}, 0_m, units::meter_t{p.z}}, frc::Rotation3d{}})
          .Translation();
  return {world.X().value(), world.Y().value(), world.Z().value()};
}

Vec3 PhysicsWorld::EndEffectorDirectionWorld() const {
  const double b = arm::EndEffectorAngle(ArmTrue());
  const double yaw = m_swerve->Pose3().yaw;
  return {std::cos(b) * std::cos(yaw), std::cos(b) * std::sin(yaw), std::sin(b)};
}

// ------------------------------------------------------------------------------------------------

void PhysicsWorld::Step(double loopSeconds) {
  const int steps = std::max(1, static_cast<int>(std::lround(loopSeconds / kDt)));
  const double start = frc::Timer::GetFPGATimestamp().value();
  ReadControls();
  const bool enabled = frc::DriverStation::IsEnabled();
  const bool autonomous = frc::DriverStation::IsAutonomousEnabled();
  if (m_wasAuto && !autonomous) {
    // Leave: the robot's bumpers fully off the starting line at the end of auto.
    const frc::Pose2d p = TruePose();
    const double x = WeAreRed() ? fc::kFieldLength - p.X().value() : p.X().value();
    if (m_fieldEnabled && x < fc::kStartingLineX - sc::robot::kBumperLengthM / 2 &&
        !m_metrics.left) {
      m_metrics.left = true;
      m_metrics.points += 3;
      m_metrics.autoPoints += 3;
      m_metrics.scores.push_back("leave (3)");
    }
  }
  m_wasAuto = autonomous;
  for (int k = 0; k < steps; k++) {
    const double bus = m_battery.BusVoltage();
    if (bus < kBrownoutVolts) {
      m_brownedOut = true;
      m_metrics.brownedOut = true;
    } else if (bus > kBrownoutVolts + 0.5) {
      m_brownedOut = false;
    }
    if (k % kTicksPerControl == 0 && m_driveHooks) {
      m_driveHooks->ControlTick(start + k * kDt);
    }
    if (m_brownedOut || !enabled) {
      for (std::size_t i = 0; i < m_swerve->ModuleCount(); i++) {
        m_swerve->DriveMotor(i).SetControl(mayhem::sim::NeutralOut{});
        m_swerve->SteerMotor(i).SetControl(mayhem::sim::NeutralOut{});
      }
      for (auto& m : m_motors) {
        m->emulator.SetControl(mayhem::sim::NeutralOut{});
      }
    }
    StepMechanisms(kDt, bus);
    ApplyArmLoadToChassis();
    // The robot's collision box (pieces, other robots, overhead structures) is the chassis and the
    // folded arm; a raised arm is a thin frame, not a solid block, so it does not push pieces.
    m_swerve->SetRobotHeight(std::min(arm::ArmTopHeight(ArmTrue()), sc::robot::kCollisionHeightM));
    m_swerve->Step(kDt, bus, &m_terrain, &m_obstacles);
    StepGame(kDt);
    double current = m_swerve->TotalSupplyCurrent();
    for (const auto& m : m_motors) {
      current += m->emulator.SupplyCurrent();
    }
    m_battery.Step(current, kDt);
    m_metrics.maxTotalCurrent = std::max(m_metrics.maxTotalCurrent, current);
    UpdateMetrics(kDt);
    m_time += kDt;
  }
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{m_battery.BusVoltage()});
  Publish();
}

void PhysicsWorld::ReadControls() {
  for (auto& m : m_motors) {
    const auto applied = m->device->GetAppliedControl();
    if (!applied) {
      continue;
    }
    const auto request = mayhem::sim::FromApplied(*applied);
    if (!request) {
      continue;
    }
    int leaderId = -1;
    if (const auto* f = std::get_if<mayhem::sim::Follower>(&*request)) {
      leaderId = f->leaderId;
    } else if (const auto* s = std::get_if<mayhem::sim::StrictFollower>(&*request)) {
      leaderId = s->leaderId;
    }
    m->follower = leaderId >= 0;
    if (m->follower) {
      for (auto& other : m_motors) {
        if (other->id == leaderId && other.get() != m.get()) {
          m->emulator.SetLeader(&other->emulator);
        }
      }
    }
    m->emulator.SetControl(*request);
  }
}

void PhysicsWorld::StepMechanisms(double dt, double bus) {
  auto step = [&](Mechanism which, auto& plant) {
    double torque = 0, damping = 0;
    const double position = plant.RotorPosition(), velocity = plant.RotorVelocity();
    for (bool followers : {false, true}) {
      for (auto& m : m_motors) {
        if (m->mechanism == which && m->follower == followers) {
          torque += m->emulator.Step(dt, bus, position, velocity);
          damping += m->emulator.RotorDamping();
        }
      }
    }
    plant.Step(dt, torque, damping);
  };
  // The arm's plants are coupled through its pose: the pivot carries the elevator and the end
  // effector (inertia and CoM from the CAD mass model), the elevator lifts against gravity along
  // the pivot's angle, and the wrist's gravity depends on the end effector's angle in the world.
  const arm::ArmState a = ArmTrue();
  const double pitch = m_swerve->Pose3().pitch;  // WPILib: positive is nose down
  const arm::MassPoint load = arm::PivotLoad(a);
  const double dx = load.com.x - arm::kPivotX, dz = load.com.z - arm::kPivotZ;
  m_pivotPlant.inertia = load.pivotInertia;
  m_pivotPlant.massKg = load.mass;
  m_pivotPlant.comLengthM = std::hypot(dx, dz);
  m_pivotPlant.SetPitchOffset(std::atan2(dz, dx) - a.pivot - pitch);
  m_elevatorPlant.massKg = arm::ElevatorMovingMass(a.extension);
  m_elevatorPlant.angleFromHorizontal = a.pivot;
  m_elevatorPlant.SetPitchOffset(-pitch);
  m_wristPlant.SetPitchOffset(a.pivot + arm::EndEffectorComAngle() - pitch);

  // Rollers: a seated piece squeezed by rollers pulling in stalls them; a sliding piece barely
  // loads them.
  namespace mech = sc::mechanisms;
  const auto load_for = [&](const HeldPiece& piece, double volts) {
    if (piece.state == Held::kSeated && volts >= 0) {
      return mech::kSeatedLoadTorque;
    }
    return piece.state == Held::kNone ? 0.01 : mech::kSlidingLoadTorque;
  };
  m_coralRoller.SetLoadTorque(load_for(m_coral, RollerVolts(Mechanism::kCoralRollers)));
  m_algaeRoller.SetLoadTorque(load_for(m_algae, RollerVolts(Mechanism::kAlgaeRoller)));

  step(Mechanism::kPivot, m_pivotPlant);
  step(Mechanism::kElevator, m_elevatorPlant);
  step(Mechanism::kWrist, m_wristPlant);
  step(Mechanism::kCoralRollers, m_coralRoller);
  step(Mechanism::kAlgaeRoller, m_algaeRoller);
}

void PhysicsWorld::ApplyArmLoadToChassis() {
  // The chassis model has the arm's mass at its stowed CoM. Moving it is a couple: its weight now
  // acts at the arm's CoM instead of the stowed one, and the chassis must also accelerate it there.
  const arm::Point now = arm::PivotLoad(ArmTrue()).com;
  const Vec3 at = ArmPointWorld(now);
  const Vec3 stowed = ArmPointWorld(m_stowedArmCom);
  const double m = sc::robot::kArmMassKg * m_perturbation.massScale;
  const Vec3 accel = m_swerve->Acceleration();
  const Vec3 f{-m * accel[0], -m * accel[1], -m * kGravity};
  m_swerve->ApplyExternalForce3(f[0], f[1], f[2], at[0], at[1], at[2]);
  m_swerve->ApplyExternalForce3(-f[0], -f[1], -f[2], stowed[0], stowed[1], stowed[2]);
}

// ------------------------------------------------------------------------------------- the game
void PhysicsWorld::AddPoints(int points, const std::string& what) {
  const bool autonomous = frc::DriverStation::IsAutonomous();
  m_metrics.points += points;
  if (autonomous) {
    m_metrics.autoPoints += points;
  }
  char text[160];
  std::snprintf(text, sizeof(text), "%s (%d) at t=%.2f s%s", what.c_str(), points, m_time,
                autonomous ? " (auto)" : "");
  m_metrics.scores.emplace_back(text);
  m_lastScoreLog.Set(text);
}

void PhysicsWorld::StepGame(double dt) {
  StepCoral(dt);
  StepAlgae(dt);
  m_algaeBalls->Step(dt, &m_terrain, &m_obstacles);
}

void PhysicsWorld::StepCoral(double dt) {
  const arm::ArmState a = ArmTrue();
  const double volts = RollerVolts(Mechanism::kCoralRollers);
  // Positive roller speed pulls the coral in (toward seated).
  const double surface = m_coralRoller.Velocity() * end_effector::kCoralWheelRadiusM;
  switch (m_coral.state) {
    case Held::kNone: {
      if (volts < 2.0) {
        m_stationTimer = 0;
        break;
      }
      const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
      // Coral station: the human player drops a coral down the chute once the rollers are there.
      bool atChute = false;
      if (m_fieldEnabled) {
        for (bool red : {false, true}) {
          for (const auto& c : reefscape::ChuteExits(red)) {
            atChute |= Dist(tip, c.x, c.y, c.z) <= sc::coral::kStationCaptureM;
          }
        }
      }
      if (atChute) {
        m_stationTimer += dt;
        if (m_stationTimer >= sc::coral::kStationLoadSeconds * m_perturbation.stationDelayScale) {
          m_coral = {Held::kEntering, sc::coral::kTravelM};
          m_metrics.intaked++;
          m_stationTimer = 0;
        }
        break;
      }
      m_stationTimer = 0;
      // Coral on the carpet in front of the rollers' tip.
      if (tip[2] <= sc::coral::kGroundCaptureHeightM) {
        for (auto it = m_groundCoral.begin(); it != m_groundCoral.end(); ++it) {
          if (std::hypot(tip[0] - it->x, tip[1] - it->y) <= sc::coral::kGroundCaptureM) {
            m_groundCoral.erase(it);
            m_coral = {Held::kEntering, sc::coral::kTravelM};
            m_metrics.intaked++;
            break;
          }
        }
      }
      break;
    }
    case Held::kEntering:
    case Held::kLeaving:
    case Held::kSeated: {
      m_coral.s -= surface * dt;
      if (m_coral.s <= 0) {
        m_coral = {Held::kSeated, 0.0};
      } else if (m_coral.s >= sc::coral::kTravelM) {
        ReleaseCoral();
      } else {
        m_coral.state = surface >= 0 ? Held::kEntering : Held::kLeaving;
      }
      break;
    }
  }
}

void PhysicsWorld::ReleaseCoral() {
  const arm::ArmState a = ArmTrue();
  // Where the coral's leading end is with it seated (the arm poses aim that end at the branch).
  const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
  const Vec3 dir = EndEffectorDirectionWorld();
  m_coral = {};
  m_metrics.shotsFired++;
  const bool red = WeAreRed();
  const int alliance = red ? 1 : 0;
  if (m_fieldEnabled) {
    // A branch: the coral's end over the tip, pointing down (not up and away).
    double best = sc::coral::kBranchCaptureM;
    int bestFace = -1, bestLevel = 0;
    bool bestLeft = false;
    for (int face = 0; face < 6; face++) {
      for (bool left : {true, false}) {
        for (int level = 2; level <= 4; level++) {
          if (m_branches[alliance][face][left ? 0 : 1][level - 2]) {
            continue;
          }
          const auto b = reefscape::BranchTip(red, face, left, level);
          const double d = Dist(tip, b.x, b.y, b.z);
          if (d < best && dir[2] < 0.2) {
            best = d;
            bestFace = face;
            bestLeft = left;
            bestLevel = level;
          }
        }
      }
    }
    if (bestFace >= 0) {
      m_branches[alliance][bestFace][bestLeft ? 0 : 1][bestLevel - 2] = true;
      m_metrics.coralScored[bestLevel - 1]++;
      m_metrics.scoredOwnHub++;
      const bool autonomous = frc::DriverStation::IsAutonomous();
      const int points = bestLevel == 2   ? (autonomous ? 4 : 3)
                         : bestLevel == 3 ? (autonomous ? 6 : 4)
                                          : (autonomous ? 7 : 5);
      AddPoints(points, std::string{"coral "} + fc::reef::kFaceNames[bestFace] +
                            (bestLeft ? " left" : " right") + " L" + std::to_string(bestLevel));
      const auto b = reefscape::BranchTip(red, bestFace, bestLeft, bestLevel);
      const auto n = reefscape::FaceNormal(red, bestFace);
      const double pitch = bestLevel == 4 ? 90.0 * arm::kDeg : 35.0 * arm::kDeg;
      m_scoredCoral.push_back(frc::Pose3d{
          units::meter_t{b.x + n.x * 0.06}, units::meter_t{b.y + n.y * 0.06},
          units::meter_t{b.z - (bestLevel == 4 ? 0.10 : 0.04)},
          frc::Rotation3d{0_rad, units::radian_t{pitch}, units::radian_t{std::atan2(-n.y, -n.x)}}});
      return;
    }
    // The trough (L1): over the lip, in front of a face.
    for (int face = 0; face < 6; face++) {
      const auto c = reefscape::FaceCenter(red, face);
      const auto n = reefscape::FaceNormal(red, face);
      const double out = (tip[0] - c.x) * n.x + (tip[1] - c.y) * n.y;
      const double along = -(tip[0] - c.x) * n.y + (tip[1] - c.y) * n.x;
      if (out > -0.05 && out < fc::reef::kTroughDepth + 0.25 && std::abs(along) < 0.42 &&
          tip[2] > fc::reef::kTroughHeight - 0.10 && tip[2] < fc::reef::kTroughTopHeight + 0.25) {
        m_trough[alliance]++;
        m_metrics.coralScored[0]++;
        m_metrics.scoredOwnHub++;
        AddPoints(frc::DriverStation::IsAutonomous() ? 3 : 2,
                  std::string{"coral L1 trough "} + fc::reef::kFaceNames[face]);
        m_scoredCoral.push_back(frc::Pose3d{
            units::meter_t{c.x + n.x * 0.09}, units::meter_t{c.y + n.y * 0.09},
            units::meter_t{fc::reef::kTroughTopHeight - 0.03},
            frc::Rotation3d{0_rad, 0_rad, units::radian_t{std::atan2(n.y, n.x) + kPi / 2}}});
        return;
      }
    }
  }
  // Missed: the coral falls to the carpet under its end.
  m_metrics.coralMissed++;
  const double x = std::clamp(tip[0] + dir[0] * 0.1, 0.2, fc::kFieldLength - 0.2);
  const double y = std::clamp(tip[1] + dir[1] * 0.1, 0.2, fc::kFieldWidth - 0.2);
  m_groundCoral.push_back({x, y, std::atan2(dir[1], dir[0])});
  char text[160];
  std::snprintf(text, sizeof(text), "coral missed at t=%.2f s, end at (%.2f, %.2f, %.2f)", m_time,
                tip[0], tip[1], tip[2]);
  m_metrics.scores.emplace_back(text);
}

void PhysicsWorld::StepAlgae(double dt) {
  const arm::ArmState a = ArmTrue();
  const double volts = RollerVolts(Mechanism::kAlgaeRoller);
  const double surface = m_algaeRoller.Velocity() * end_effector::kAlgaeWheelRadiusM;
  switch (m_algae.state) {
    case Held::kNone: {
      if (volts < 2.0) {
        break;
      }
      const Vec3 seat = ArmPointWorld(arm::AlgaeCenter(a));
      for (auto& f : m_fixedAlgae) {
        if (f.present && Dist(seat, f.x, f.y, f.z) <= sc::algae::kCaptureM) {
          f.present = false;
          m_algae = {Held::kEntering, sc::algae::kTravelM};
          m_metrics.intaked++;
          return;
        }
      }
      const auto& balls = m_algaeBalls->Balls();
      for (std::size_t i = 0; i < balls.size(); i++) {
        const auto& b = balls[i];
        if ((b.state == mayhem::sim::PieceState::OnGround ||
             b.state == mayhem::sim::PieceState::Flying) &&
            Dist(seat, b.position[0], b.position[1], b.position[2]) <= sc::algae::kCaptureM) {
          m_algaeBalls->Remove(static_cast<int>(i));
          m_algae = {Held::kEntering, sc::algae::kTravelM};
          m_metrics.intaked++;
          return;
        }
      }
      break;
    }
    case Held::kEntering:
    case Held::kLeaving:
    case Held::kSeated: {
      m_algae.s -= surface * dt;
      if (m_algae.s <= 0) {
        m_algae = {Held::kSeated, 0.0};
      } else if (m_algae.s >= sc::algae::kTravelM) {
        ReleaseAlgae();
      } else {
        m_algae.state = surface >= 0 ? Held::kEntering : Held::kLeaving;
      }
      break;
    }
  }
}

void PhysicsWorld::ReleaseAlgae() {
  const arm::ArmState a = ArmTrue();
  const Vec3 seat = ArmPointWorld(arm::AlgaeCenter(a));
  const Vec3 dir = EndEffectorDirectionWorld();
  // Flung out along the rollers' direction at the flex wheels' surface speed, plus the robot's
  // own velocity.
  const double speed = std::abs(m_algaeRoller.Velocity()) * end_effector::kAlgaeWheelRadiusM *
                       sc::algae::kLaunchSpeedRatio;
  const auto v = m_swerve->FieldVelocity();
  const Vec3 velocity{dir[0] * speed + v.vx, dir[1] * speed + v.vy, dir[2] * speed};
  const Vec3 start{seat[0] + dir[0] * sc::algae::kTravelM, seat[1] + dir[1] * sc::algae::kTravelM,
                   seat[2] + dir[2] * sc::algae::kTravelM};
  m_algaeBalls->Spawn(start[0], start[1], std::max(start[2], sc::algae::kRadiusM), velocity);
  m_algae = {};
  m_metrics.shotsFired++;
}

void PhysicsWorld::UpdateMetrics(double dt) {
  std::set<std::string> now;
  for (const auto& e : m_swerve->Contacts()) {
    const std::string name{e.name};
    m_metrics.maxImpulse = std::max(m_metrics.maxImpulse, e.impulse);
    if (e.impulse < kHitImpulse) {
      continue;
    }
    now.insert(name);
    if (m_touching.count(name)) {
      continue;
    }
    m_metrics.contacts[name]++;
    {
      const auto p = m_swerve->Pose3();
      const auto v = m_swerve->FieldVelocity();
      char text[200];
      std::snprintf(text, sizeof(text), "%s at t=%.2f s, robot (%.2f, %.2f, %.0f deg) at %.2f m/s",
                    name.c_str(), m_time, p.x, p.y, p.yaw * 180 / kPi, std::hypot(v.vx, v.vy));
      m_metrics.hits.emplace_back(text);
    }
    if (name.rfind(reefscape::kPerimeterName, 0) == 0) {
      m_metrics.wallHits++;
      m_metrics.worstWallImpulse = std::max(m_metrics.worstWallImpulse, e.impulse);
    } else if (name.rfind(reefscape::kReefPrefix, 0) == 0) {
      m_metrics.reefHits++;
      m_metrics.obstacleHits++;
    } else {
      m_metrics.obstacleHits++;
    }
  }
  m_touching = std::move(now);
  if (m_swerve->Beached()) {
    m_metrics.beachedSeconds += dt;
  }
  m_wasBeached = m_swerve->Beached();
  m_metrics.maxTiltDeg = std::max(m_metrics.maxTiltDeg, m_swerve->TiltAngle() * 180 / kPi);
  if (!m_metrics.tippedOver && m_swerve->TippedOver()) {
    char text[120];
    std::snprintf(text, sizeof(text), "tipped over at t=%.2f s", m_time);
    m_metrics.hits.emplace_back(text);
  }
  m_metrics.tippedOver |= m_swerve->TippedOver();
  const double margin = m_swerve->SupportMargin();
  if (margin < 0) {
    m_metrics.unsupportedSeconds += dt;
  }
  if (margin < m_metrics.minSupportMargin) {
    m_metrics.minSupportMargin = margin;
    m_metrics.minSupportMarginAt = m_time;
  }
  m_metrics.minBatteryVolts = std::min(m_metrics.minBatteryVolts, m_battery.BusVoltage());
}

void PhysicsWorld::Publish() {
  const arm::ArmState a = ArmTrue();
  m_poseLog.Set(TruePose3d());
  m_componentsLog.Set(
      std::vector<frc::Pose3d>{arm::ComponentPose(a, arm::Component::kFixedStage),
                               arm::ComponentPose(a, arm::Component::kStage1),
                               arm::ComponentPose(a, arm::Component::kCarriage),
                               arm::ComponentPose(a, arm::Component::kEndEffector)});
  // Coral: on the carpet, on the branches, and in the end effector.
  std::vector<frc::Pose3d> coral = m_scoredCoral;
  for (const auto& g : m_groundCoral) {
    coral.push_back(frc::Pose3d{units::meter_t{g.x}, units::meter_t{g.y}, 0.057_m,
                                frc::Rotation3d{0_rad, 0_rad, units::radian_t{g.yaw}}});
  }
  const frc::Pose3d robot = TruePose3d();
  if (m_coral.state != Held::kNone) {
    const arm::Point c = arm::CoralCenter(a);
    const double out = m_coral.s;
    const double b = arm::EndEffectorAngle(a);
    coral.push_back(robot.TransformBy(
        frc::Transform3d{frc::Translation3d{units::meter_t{c.x + out * std::cos(b)}, 0_m,
                                            units::meter_t{c.z + out * std::sin(b)}},
                         frc::Rotation3d{0_rad, units::radian_t{-b}, 0_rad}}));
  }
  m_coralLog.Set(coral);
  std::vector<frc::Translation3d> coralPoints;
  for (const auto& p : coral) {
    coralPoints.push_back(p.Translation());
  }
  m_fuelLog.Set(coralPoints);
  // Algae: on the reefs and staged, loose (carpet and air), and in the end effector.
  std::vector<frc::Translation3d> algae;
  for (const auto& f : m_fixedAlgae) {
    if (f.present) {
      algae.push_back(
          frc::Translation3d{units::meter_t{f.x}, units::meter_t{f.y}, units::meter_t{f.z}});
    }
  }
  for (const auto& p : m_algaeBalls->GroundPositions()) {
    algae.push_back(
        frc::Translation3d{units::meter_t{p[0]}, units::meter_t{p[1]}, units::meter_t{p[2]}});
  }
  std::vector<frc::Translation3d> flying;
  for (const auto& p : m_algaeBalls->FlyingPositions()) {
    flying.push_back(
        frc::Translation3d{units::meter_t{p[0]}, units::meter_t{p[1]}, units::meter_t{p[2]}});
    algae.push_back(flying.back());
  }
  if (m_algae.state != Held::kNone) {
    const Vec3 seat = ArmPointWorld(arm::AlgaeCenter(a));
    algae.push_back(frc::Translation3d{units::meter_t{seat[0]}, units::meter_t{seat[1]},
                                       units::meter_t{seat[2]}});
  }
  m_algaeLog.Set(algae);
  m_flyingLog.Set(flying);
  m_batteryLog.Set(m_battery.BusVoltage());
  m_currentLog.Set(m_battery.TotalCurrent());
  m_heightLog.Set(arm::ArmTopHeight(a));
  m_tiltLog.Set(m_swerve->TiltAngle() * 180 / kPi);
  m_marginLog.Set(m_swerve->SupportMargin());
  m_beachedLog.Set(m_swerve->Beached());
  std::vector<double> loads;
  for (std::size_t i = 0; i < m_swerve->ModuleCount(); i++) {
    loads.push_back(m_swerve->ModuleNormalForce(i));
  }
  m_wheelLoadLog.Set(loads);
  std::string contacts;
  for (const auto& e : m_swerve->Contacts()) {
    if (e.impulse >= kHitImpulse) {
      contacts += std::string{e.name} + " ";
    }
  }
  m_contactLog.Set(contacts);
  m_holdsCoralLog.Set(HoldsCoral());
  m_holdsAlgaeLog.Set(HoldsAlgae());
  m_pointsLog.Set(m_metrics.points);
  m_autoPointsLog.Set(m_metrics.autoPoints);
  m_coralScoredLog.Set(std::vector<double>{static_cast<double>(m_metrics.coralScored[0]),
                                           static_cast<double>(m_metrics.coralScored[1]),
                                           static_cast<double>(m_metrics.coralScored[2]),
                                           static_cast<double>(m_metrics.coralScored[3])});
  m_algaeNetLog.Set(m_metrics.algaeNet);
  m_algaeProcessorLog.Set(m_metrics.algaeProcessor);
}

}  // namespace sim
