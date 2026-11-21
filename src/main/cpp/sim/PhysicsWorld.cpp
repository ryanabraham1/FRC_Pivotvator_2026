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
#include <ctre/phoenix6/controls/DynamicMotionMagicVoltage.hpp>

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
                  150.0 * arm::kDeg,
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
                  -210.0 * arm::kDeg,
                  70.0 * arm::kDeg,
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
      m_groundCoral.push_back({c.x, c.y, 0.0, true});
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
    // Processor: the ball reaches the wall inside the opening (7 in to 27 in off the carpet,
    // 28 in wide) moving into it. The perimeter wall stops everything else.
    mayhem::sim::GoalVolume proc;
    proc.name = red ? "processor_red" : "processor_blue";
    proc.shape = mayhem::sim::GoalVolume::Shape::Box;
    constexpr double kR = sc::algae::kRadiusM;
    constexpr double kFit = 0.03;  // the ball squeezes through a little off-centre
    proc.cx = red ? fc::kFieldLength - fc::processor::kBlueX : fc::processor::kBlueX;
    proc.cy = red ? fc::kFieldWidth - (kR - 0.045) : kR - 0.045;
    proc.halfX = fc::processor::kOpeningHalfWidth - kR + kFit;
    proc.halfY = 0.055;
    proc.zMin = fc::processor::kOpeningBottom + kR - kFit;
    proc.zMax = fc::processor::kOpeningTop - kR + kFit;
    proc.entryDirection = {0, red ? 1.0 : -1.0, 0};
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

void PhysicsWorld::SetMotionMagic(Mechanism mechanism, double cruise, double acceleration) {
  for (auto& m : m_motors) {
    if (m->mechanism == mechanism) {
      auto cfg = m->emulator.Config();
      cfg.mmCruiseVelocity = cruise;
      cfg.mmAcceleration = acceleration;
      m->emulator.Configure(cfg);
    }
  }
}

double PhysicsWorld::StatorFraction(Mechanism mechanism) const {
  double worst = 0;
  for (const auto& m : m_motors) {
    if (m->mechanism == mechanism) {
      const auto& cfg = m->emulator.Config();
      const double limit = cfg.statorLimitEnable ? cfg.statorLimit : 1e9;
      worst = std::max(worst, std::abs(m->emulator.StatorCurrent()) / limit);
    }
  }
  return worst;
}

double PhysicsWorld::TiltDegrees() const { return m_swerve->TiltAngle() * 180 / kPi; }
double PhysicsWorld::SupportMargin() const { return m_swerve->SupportMargin(); }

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
void PhysicsWorld::PreloadAlgae() {
  m_algae = {Held::kSeated, 0.0};
  m_algaeEe = {arm::kAlgaeCenterAlongM, arm::kAlgaeCenterUpM, 0.0};
}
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

Vec3 PhysicsWorld::EeToWorld(const arm::ArmState& a, const Vec3& e) const {
  const arm::Point p = arm::EndEffectorPoint(a, e[0], e[1]);
  const frc::Pose3d robot = mayhem::sim::ToPose3d(m_swerve->Pose3());
  const frc::Translation3d world =
      robot
          .TransformBy(frc::Transform3d{frc::Translation3d{units::meter_t{p.x}, units::meter_t{e[2]},
                                                           units::meter_t{p.z}},
                                        frc::Rotation3d{}})
          .Translation();
  return {world.X().value(), world.Y().value(), world.Z().value()};
}

Vec3 PhysicsWorld::WorldToEe(const arm::ArmState& a, const Vec3& w) const {
  const frc::Pose3d robot = mayhem::sim::ToPose3d(m_swerve->Pose3());
  const frc::Translation3d rel =
      (frc::Translation3d{units::meter_t{w[0]}, units::meter_t{w[1]}, units::meter_t{w[2]}} -
       robot.Translation())
          .RotateBy(-robot.Rotation());
  const arm::Point wrist = arm::Wrist(a);
  const double b = arm::EndEffectorAngle(a);
  const double dx = rel.X().value() - wrist.x, dz = rel.Z().value() - wrist.z;
  return {dx * std::cos(b) + dz * std::sin(b), -dx * std::sin(b) + dz * std::cos(b),
          rel.Y().value()};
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
    ApplyCoralHardwareLimits();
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
    // The coral CANrange measures at 100 Hz (ShortRange100Hz); the code sees its latest sample.
    if (m_time - m_coralRangeSampleTime >= 0.010 - 1e-9) {
      m_coralOpenRangeSample = CoralRangeNow(true);
      m_coralFarRangeSample = CoralRangeNow(false);
      m_coralRangeSampleTime = m_time;
    }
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
    auto request = mayhem::sim::FromApplied(*applied);
    // Dynamic Motion Magic (the profile in the request), which the emulator does not take yet:
    // the request's cruise and acceleration into the emulated Talon's profile, then plain Motion
    // Magic to the position.
    if (const auto* dyn =
            dynamic_cast<const ctre::phoenix6::controls::DynamicMotionMagicVoltage*>(applied.get())) {
      auto cfg = m->emulator.Config();
      cfg.mmCruiseVelocity = dyn->Velocity.value();
      cfg.mmAcceleration = dyn->Acceleration.value();
      m->emulator.Configure(cfg);
      request = mayhem::sim::MotionMagicVoltage{dyn->Position.value(), dyn->FeedForward.value(),
                                                dyn->Slot, dyn->EnableFOC};
    }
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
    if (m->mechanism == Mechanism::kCoralRollers && !m->follower) {
      const auto* v = dynamic_cast<const ctre::phoenix6::controls::VoltageOut*>(applied.get());
      m_coralRequestVolts = v ? v->Output.value() : 0.0;
      m_coralIgnoreLimits = v && v->IgnoreHardwareLimits;
    }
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
  const arm::Payload payload = HeldPayload();
  const arm::MassPoint load = arm::PivotLoad(a, payload);
  const double dx = load.com.x - arm::kPivotX, dz = load.com.z - arm::kPivotZ;
  m_pivotPlant.inertia = load.pivotInertia;
  m_pivotPlant.massKg = load.mass;
  m_pivotPlant.comLengthM = std::hypot(dx, dz);
  m_pivotPlant.SetPitchOffset(std::atan2(dz, dx) - a.pivot - pitch);
  m_elevatorPlant.massKg = arm::ElevatorMovingMass(a.extension, payload.mass);
  m_elevatorPlant.angleFromHorizontal = a.pivot;
  m_elevatorPlant.SetPitchOffset(-pitch);
  const arm::WristLoadResult wristLoad = arm::WristLoad(payload);
  m_wristPlant.inertia = wristLoad.inertia;
  m_wristPlant.massKg = wristLoad.mass;
  m_wristPlant.comLengthM = wristLoad.radius;
  m_wristPlant.SetPitchOffset(a.pivot + wristLoad.angle - pitch);

  // Rollers: a seated piece squeezed by rollers pulling in stalls them; a sliding piece barely
  // loads them.
  namespace mech = sc::mechanisms;
  const auto load_for = [&](const HeldPiece& piece, double volts) {
    if (piece.state == Held::kSeated && volts >= 0) {
      return mech::kSeatedLoadTorque;
    }
    return piece.state == Held::kNone ? 0.01 : mech::kSlidingLoadTorque;
  };
  // A coral never stalls the coral wheels: nothing stops it inside, it runs through.
  m_coralRoller.SetLoadTorque(m_coral.state == Held::kNone ? 0.01 : mech::kSlidingLoadTorque);
  m_algaeRoller.SetLoadTorque(load_for(m_algae, RollerVolts(Mechanism::kAlgaeRoller)));

  step(Mechanism::kPivot, m_pivotPlant);
  step(Mechanism::kElevator, m_elevatorPlant);
  step(Mechanism::kWrist, m_wristPlant);
  step(Mechanism::kCoralRollers, m_coralRoller);
  step(Mechanism::kAlgaeRoller, m_algaeRoller);
}

arm::Payload PhysicsWorld::HeldPayload() const {
  return arm::HeldPayload(m_coral.state != Held::kNone, m_algae.state != Held::kNone, m_coral.s);
}

void PhysicsWorld::ApplyArmLoadToChassis() {
  // The chassis model carries the arm at its stowed CoM. On top of that, every 1 ms:
  //  1. the arm's weight (and a held piece's) moves with it: its weight acts at the arm's CoM now,
  //     not the stowed one, and the chassis must also accelerate it there (the robot's own
  //     acceleration);
  //  2. accelerating the arm itself pushes back on the chassis through the pivot: the change of
  //     the arm's momentum (a force at the pivot) and of its angular momentum about the pivot (a
  //     torque, which the pivot motors react into the frame).
  const arm::ArmState a = ArmTrue();
  const arm::Payload payload = HeldPayload();
  const arm::MassPoint load = arm::PivotLoad(a, payload);
  const Vec3 at = ArmPointWorld(load.com);
  const Vec3 stowed = ArmPointWorld(m_stowedArmCom);
  const double armMass = sc::robot::kArmMassKg * m_perturbation.massScale;
  const double m = armMass + payload.mass;
  const Vec3 accel = m_swerve->Acceleration();
  // The arm moved from its stowed CoM to `at`; the held piece is extra mass.
  m_swerve->ApplyExternalForce3(-m * accel[0], -m * accel[1], -m * kGravity, at[0], at[1], at[2]);
  m_swerve->ApplyExternalForce3(armMass * accel[0], armMass * accel[1], armMass * kGravity,
                                stowed[0], stowed[1], stowed[2]);

  // 2. Momentum and angular momentum (about the pivot, robot x-z plane) of the arm's parts.
  const arm::ArmParts parts = arm::Parts(a, payload);
  double px = 0, pz = 0, h = 0;
  for (std::size_t i = 0; i < parts.at.size(); i++) {
    const double vx = m_armPartsValid ? (parts.at[i].x - m_armPartsPrev[i].x) / kDt : 0.0;
    const double vz = m_armPartsValid ? (parts.at[i].z - m_armPartsPrev[i].z) / kDt : 0.0;
    const double mi = parts.mass[i] * (i < 4 ? m_perturbation.massScale : 1.0);
    px += mi * vx;
    pz += mi * vz;
    // r x v, y component (robot y is left): z vx - x vz about the pivot.
    h += mi * ((parts.at[i].z - arm::kPivotZ) * vx - (parts.at[i].x - arm::kPivotX) * vz);
    m_armPartsPrev[i] = parts.at[i];
  }
  // The end effector's own spin.
  const double eeAngle = arm::EndEffectorAngle(a);
  h -= arm::kEndEffectorOwnInertia * (m_armPartsValid ? (eeAngle - m_eeAnglePrev) / kDt : 0.0);
  m_eeAnglePrev = eeAngle;
  // Rates of change through the structure's compliance: the belts, chain and tubes stretch, so a
  // step in a part's speed (stage 1 picked up by the carriage at its hardstop) reaches the chassis
  // over tens of ms, not in one 1 ms step. A 30 ms first-order lag.
  constexpr double kAlpha = kDt / 0.030;
  double fx = 0, fz = 0, ty = 0;
  if (m_armPartsValid) {
    fx = (px - m_armMomentum[0]) / kDt;
    fz = (pz - m_armMomentum[1]) / kDt;
    ty = (h - m_armMomentum[2]) / kDt;
  }
  m_armReaction[0] += kAlpha * (fx - m_armReaction[0]);
  m_armReaction[1] += kAlpha * (fz - m_armReaction[1]);
  m_armReaction[2] += kAlpha * (ty - m_armReaction[2]);
  m_armMomentum = {px, pz, h};
  m_armPartsValid = true;
  // The arm needs +F (and +T about the pivot) to accelerate; the chassis gets the opposite.
  const double yaw = m_swerve->Pose3().yaw;
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  const Vec3 pivot = ArmPointWorld({arm::kPivotX, arm::kPivotZ});
  const double rfx = -m_armReaction[0], rfz = -m_armReaction[1], rty = -m_armReaction[2];
  m_swerve->ApplyExternalForce3(rfx * cy, rfx * sy, rfz, pivot[0], pivot[1], pivot[2]);
  // The torque about the robot's y axis as a couple of forces along its x axis, 0.5 m apart:
  // a force F along x at height +h gives z F about y.
  constexpr double kHalf = 0.25;
  const double f = rty / (2 * kHalf);
  m_swerve->ApplyExternalForce3(f * cy, f * sy, 0, pivot[0], pivot[1], pivot[2] + kHalf);
  m_swerve->ApplyExternalForce3(-f * cy, -f * sy, 0, pivot[0], pivot[1], pivot[2] - kHalf);
  m_lastArmReactionTorque = rty;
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

Vec3 PhysicsWorld::CoralDirectionWorld() const {
  const double e = arm::CoralExitAngle(ArmTrue());
  const double yaw = m_swerve->Pose3().yaw;
  return {std::cos(e) * std::cos(yaw), std::cos(e) * std::sin(yaw), std::sin(e)};
}

Vec3 PhysicsWorld::HeldCoralCenter() const {
  // Seated, the coral's open-side end is at the end effector's opening; pushed out by s.
  const Vec3 tip = ArmPointWorld(arm::CoralTip(ArmTrue()));
  const Vec3 d = CoralDirectionWorld();
  const double back = arm::kCoralLengthM / 2 - m_coral.s;
  return {tip[0] - d[0] * back, tip[1] - d[1] * back, tip[2] - d[2] * back};
}

bool PhysicsWorld::TryCaptureCoral(const Vec3& c, const Vec3& d) {
  if (!m_fieldEnabled) {
    return false;
  }
  const bool red = WeAreRed();
  const int alliance = red ? 1 : 0;
  const double half = arm::kCoralLengthM / 2;
  // A pipe goes onto the coral when its tip is inside the coral's bore, with the coral lined up
  // with the pipe (it then slides down it).
  const double play = arm::kCoralBoreRadiusM - arm::kPipeRadiusM;
  for (int face = 0; face < 6; face++) {
    const auto n = reefscape::FaceNormal(red, face);
    for (bool left : {true, false}) {
      for (int level = 2; level <= 4; level++) {
        if (m_branches[alliance][face][left ? 0 : 1][level - 2]) {
          continue;
        }
        const auto tip = reefscape::BranchTip(red, face, left, level);
        const double pitch = level == 4 ? kPi / 2 : fc::reef::kBranchPitchDeg * kPi / 180;
        const Vec3 axis{n.x * std::cos(pitch), n.y * std::cos(pitch), std::sin(pitch)};
        const double aligned = -(d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2]);
        if (aligned < std::cos((level == 4 ? 50.0 : 35.0) * kPi / 180)) {
          continue;
        }
        const Vec3 rel{tip.x - c[0], tip.y - c[1], tip.z - c[2]};
        const double t = rel[0] * d[0] + rel[1] * d[1] + rel[2] * d[2];
        const double rx = rel[0] - t * d[0], ry = rel[1] - t * d[1], rz = rel[2] - t * d[2];
        if (t > half - 0.01 || t < -half || std::sqrt(rx * rx + ry * ry + rz * rz) > play) {
          continue;
        }
        m_branches[alliance][face][left ? 0 : 1][level - 2] = true;
        m_metrics.coralScored[level - 1]++;
        m_metrics.scoredOwnHub++;
        const bool autonomous = frc::DriverStation::IsAutonomous();
        const int points = level == 2   ? (autonomous ? 4 : 3)
                           : level == 3 ? (autonomous ? 6 : 4)
                                        : (autonomous ? 7 : 5);
        AddPoints(points, std::string{"coral "} + fc::reef::kFaceNames[face] +
                              (left ? " left" : " right") + " L" + std::to_string(level));
        // Slid down the pipe until it rests on it.
        const double down = half - 0.04;
        m_scoredCoral.push_back(frc::Pose3d{
            units::meter_t{tip.x - axis[0] * down}, units::meter_t{tip.y - axis[1] * down},
            units::meter_t{tip.z - axis[2] * down},
            frc::Rotation3d{0_rad, units::radian_t{pitch}, units::radian_t{std::atan2(n.y, n.x)}}});
        return true;
      }
    }
    // The trough (L1): the coral's centre comes down into it in front of the face.
    const auto fcenter = reefscape::FaceCenter(red, face);
    const double out = (c[0] - fcenter.x) * n.x + (c[1] - fcenter.y) * n.y;
    const double along = -(c[0] - fcenter.x) * n.y + (c[1] - fcenter.y) * n.x;
    if (out > -0.02 && out < fc::reef::kTroughDepth + 0.08 && std::abs(along) < 0.42 &&
        c[2] < fc::reef::kTroughTopHeight + 0.02 && c[2] > fc::reef::kTroughHeight - 0.05) {
      m_trough[alliance]++;
      m_metrics.coralScored[0]++;
      m_metrics.scoredOwnHub++;
      AddPoints(frc::DriverStation::IsAutonomous() ? 3 : 2,
                std::string{"coral L1 trough "} + fc::reef::kFaceNames[face]);
      m_scoredCoral.push_back(frc::Pose3d{
          units::meter_t{fcenter.x + n.x * 0.09}, units::meter_t{fcenter.y + n.y * 0.09},
          units::meter_t{fc::reef::kTroughTopHeight - 0.03},
          frc::Rotation3d{0_rad, 0_rad, units::radian_t{std::atan2(n.y, n.x) + kPi / 2}}});
      return true;
    }
  }
  return false;
}

void PhysicsWorld::StepCoral(double dt) {
  const arm::ArmState a = ArmTrue();
  const double volts = RollerVolts(Mechanism::kCoralRollers);
  // Positive roller speed pulls the coral in (toward seated).
  const double surface = m_coralRoller.Velocity() * end_effector::kCoralWheelRadiusM;
  switch (m_coral.state) {
    case Held::kNone: {
      if (std::abs(volts) < 2.0 || !m_fieldEnabled) {
        m_stationTimer = 0;
        if (m_fieldEnabled) {
          StepStandingCoral(volts);  // the end effector can still come down over, or hit, one
        }
        break;
      }
      // Coral station: the human player drops a coral down the chute once the opening is there.
      const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
      bool atChute = false;
      for (bool red : {false, true}) {
        for (const auto& c : reefscape::ChuteExits(red)) {
          atChute |= Dist(tip, c.x, c.y, c.z) <= sc::coral::kStationCaptureM;
        }
      }
      if (StepStandingCoral(volts)) {
        return;
      }
      // The station's coral comes in the open end: the wheels must pull that way.
      m_stationTimer = atChute && volts > 0 ? m_stationTimer + dt : 0;
      // A coral lying on the carpet where the wheel stacks are, lined up with them.
      const Vec3 seat = HeldCoralCenter();
      const Vec3 d = CoralDirectionWorld();
      // A ground coral comes in the far end: the wheels must pull that way.
      if (volts < 0 && seat[2] < 0.15 && std::abs(d[2]) < 0.3) {
        for (auto it = m_groundCoral.begin(); it != m_groundCoral.end(); ++it) {
          // Lying along the coral path (its far end toward the opening), within 20 deg.
          const double along = std::abs(std::cos(it->yaw - std::atan2(d[1], d[0])));
          if (!it->standing && along >= 0.94 &&
              std::hypot(seat[0] - it->x, seat[1] - it->y) <= sc::coral::kGroundCaptureM) {
            m_groundCoral.erase(it);
            // In through the far end (the end effector hangs down, open end toward the robot).
            m_coral = {Held::kEntering, -sc::coral::kTravelM + 0.005};
            m_metrics.intaked++;
            return;
          }
        }
      }
      if (m_stationTimer >= sc::coral::kStationLoadSeconds * m_perturbation.stationDelayScale) {
        m_coral = {Held::kEntering, sc::coral::kTravelM - 0.005};
        m_metrics.intaked++;
        m_stationTimer = 0;
      }
      break;
    }
    case Held::kEntering:
    case Held::kLeaving:
    case Held::kSeated: {
      // The wheels carry it along the path (s: from centred, toward the open end). Nothing stops it
      // inside: it leaves through whichever end the wheels drive it to.
      const double ds = -surface * dt;
      m_coral.s += ds;
      m_coral.state = std::abs(ds) < 1e-7          ? Held::kSeated
                      : (m_coral.s > 0) == (ds > 0) ? Held::kLeaving
                                                    : Held::kEntering;
      // Pushed out over a pipe (either end): the pipe goes into the coral and it is on the branch.
      const Vec3 out = CoralDirectionWorld();
      const Vec3 travel = m_coral.s > 0 ? out : Vec3{-out[0], -out[1], -out[2]};
      if (m_coral.state == Held::kLeaving && TryCaptureCoral(HeldCoralCenter(), travel)) {
        m_coral = {};
        m_metrics.shotsFired++;
        break;
      }
      if (m_coral.s >= sc::coral::kTravelM) {
        ReleaseCoral(1);
      } else if (m_coral.s <= -sc::coral::kTravelM) {
        ReleaseCoral(-1);
      }
      break;
    }
  }
  // Coral in the air: gravity, and onto a pipe if one goes into it, else onto the carpet.
  for (auto it = m_flyingCoral.begin(); it != m_flyingCoral.end();) {
    it->v[2] -= kGravity * dt;
    for (int k = 0; k < 3; k++) {
      it->c[k] += it->v[k] * dt;
    }
    if (TryCaptureCoral(it->c, it->d)) {
      it = m_flyingCoral.erase(it);
      continue;
    }
    // On the carpet, or into the reef's body (it drops off it in front of the face).
    const double low = it->c[2] - std::abs(it->d[2]) * arm::kCoralLengthM / 2;
    bool inReef = false;
    for (bool red : {false, true}) {
      const auto rc = fc::reef::Center(red);
      inReef |= std::hypot(it->c[0] - rc.X().value(), it->c[1] - rc.Y().value()) <
                    fc::reef::kFaceApothem - 0.05 &&
                it->c[2] < 1.9;
    }
    if (low <= 0.057 || inReef) {
      m_metrics.coralMissed++;
      char text[160];
      std::snprintf(text, sizeof(text), "coral missed at t=%.2f s, landed near (%.2f, %.2f)",
                    m_time, it->c[0], it->c[1]);
      m_metrics.scores.emplace_back(text);
      m_groundCoral.push_back({std::clamp(it->c[0], 0.2, fc::kFieldLength - 0.2),
                               std::clamp(it->c[1], 0.2, fc::kFieldWidth - 0.2),
                               std::atan2(it->d[1], it->d[0])});
      it = m_flyingCoral.erase(it);
      continue;
    }
    ++it;
  }
}

void PhysicsWorld::KnockOver(GroundCoral& c, double yaw, const char* by) {
  // It pivots on its base and lands lying half a coral length that way; the algae balanced on it
  // falls.
  c.standing = false;
  c.entered = false;
  c.yaw = yaw;
  const double bx = c.x, by0 = c.y;
  c.x += std::cos(yaw) * arm::kCoralLengthM / 2;
  c.y += std::sin(yaw) * arm::kCoralLengthM / 2;
  for (auto& f : m_fixedAlgae) {
    if (f.present && f.z < 0.8 && std::hypot(f.x - bx, f.y - by0) < 0.05) {
      f.present = false;
      m_algaeBalls->Spawn(f.x, f.y, f.z, Vec3{std::cos(yaw) * 0.5, std::sin(yaw) * 0.5, 0});
    }
  }
  char text[160];
  std::snprintf(text, sizeof(text), "staged coral knocked over by the %s at t=%.2f s", by, m_time);
  m_metrics.hits.emplace_back(text);
}

bool PhysicsWorld::StepStandingCoral(double volts) {
  const arm::ArmState a = ArmTrue();
  const Vec3 tip = ArmPointWorld(arm::CoralTip(a));
  const Vec3 d = CoralDirectionWorld();  // out of the open end
  constexpr double kAlignCos = 0.966;    // 15 deg
  // The coral's top goes into the opening off-centre by up to this: the compliant wheel stacks
  // squish about 1/2 in each side and lead it in.
  constexpr double kPlayM = 0.03;
  // The end effector around the opening, as a cylinder about the coral path (m).
  constexpr double kBodyRadiusM = 0.15;
  const double length = arm::kCoralLengthM;
  const auto pose = m_swerve->Pose3();
  const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
  for (auto it = m_groundCoral.begin(); it != m_groundCoral.end(); ++it) {
    if (!it->standing) {
      continue;
    }
    // The bumpers run into it: over it goes.
    {
      const double dx = it->x - pose.x, dy = it->y - pose.y;
      const double along = dx * cy + dy * sy, side = -dx * sy + dy * cy;
      const double reach = sc::robot::kBumperLengthM / 2 + 0.057;
      if (std::abs(along) < reach && std::abs(side) < reach) {
        KnockOver(*it, pose.yaw, "bumpers");
        continue;
      }
    }
    // The end effector's body (its CAD outline across the plates) runs into it: over it goes,
    // pushed the way the robot faces. (Coming down over it lined up is the opening, not the body.)
    if (!it->entered) {
      bool hit = false;
      for (double z : {0.03, 0.10, 0.17, 0.24, 0.29}) {
        const Vec3 e = WorldToEe(a, {it->x, it->y, z});
        if (std::abs(e[2]) < arm::kAlgaeWheelHalfWidthM + 0.057 &&
            arm::EndEffectorHullDistance(e[0], e[1]) < 0.057) {
          hit = true;
          break;
        }
      }
      if (hit) {
        KnockOver(*it, pose.yaw, "end effector");
        continue;
      }
    }
    const Vec3 r{it->x - tip[0], it->y - tip[1], length - tip[2]};  // tip to the coral's top
    if (std::hypot(r[0], r[1]) > 0.6) {
      it->entered = false;
      continue;
    }
    // Into the opening (against d), and off the path's axis.
    const double depth = -(r[0] * d[0] + r[1] * d[1] + r[2] * d[2]);
    const Vec3 off{r[0] + d[0] * depth, r[1] + d[1] * depth, r[2] + d[2] * depth};
    const double lateral = std::sqrt(off[0] * off[0] + off[1] * off[1] + off[2] * off[2]);
    const bool aligned = -d[2] >= kAlignCos && lateral <= kPlayM;
    if (depth <= 0) {
      it->entered = aligned;  // above its top: lined up or not
      continue;
    }
    if (depth >= length + 0.15 || lateral > kBodyRadiusM) {
      continue;  // clear of it
    }
    if (!(aligned && it->entered)) {
      continue;  // in the opening off-axis: the body check below decides
    }
    // Lined up and coming down over it: the wheels grip it once it is in far enough, and pull it
    // up inside (positive: in through the open end).
    if (volts > 0 && length - depth < sc::coral::kTravelM - 0.005) {
      m_coral = {Held::kEntering, length - depth};
      m_groundCoral.erase(it);
      m_metrics.intaked++;
      return true;
    }
  }
  return false;
}

namespace {
/**
 * One reef branch's pipes in its vertical plane (r out from the reef's centre along the face
 * normal, z up), from the 2025 field model (AdvantageScope's AndyMark field): the trunk, the L2 and
 * L3 arms up and out at 35 deg to their tips, the L4 arm and its vertical post. Pipe radius 0.021.
 */
struct PipeSegment {
  double r0, z0, r1, z1;
};
constexpr std::array<PipeSegment, 5> kBranchPipes = {{{0.537, 0.46, 0.537, 1.45},
                                                      {0.537, 0.625, 0.776, 0.795},
                                                      {0.537, 1.03, 0.776, 1.20},
                                                      {0.537, 1.38, 0.78, 1.58},
                                                      {0.78, 1.58, 0.78, 1.83}}};
constexpr double kPipeRadius = 0.021;
/** The base under the trough: a hexagonal prism (flats 0.82 m from the centre) up to 0.47 m. */
constexpr double kBaseApothem = 0.82, kBaseTop = 0.47;
}  // namespace

double PhysicsWorld::ArmReefPenetration() const {
  const auto pose = m_swerve->Pose3();
  const double cy = std::cos(pose.yaw), sy = std::sin(pose.yaw);
  const arm::ArmState a = ArmTrue();
  // The arm's outline in the robot's x-z plane: the elevator stages (0.07-0.21 m below the
  // elevator line, on the wrist side, from the CAD) and the end effector's CAD outline.
  std::vector<arm::Point> pts;
  // Points of the end effector in its coral channel (between the wheel stacks), where a post goes
  // into the coral: they don't hit the L4 post.
  std::vector<bool> channel;
  const double length = arm::kWristAlongM + a.extension + 0.04;
  for (int k = 0; k <= 20; k++) {
    for (double below : {0.07, 0.14, 0.21}) {
      pts.push_back(arm::ElevatorPoint(a.pivot, length * k / 20, below));
      channel.push_back(false);
    }
  }
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); i++) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 4; k++) {
      const double t = k / 4.0;
      const double along = p[0] + (q[0] - p[0]) * t;
      pts.push_back(arm::EndEffectorPoint(a, along, p[1] + (q[1] - p[1]) * t));
      channel.push_back(along > 0.06 && along < 0.20);
    }
  }
  // Across the arm's width: the elevator and end effector span about +-0.15 m sideways.
  constexpr std::array<double, 3> kAcross = {-0.12, 0.0, 0.12};
  double worst = 0;
  for (bool red : {false, true}) {
    const auto c = fc::reef::Center(red);
    const double cx0 = c.X().value(), cy0 = c.Y().value();
    if (std::hypot(pose.x - cx0, pose.y - cy0) > 2.8) {
      continue;
    }
    for (std::size_t ip = 0; ip < pts.size(); ip++) {
      const auto& p = pts[ip];
      for (double across : kAcross) {
        const double wx = pose.x + p.x * cy - across * sy - cx0;
        const double wy = pose.y + p.x * sy + across * cy - cy0;
        double out = -1e9;
        for (int face = 0; face < fc::reef::kFaces; face++) {
          const double n = fc::reef::FaceNormal(face, red);
          const double r = wx * std::cos(n) + wy * std::sin(n);
          out = std::max(out, r);
          // This face's two branches: the point's offset from each branch's vertical plane.
          const double lateral = -wx * std::sin(n) + wy * std::cos(n);
          for (double side : {-1.0, 1.0}) {
            const double dl = lateral - side * fc::reef::kBranchHalfSpacing;
            if (std::abs(dl) > 0.06 || r < 0.3) {
              continue;
            }
            for (std::size_t is = 0; is < kBranchPipes.size(); is++) {
              if (channel[ip] && is == kBranchPipes.size() - 1) {
                continue;  // the L4 post, into the coral
              }
              const auto& s = kBranchPipes[is];
              const double vr = s.r1 - s.r0, vz = s.z1 - s.z0;
              const double t = std::clamp(((r - s.r0) * vr + (p.z - s.z0) * vz) / (vr * vr + vz * vz),
                                          0.0, 1.0);
              const double d = std::hypot(std::hypot(r - s.r0 - t * vr, p.z - s.z0 - t * vz), dl);
              worst = std::max(worst, kPipeRadius - d);
            }
          }
        }
        if (p.z < kBaseTop) {
          worst = std::max(worst, kBaseApothem - out);
        }
      }
    }
  }
  return worst;
}

double PhysicsWorld::CoralRangeNow(bool openEnd) const {
  constexpr double kToCoralM = 0.03, kToFarWheelsM = 0.16;
  if (m_coral.state == Held::kNone) {
    return kToFarWheelsM;
  }
  // Along the path from the centre (toward the open end): where this CANrange looks, and the
  // coral's extent.
  const double half = arm::kCoralLengthM / 2;
  const double at = openEnd ? half - end_effector::kCoralRangeInsetM
                            : -half + end_effector::kCoralRangeInsetM;
  return std::abs(at - m_coral.s) <= half ? kToCoralM : kToFarWheelsM;
}

void PhysicsWorld::ApplyCoralHardwareLimits() {
  // Forward (pulling in through the open end) stops on the far CANrange, reverse on the open one,
  // as the Talon does from the CANranges' 100 Hz detection; brake mode then holds the wheels.
  if (m_coralIgnoreLimits) {
    return;
  }
  const bool forward = m_coralRequestVolts > 0 && m_coralFarRangeSample < end_effector::kCoralDetectM;
  const bool reverse =
      m_coralRequestVolts < 0 && m_coralOpenRangeSample < end_effector::kCoralDetectM;
  if (!forward && !reverse) {
    return;
  }
  for (auto& m : m_motors) {
    if (m->mechanism == Mechanism::kCoralRollers && !m->follower) {
      m->emulator.SetControl(mayhem::sim::NeutralOut{});
    }
  }
}

void PhysicsWorld::ReleaseCoral(int side) {
  // Out of the rollers: it carries on along its axis at the rollers' surface speed, plus the
  // robot's own velocity.
  const Vec3 out = CoralDirectionWorld();
  const Vec3 d{out[0] * side, out[1] * side, out[2] * side};
  const Vec3 c = HeldCoralCenter();
  const double speed = std::abs(m_coralRoller.Velocity()) * end_effector::kCoralWheelRadiusM;
  const auto v = m_swerve->FieldVelocity();
  m_flyingCoral.push_back({c, d, {d[0] * speed + v.vx, d[1] * speed + v.vy, d[2] * speed}});
  m_coral = {};
  if (side > 0) {
    m_metrics.shotsFired++;
  } else {
    char text[120];
    std::snprintf(text, sizeof(text), "coral ran out the far end of the end effector at t=%.2f s",
                  m_time);
    m_metrics.hits.emplace_back(text);
  }
}

namespace {
/**
 * Gap between an algae (centre e in the end-effector frame: along, up, lateral) and one row of
 * flex wheels (0 bottom, 1 top): negative when the ball presses into the wheels.
 */
double AlgaeWheelGap(const Vec3& e, int row) {
  const double along = row == 0 ? arm::kAlgaeBottomRollerAlongM : arm::kAlgaeTopRollerAlongM;
  const double up = row == 0 ? arm::kAlgaeBottomRollerUpM : arm::kAlgaeTopRollerUpM;
  const double lateral = std::max(0.0, std::abs(e[2]) - arm::kAlgaeWheelHalfWidthM);
  return std::hypot(std::hypot(e[0] - along, e[1] - up), lateral) - arm::kAlgaeRadiusM -
         arm::kAlgaeWheelRadiusM;
}
/** True if the ball is on the open (mouth) side of the two rows, where the wheels can draw it in. */
bool AlgaeInMouth(const Vec3& e) {
  const double mx = (arm::kAlgaeBottomRollerAlongM + arm::kAlgaeTopRollerAlongM) / 2;
  const double mu = (arm::kAlgaeBottomRollerUpM + arm::kAlgaeTopRollerUpM) / 2;
  return (e[0] - mx) * std::cos(arm::kAlgaeMouthAngle) +
             (e[1] - mu) * std::sin(arm::kAlgaeMouthAngle) >
         0;
}
}  // namespace

void PhysicsWorld::StepAlgae(double dt) {
  const arm::ArmState a = ArmTrue();
  // Positive: the wheels' surfaces move toward the seat (pulling in).
  const double surface = m_algaeRoller.Velocity() * arm::kAlgaeWheelRadiusM;
  const Vec3 seatEe{arm::kAlgaeCenterAlongM, arm::kAlgaeCenterUpM, 0.0};
  const Vec3 seatWorld = EeToWorld(a, seatEe);
  m_algaeSeatVelocity = m_algaeSeatValid
                            ? Vec3{(seatWorld[0] - m_algaeSeatWorld[0]) / dt,
                                   (seatWorld[1] - m_algaeSeatWorld[1]) / dt,
                                   (seatWorld[2] - m_algaeSeatWorld[2]) / dt}
                            : Vec3{0, 0, 0};
  m_algaeSeatWorld = seatWorld;
  m_algaeSeatValid = true;
  const auto pose = m_swerve->Pose3();
  // Only pieces within reach of the end effector need the frame transform.
  constexpr double kReach = 2.0;
  const auto nearby = [&](double x, double y) {
    return std::hypot(x - pose.x, y - pose.y) < kReach;
  };
  const auto touching = [](const Vec3& e) {
    return AlgaeWheelGap(e, 0) <= 0 || AlgaeWheelGap(e, 1) <= 0;
  };

  if (m_algae.state == Held::kNone) {
    const bool pulling = surface >= sc::algae::kGripSurfaceSpeed;
    // An algae resting on the reef: drawn in only when the spinning wheels touch it from the
    // mouth side; any other wheel contact knocks it off the pipes.
    for (auto& f : m_fixedAlgae) {
      if (!f.present || !nearby(f.x, f.y)) {
        continue;
      }
      const Vec3 e = WorldToEe(a, {f.x, f.y, f.z});
      // Gripped: the spinning wheels touch it through the mouth.
      if (pulling && AlgaeInMouth(e) && touching(e)) {
        f.present = false;
        m_algae = {Held::kEntering, 0.0};
        m_algaeEe = e;
        m_metrics.intaked++;
        return;
      }
      // Knocked off: wedged between two pipes, it only comes off when the end effector really
      // shoves into it (wheels or its body, its CAD outline across the plates, which outside the
      // mouth is solid); a scrape leaves it where it is.
      const double sideOut = std::max(0.0, std::abs(e[2]) - arm::kAlgaeWheelHalfWidthM);
      const double reach =
          sideOut < arm::kAlgaeRadiusM
              ? std::sqrt(arm::kAlgaeRadiusM * arm::kAlgaeRadiusM - sideOut * sideOut)
              : -1.0;
      const bool shoved =
          AlgaeWheelGap(e, 0) < -sc::algae::kDislodgeDepthM ||
          AlgaeWheelGap(e, 1) < -sc::algae::kDislodgeDepthM ||
          (!AlgaeInMouth(e) &&
           arm::EndEffectorHullDistance(e[0], e[1]) < reach - sc::algae::kDislodgeDepthM);
      if (!shoved) {
        continue;
      }
      f.present = false;
      m_algaeBalls->Spawn(f.x, f.y, f.z, m_algaeSeatVelocity);
      // Reef algae sit between the pipes (0.95 / 1.35 m); staged ones on a coral (0.51 m).
      const bool staged = f.z < 0.8;
      char text[200];
      std::snprintf(text, sizeof(text), "%s algae knocked off by the end effector at t=%.2f s (%s)",
                    staged ? "staged" : "reef", m_time,
                    touching(e) && AlgaeInMouth(e) ? "wheels not pulling" : "hit from outside the mouth");
      m_metrics.hits.emplace_back(text);
      (staged ? m_metrics.stagedAlgaeKnockedOff : m_metrics.algaeKnockedOff)++;
    }
    // Loose algae (carpet or air): drawn in the same way; otherwise the wheels shove it.
    const auto& balls = m_algaeBalls->Balls();
    for (std::size_t i = 0; i < balls.size(); i++) {
      const auto& b = balls[i];
      if ((b.state != mayhem::sim::PieceState::OnGround &&
           b.state != mayhem::sim::PieceState::Flying) ||
          !nearby(b.position[0], b.position[1])) {
        continue;
      }
      const Vec3 e = WorldToEe(a, b.position);
      if (!touching(e)) {
        continue;
      }
      if (pulling && AlgaeInMouth(e)) {
        m_algaeBalls->Remove(static_cast<int>(i));
        m_algae = {Held::kEntering, 0.0};
        m_algaeEe = e;
        m_metrics.intaked++;
        return;
      }
      // Push it out of the deeper row along the contact normal, matching the end effector's speed.
      const int row = AlgaeWheelGap(e, 0) < AlgaeWheelGap(e, 1) ? 0 : 1;
      const double gap = AlgaeWheelGap(e, row);
      const Vec3 wheel = EeToWorld(
          a, {row == 0 ? arm::kAlgaeBottomRollerAlongM : arm::kAlgaeTopRollerAlongM,
              row == 0 ? arm::kAlgaeBottomRollerUpM : arm::kAlgaeTopRollerUpM,
              std::clamp(e[2], -arm::kAlgaeWheelHalfWidthM, arm::kAlgaeWheelHalfWidthM)});
      Vec3 n{b.position[0] - wheel[0], b.position[1] - wheel[1], b.position[2] - wheel[2]};
      const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
      if (len < 1e-6) {
        continue;
      }
      n = {n[0] / len, n[1] / len, n[2] / len};
      auto& ball = m_algaeBalls->Get(static_cast<int>(i));
      for (int k = 0; k < 3; k++) {
        ball.position[k] -= n[k] * gap;
      }
      const double vRel = (ball.velocity[0] - m_algaeSeatVelocity[0]) * n[0] +
                          (ball.velocity[1] - m_algaeSeatVelocity[1]) * n[1] +
                          (ball.velocity[2] - m_algaeSeatVelocity[2]) * n[2];
      if (vRel < 0) {
        for (int k = 0; k < 3; k++) {
          ball.velocity[k] -= (1 + sc::algae::kRestitution) * vRel * n[k];
        }
        ball.state = mayhem::sim::PieceState::Flying;
      }
    }
    return;
  }

  // Gripped: the wheels move the ball. Squeezed between both rows it goes at the wheels' surface
  // speed; rolled against one row, at half of it.
  const double g0 = AlgaeWheelGap(m_algaeEe, 0), g1 = AlgaeWheelGap(m_algaeEe, 1);
  const bool both = g0 <= 1e-3 && g1 <= 1e-3;
  const double speed = std::abs(surface) * (both ? 1.0 : 0.5);
  if (surface >= 0) {
    const double dx = seatEe[0] - m_algaeEe[0], du = seatEe[1] - m_algaeEe[1];
    const double remaining = std::hypot(dx, du);
    if (remaining <= speed * dt || remaining < 1e-4) {
      m_algaeEe = {seatEe[0], seatEe[1], m_algaeEe[2]};
      m_algae = {Held::kSeated, 0.0};
    } else {
      m_algaeEe[0] += dx / remaining * speed * dt;
      m_algaeEe[1] += du / remaining * speed * dt;
      m_algae = {Held::kEntering, remaining};
      // Touching one row with the wheels stopped: nothing holds it, it drops out.
      if (!both && surface < sc::algae::kGripSurfaceSpeed) {
        ReleaseAlgae();
      }
    }
    return;
  }
  // Wheels reversed: out through the mouth until it clears both rows.
  m_algaeEe[0] += std::cos(arm::kAlgaeMouthAngle) * speed * dt;
  m_algaeEe[1] += std::sin(arm::kAlgaeMouthAngle) * speed * dt;
  m_algae = {Held::kLeaving, 0.0};
  if (AlgaeWheelGap(m_algaeEe, 0) > 0 && AlgaeWheelGap(m_algaeEe, 1) > 0) {
    ReleaseAlgae();
  }
}

void PhysicsWorld::ReleaseAlgae() {
  const arm::ArmState a = ArmTrue();
  const Vec3 at = EeToWorld(a, m_algaeEe);
  // It leaves through the mouth at the wheels' surface speed (if they are pushing it out), plus
  // the end effector's own velocity (the robot driving and the arm swinging).
  const double m = arm::AlgaeMouthAngle(a);
  const double yaw = m_swerve->Pose3().yaw;
  const Vec3 dir{std::cos(m) * std::cos(yaw), std::cos(m) * std::sin(yaw), std::sin(m)};
  const double surface = m_algaeRoller.Velocity() * arm::kAlgaeWheelRadiusM;
  const double speed = surface < 0 ? -surface * sc::algae::kLaunchSpeedRatio : 0.0;
  const Vec3 v{dir[0] * speed + m_algaeSeatVelocity[0], dir[1] * speed + m_algaeSeatVelocity[1],
               dir[2] * speed + m_algaeSeatVelocity[2]};
  m_algaeBalls->Spawn(at[0], at[1], std::max(at[2], sc::algae::kRadiusM), v);
  m_algae = {};
  if (speed > 0) {
    m_metrics.shotsFired++;
  }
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
  // The end effector against the carpet or the bumpers (the wheels give a centimetre).
  const double armClear = arm::EndEffectorClearance(ArmTrue(), HoldsAlgae());
  m_metrics.minArmClearance = std::min(m_metrics.minArmClearance, armClear);
  const bool armTouching = armClear < -0.01;
  if (armTouching && !m_armTouching) {
    m_metrics.armHits++;
    const arm::ArmState a = ArmTrue();
    char text[200];
    std::snprintf(text, sizeof(text),
                  "end effector into the carpet/bumpers at t=%.2f s (%.0f mm; pivot %.1f deg, "
                  "extension %.3f m, wrist %.1f deg)",
                  m_time, armClear * 1000, a.pivot / arm::kDeg, a.extension, a.wrist / arm::kDeg);
    m_metrics.hits.emplace_back(text);
  }
  m_armTouching = armTouching;
  const double inReef = ArmReefPenetration();
  if (inReef > 0.01 && !m_armInReef) {
    m_metrics.armReefHits++;
    const arm::ArmState a = ArmTrue();
    char text[200];
    std::snprintf(text, sizeof(text),
                  "arm into the reef's branches at t=%.2f s (%.0f mm; pivot %.1f deg, extension "
                  "%.3f m, wrist %.1f deg)",
                  m_time, inReef * 1000, a.pivot / arm::kDeg, a.extension, a.wrist / arm::kDeg);
    m_metrics.hits.emplace_back(text);
  }
  m_armInReef = inReef > 0.01;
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
    // Lying on the carpet (its 4.5 in OD resting on it), or standing on end (centre half a coral
    // up, axis vertical) with a staged algae balanced on top.
    coral.push_back(
        g.standing
            ? frc::Pose3d{units::meter_t{g.x}, units::meter_t{g.y},
                          units::meter_t{arm::kCoralLengthM / 2},
                          frc::Rotation3d{0_rad, units::radian_t{-kPi / 2}, units::radian_t{g.yaw}}}
            : frc::Pose3d{units::meter_t{g.x}, units::meter_t{g.y}, 0.057_m,
                          frc::Rotation3d{0_rad, 0_rad, units::radian_t{g.yaw}}});
  }
  auto coralPose = [](const Vec3& c, const Vec3& d) {
    return frc::Pose3d{
        units::meter_t{c[0]}, units::meter_t{c[1]}, units::meter_t{c[2]},
        frc::Rotation3d{0_rad, units::radian_t{-std::asin(std::clamp(d[2], -1.0, 1.0))},
                        units::radian_t{std::atan2(d[1], d[0])}}};
  };
  if (m_coral.state != Held::kNone) {
    coral.push_back(coralPose(HeldCoralCenter(), CoralDirectionWorld()));
  }
  for (const auto& f : m_flyingCoral) {
    coral.push_back(coralPose(f.c, f.d));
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
    const Vec3 seat = EeToWorld(a, m_algaeEe);
    algae.push_back(frc::Translation3d{units::meter_t{seat[0]}, units::meter_t{seat[1]},
                                       units::meter_t{seat[2]}});
  }
  m_algaeLog.Set(algae);
  m_flyingLog.Set(flying);
  m_batteryLog.Set(m_battery.BusVoltage());
  m_currentLog.Set(m_battery.TotalCurrent());
  m_heightLog.Set(arm::ArmTopHeight(a));
  m_armTorqueLog.Set(m_lastArmReactionTorque);
  m_armForceLog.Set(std::hypot(m_armReaction[0], m_armReaction[1]));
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
