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

#include "mayhem/sim/phoenix6.hpp"
#include "mayhem/sim/swerve_requests.hpp"
#include "mayhem/sim/wpilib_sim.hpp"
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
namespace rs = mayhem::games::reefscape2025;
using mayhem::sim::DcMotor;
using mayhem::sim::TalonFx;
using mayhem::sim::Vec3;
constexpr double kPi = std::numbers::pi;
constexpr double kDt = sc::kPhysicsDt;
constexpr int kTicksPerControl = 4;  // Phoenix's odometry/control thread: 250 Hz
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

}  // namespace

// ------------------------------------------------------------------------------------------------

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

  // The game: the field (unless an empty carpet), its algae and coral, and its scoring. The robot
  // goes into both piece solvers, then its colliders, then the reef's (SetupCoral).
  m_game = std::make_unique<rs::Game>(g_nextField, CoralParams(), m_metrics);
  m_game->onPoints = [this](const std::string& text) { m_lastScoreLog.Set(text); };
  m_robotIndex = m_game->Algae().AddRobot(m_swerve.get());
  SetupCoral();
  SetupArmColliders();
  if (FieldEnabled()) {
    PreloadCoral();  // the match preload
  }

  // Starting pose: open carpet in the blue alliance zone, facing the reef.
  SetTruePose(frc::Pose2d{3_m, 2_m, frc::Rotation2d{}});
  m_wasAuto = false;
}

void PhysicsWorld::AttachMotor(Mechanism mechanism, ctre::phoenix6::hardware::TalonFX& device,
                               const ctre::phoenix6::configs::TalonFXConfiguration& config,
                               const DcMotor& trapezoidal, const DcMotor& foc) {
  auto& emulator = m_motors.Attach(mechanism, device, config, trapezoidal, foc);
  if (mechanism == Mechanism::kCoralRollers) {
    // The coral Talon's remote hardware limits: forward on the far CANrange, reverse on the open
    // one.
    emulator.AttachCanRange(end_effector::kCoralOpenRangeId, &m_openRange);
    emulator.AttachCanRange(end_effector::kCoralFarRangeId, &m_farRange);
  }
}

void PhysicsWorld::SetMotionMagic(Mechanism mechanism, double cruise, double acceleration) {
  m_motors.SetMotionMagic(mechanism, cruise, acceleration);
}

double PhysicsWorld::StatorFraction(Mechanism mechanism) const {
  return m_motors.StatorFraction(mechanism);
}

double PhysicsWorld::TiltDegrees() const { return m_swerve->TiltAngle() * 180 / kPi; }
double PhysicsWorld::SupportMargin() const { return m_swerve->SupportMargin(); }

const TalonFx& PhysicsWorld::Motor(const ctre::phoenix6::hardware::TalonFX& device) const {
  return m_motors.Motor(device);
}

void PhysicsWorld::SetMechanismPosition(const ctre::phoenix6::hardware::TalonFX& device,
                                        double rotations) {
  m_motors.SetMechanismPosition(device, rotations);
}

frc::Pose2d PhysicsWorld::TruePose() const { return mayhem::sim::ToPose2d(m_swerve->Pose()); }
frc::Pose3d PhysicsWorld::TruePose3d() const { return mayhem::sim::ToPose3d(m_swerve->Pose3()); }

void PhysicsWorld::SetTruePose(const frc::Pose2d& pose) {
  m_swerve->SetPose(pose.X().value(), pose.Y().value(), pose.Rotation().Radians().value(),
                    &m_game->FieldTerrain());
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

void PhysicsWorld::PreloadAlgae() {
  m_algae = {Held::kSeated, 0.0};
  m_algaeEe = {arm::kAlgaeCenterAlongM, arm::kAlgaeCenterUpM, 0.0};
}
void PhysicsWorld::PlaceAlgae(double x, double y) { m_game->Algae().Spawn(x, y); }

bool PhysicsWorld::WeAreRed() const {
  return frc::DriverStation::GetAlliance().value_or(frc::DriverStation::Alliance::kBlue) ==
         frc::DriverStation::Alliance::kRed;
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
          .TransformBy(frc::Transform3d{
              frc::Translation3d{units::meter_t{p.x}, units::meter_t{e[2]}, units::meter_t{p.z}},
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
  m_motors.ReadControls();
  const bool enabled = frc::DriverStation::IsEnabled();
  const bool autonomous = frc::DriverStation::IsAutonomousEnabled();
  if (m_wasAuto && !autonomous) {
    // Leave: the robot's bumpers fully off the starting line at the end of auto.
    m_game->AssessLeave(TruePose().X().value(), sc::robot::kBumperLengthM, WeAreRed());
  }
  m_wasAuto = autonomous;
  for (int k = 0; k < steps; k++) {
    const double bus = m_battery.BusVoltage();
    // roboRIO brownout (Robot sets the threshold to 4.75 V): outputs off until it recovers.
    m_metrics.brownedOut |= m_brownout.Update(bus);
    if (k % kTicksPerControl == 0 && m_controlTick) {
      m_controlTick(start + k * kDt);
    }
    if (m_brownout.Active() || !enabled) {
      mayhem::sim::phoenix6::NeutralSwerve(*m_swerve);
      m_motors.Neutral();
    }
    // The coral CANranges measure at 100 Hz (ShortRange100Hz); the Talon's limits and the code see
    // their latest sample.
    m_openRange.SetDistance(CoralRangeNow(true));
    m_farRange.SetDistance(CoralRangeNow(false));
    m_openRange.Step(kDt);
    m_farRange.Step(kDt);
    const arm::ArmState armBefore = ArmTrue();
    const auto poseBefore = m_swerve->Pose3();
    const auto overlapBefore = ArmOverlap(armBefore);
    StepMechanisms(kDt, bus);
    const auto overlapArm = ArmOverlap(ArmTrue());
    const auto armBlock = mayhem::sim::Blocking(overlapBefore, overlapArm, kArmContactSlopM);
    if (armBlock.blocked) {
      // Reject the joint motion into a solid. Motion away from a contact can still proceed.
      m_pivotPlant.SetState(armBefore.pivot, 0);
      m_elevatorPlant.SetState(armBefore.extension, 0);
      m_wristPlant.SetState(armBefore.wrist, 0);
    }
    ApplyArmLoadToChassis();
    // The robot's collision box (pieces, other robots, overhead structures) is the chassis and the
    // folded arm; a raised arm is a thin frame, not a solid block, so it does not push pieces.
    m_swerve->SetRobotHeight(std::min(arm::ArmTopHeight(ArmTrue()), sc::robot::kCollisionHeightM));
    m_swerve->Step(kDt, bus, &m_game->FieldTerrain(), &m_game->FieldObstacles());
    const auto overlapDrive = ArmOverlap(ArmTrue());
    const auto& overlapAtRest = armBlock.blocked ? overlapBefore : overlapArm;
    const auto driveBlock = mayhem::sim::Blocking(overlapAtRest, overlapDrive, kArmContactSlopM);
    if (driveBlock.blocked) {
      // Inelastic contact: the chassis slides along the solid. It is pushed back out along the
      // contact's horizontal normal by what this step added, and loses its speed into the solid;
      // its speed along the surface and its turning stay. A contact from above (or one the push
      // does not clear) puts it back at the previous admissible position. The drivetrain's
      // encoders are kept, as on a real robot pinned against something.
      const auto& c = driveBlock.contact;
      const double excess = c.depth - std::max(kArmContactSlopM, overlapAtRest.GroupDepth(c.group));
      const double horizontal = std::hypot(c.normal[0], c.normal[1]);
      bool slid = false;
      if (horizontal > 0.5) {
        const double nx = c.normal[0] / horizontal, ny = c.normal[1] / horizontal;
        const double push = excess / horizontal + 1e-4;
        const auto now = m_swerve->Pose3();
        const auto v = m_swerve->FieldVelocity();
        m_swerve->SetPose(now.x + nx * push, now.y + ny * push, now.yaw, &m_game->FieldTerrain());
        const double into = std::min(0.0, v.vx * nx + v.vy * ny);
        m_swerve->SetVelocity(v.vx - into * nx, v.vy - into * ny, v.omega);
        slid =
            !mayhem::sim::Blocking(overlapAtRest, ArmOverlap(ArmTrue()), kArmContactSlopM).blocked;
      }
      if (!slid) {
        m_swerve->SetPose(poseBefore.x, poseBefore.y, poseBefore.yaw, &m_game->FieldTerrain());
      }
    }
    if (std::getenv("REEF_DBG") && m_time > 1.1 && m_time < 1.4) {  // DEBUG-TEMP
      const auto a1 = ArmTrue();
      std::printf("DBG SIM t=%.3f armBlock=%d driveBlock=%d before=%.3f/%.4f/%.3f after=%.3f/%.4f/%.3f pose %.4f,%.4f,%.4f -> %.4f,%.4f,%.4f\n",
                  m_time, armBlock.blocked, driveBlock.blocked, armBefore.pivot / arm::kDeg,
                  armBefore.extension, armBefore.wrist / arm::kDeg, a1.pivot / arm::kDeg,
                  a1.extension, a1.wrist / arm::kDeg, poseBefore.x, poseBefore.y, poseBefore.yaw,
                  m_swerve->Pose3().x, m_swerve->Pose3().y, m_swerve->Pose3().yaw);
    }
    RecordArmFieldContact(armBlock, driveBlock);
    StepGame(kDt);
    const double current = m_motors.AddSupplyCurrent(m_swerve->TotalSupplyCurrent());
    m_battery.Step(current, kDt);
    m_metrics.maxTotalCurrent = std::max(m_metrics.maxTotalCurrent, current);
    UpdateMetrics(kDt);
    m_time += kDt;
  }
  frc::sim::RoboRioSim::SetVInVoltage(units::volt_t{m_battery.BusVoltage()});
  Publish();
}

void PhysicsWorld::StepMechanisms(double dt, double bus) {
  auto step = [&](Mechanism which, auto& plant) { m_motors.Step(which, plant, dt, bus); };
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
  m_algaeRoller.SetLoadTorque(load_for(m_algae, m_motors.LeaderVoltage(Mechanism::kAlgaeRoller)));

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
void PhysicsWorld::StepGame(double dt) {
  m_game->match = {m_time, frc::DriverStation::IsAutonomous(), WeAreRed()};
  StepCoral(dt);
  m_game->StepCoralPhysics(dt);
  StepAlgae(dt);
  CheckHeldAlgaeBargeContact();
  m_game->StepAlgaeAndNet(dt);
}

void PhysicsWorld::CheckHeldAlgaeBargeContact() {
  if (m_algae.state == Held::kNone || std::abs(m_swerve->Pose3().x - rs::barge::kNetX) > 2.0) {
    return;
  }
  namespace vec = mayhem::sim::vec;
  const Vec3 center = EeToWorld(ArmTrue(), m_algaeEe);
  mayhem::sim::SurfaceContact deepest;
  const auto& obstacles = m_game->FieldObstacles();
  for (std::size_t i = 0; i < obstacles.Prisms().size(); ++i) {
    if (!obstacles.Prisms()[i].name.starts_with(rs::kBargePrefix))
      continue;
    const auto contact =
        obstacles.SphereVsPrism(center[0], center[1], center[2], sc::algae::kRadiusM, i);
    if (contact.depth > deepest.depth)
      deepest = contact;
  }
  if (deepest.depth <= 0.0)
    return;
  // Field contact strips the ball from the compliant rollers. Start it on the field side of the
  // contact with its seat velocity reflected by the surface, rather than launching it through.
  const Vec3 at = vec::Add(center, vec::Scale(deepest.normal, deepest.depth));
  const double vn = std::min(0.0, vec::Dot(m_algaeSeatVelocity, deepest.normal));
  const double restitution = m_game->Algae().Params().obstacleRestitution;
  const Vec3 velocity =
      vec::Sub(m_algaeSeatVelocity, vec::Scale(deepest.normal, (1 + restitution) * vn));
  m_game->Algae().Launch(at, velocity);
  m_algae = {};
  ++m_metrics.obstacleHits;
  char message[100];
  std::snprintf(message, sizeof(message), "held algae hit the barge at t=%.2f s", m_time);
  m_metrics.hits.emplace_back(message);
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

namespace {
mayhem::sim::RigidPose ToRigid(const frc::Pose3d& p) {
  const auto q = p.Rotation().GetQuaternion();
  return {{p.X().value(), p.Y().value(), p.Z().value()}, {q.W(), q.X(), q.Y(), q.Z()}};
}
}  // namespace

void PhysicsWorld::SetupArmColliders() {
  // The components of the AdvantageScope model (tools/sim/advantagescope/
  // Robot_Pivotvator2025.joints.json), in its order; shapes in each component's frame (x along the
  // elevator or the end effector, y left, z up from it at the CAD pose).
  using mayhem::sim::ColliderShape;
  static constexpr std::array<const char*, 4> kNames = {"Elevator fixed stage", "Elevator stage 1",
                                                        "Carriage", "End effector"};
  for (const char* name : kNames) {
    m_armBody.AddComponent(name);
  }
  // Each elevator stage: the tubes 0.07-0.21 m below the elevator line, 0.24 m wide, from the
  // stage's origin to the wrist (and 4 cm past it), from the CAD. Together they reach from the
  // pivot to the carriage's end at any extension.
  for (auto c : {arm::Component::kFixedStage, arm::Component::kStage1, arm::Component::kCarriage}) {
    m_armBody.AddShape(
        static_cast<int>(c),
        ColliderShape::Box({0, -0.12, -0.21}, {arm::kWristAlongM + 0.04, 0.12, -0.07},
                           {0.025, 0.12, 0.07}));
  }
  // The end effector's CAD outline on both plates and in the middle. In the middle, the coral
  // path's open channel lets an L4 post through.
  std::vector<mayhem::sim::Vec3> outline, channel;
  for (std::size_t i = 0; i < arm::kEndEffectorHull.size(); ++i) {
    const auto& p = arm::kEndEffectorHull[i];
    const auto& q = arm::kEndEffectorHull[(i + 1) % arm::kEndEffectorHull.size()];
    for (int k = 0; k < 4; ++k) {
      const double along = std::lerp(p[0], q[0], k / 4.0), up = std::lerp(p[1], q[1], k / 4.0);
      for (double across : {-0.12, 0.0, 0.12}) {
        const bool open = across == 0.0 && along > 0.06 && along < 0.20;
        (open ? channel : outline).push_back({along, across, up});
      }
    }
  }
  const int ee = static_cast<int>(arm::Component::kEndEffector);
  auto plates = ColliderShape::Hull(outline);
  plates.name = "end effector";
  m_armBody.AddShape(ee, plates);
  auto open = ColliderShape::Hull(channel);
  open.name = "end effector channel";
  open.passes = rs::mechanism::kOpenChannel;
  m_armBody.AddShape(ee, open);
  // What it holds (placed each step).
  m_heldCoralShape = m_armBody.AddShape(ee, rs::mechanism::HeldCoral({0, 0, 0}, {0, 0, 0}));
  m_heldAlgaeShape = m_armBody.AddShape(ee, rs::mechanism::HeldAlgae({0, 0, 0}));
}

mayhem::sim::MechanismOverlap PhysicsWorld::ArmOverlap(const arm::ArmState& a) {
  if (!FieldEnabled()) {
    return {};
  }
  // The held coral along its path (s toward the open end) and the gripped algae, in the end
  // effector's frame (along, left, up).
  const bool coral = m_coral.state != Held::kNone;
  if (coral) {
    const double up = arm::kCoralCenterUpM - m_coral.s, half = arm::kCoralLengthM / 2;
    m_armBody.SetShape(m_heldCoralShape,
                       rs::mechanism::HeldCoral({arm::kCoralCenterAlongM, 0, up - half},
                                                {arm::kCoralCenterAlongM, 0, up + half}));
  }
  m_armBody.SetShapeEnabled(m_heldCoralShape, coral);
  const bool algae = m_algae.state != Held::kNone;
  if (algae) {
    m_armBody.SetShape(m_heldAlgaeShape,
                       rs::mechanism::HeldAlgae({m_algaeEe[0], m_algaeEe[2], m_algaeEe[1]}));
  }
  m_armBody.SetShapeEnabled(m_heldAlgaeShape, algae);
  // The component poses the robot model logs (Sim/Components), on the robot's true pose.
  std::vector<mayhem::sim::RigidPose> poses;
  for (auto c : {arm::Component::kFixedStage, arm::Component::kStage1, arm::Component::kCarriage,
                 arm::Component::kEndEffector}) {
    poses.push_back(ToRigid(arm::ComponentPose(a, c)));
  }
  m_armBody.SetPoses(m_swerve->Pose3(), poses);
  return m_armBody.Overlap(m_game->MechanismSolids());
}

void PhysicsWorld::RecordArmFieldContact(const mayhem::sim::MechanismBlock& arm,
                                         const mayhem::sim::MechanismBlock& drive) {
  // A contact the arm is held against blocks it on and off (each step that would go deeper); it is
  // one contact until the arm has been clear of that group for this long.
  constexpr double kSameContactS = 0.5;
  for (const auto* block : {&arm, &drive}) {
    for (const auto& c : block->contacts) {
      const auto it = m_armBlockedAt.find(c.group);
      const bool known = it != m_armBlockedAt.end() && m_time - it->second < kSameContactS;
      if (it != m_armBlockedAt.end()) {
        it->second = m_time;
      } else {
        m_armBlockedAt.emplace(std::string{c.group}, m_time);
      }
      if (known) {
        continue;
      }
      // Once per contact: the reef and the barge in their own counts, everything else in one.
      if (c.group == rs::mechanism::kReef) {
        ++m_metrics.armReefHits;
      } else if (c.group == rs::mechanism::kBarge) {
        ++m_metrics.obstacleHits;
      } else {
        ++m_metrics.armFieldHits;
      }
      const std::string part =
          c.shapeName.empty() ? std::string{c.componentName} : std::string{c.shapeName};
      char message[200];
      std::snprintf(message, sizeof(message),
                    "arm blocked by %.*s at t=%.2f s (%s on %.*s, %.0f mm at %.2f, %.2f, %.2f)",
                    static_cast<int>(c.group.size()), c.group.data(), m_time, part.c_str(),
                    static_cast<int>(c.solidName.size()), c.solidName.data(), c.depth * 1000,
                    c.point[0], c.point[1], c.point[2]);
      m_metrics.hits.emplace_back(message);
    }
  }
}

double PhysicsWorld::CoralRangeNow(bool openEnd) const {
  constexpr double kToCoralM = 0.03, kToFarWheelsM = 0.16;
  if (m_coral.state == Held::kNone) {
    return kToFarWheelsM;
  }
  // Along the path from the centre (toward the open end): where this CANrange looks, and the
  // coral's extent.
  const double half = arm::kCoralLengthM / 2;
  const double at =
      openEnd ? half - end_effector::kCoralRangeInsetM : -half + end_effector::kCoralRangeInsetM;
  return std::abs(at - m_coral.s) <= half ? kToCoralM : kToFarWheelsM;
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
/** True if the ball is on the open (mouth) side of the two rows, where the wheels can draw it in.
 */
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
  m_algaeSeatVelocity = m_algaeSeatValid ? Vec3{(seatWorld[0] - m_algaeSeatWorld[0]) / dt,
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
    auto& fixedAlgae = m_game->ReefAndStagedAlgae();
    for (std::size_t fi = 0; fi < fixedAlgae.size(); fi++) {
      auto& f = fixedAlgae[fi];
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
      const bool shoved = AlgaeWheelGap(e, 0) < -sc::algae::kDislodgeDepthM ||
                          AlgaeWheelGap(e, 1) < -sc::algae::kDislodgeDepthM ||
                          (!AlgaeInMouth(e) && arm::EndEffectorHullDistance(e[0], e[1]) <
                                                   reach - sc::algae::kDislodgeDepthM);
      if (!shoved) {
        f.pressed = false;
        continue;
      }
      // A reef algae rests on its two branches against the pipes behind it: it comes off when
      // the end effector's push is out from the reef or upward (a sweep down the reef's face, a
      // pull, a lift). Pushed toward the reef it only presses into the pipes, and stays.
      const bool staged = f.z < 0.8;
      if (!staged) {
        const auto centre = rs::reef::Center(std::abs(f.x - rs::reef::Center(true)[0]) <
                                             std::abs(f.x - rs::reef::Center(false)[0]));
        const double nx = f.x - centre[0], ny = f.y - centre[1];
        const double n = std::max(std::hypot(nx, ny), 1e-6);
        const double outward = (m_algaeSeatVelocity[0] * nx + m_algaeSeatVelocity[1] * ny) / n;
        if (outward < sc::algae::kDislodgeOutSpeed &&
            m_algaeSeatVelocity[2] < sc::algae::kDislodgeOutSpeed) {
          if (!f.pressed) {
            f.pressed = true;
            m_metrics.algaePressed++;
            char text[200];
            std::snprintf(
                text, sizeof(text),
                "end effector pushed into a reef algae toward the reef at t=%.2f s (it stays)",
                m_time);
            m_metrics.hits.emplace_back(text);
          }
          continue;
        }
      }
      m_game->ReleaseFixedAlgae(fi, m_algaeSeatVelocity);
      // (Reef algae sit between the pipes, 0.95 / 1.35 m; staged ones on a coral, 0.51 m.)
      char text[200];
      std::snprintf(
          text, sizeof(text), "%s algae knocked off by the end effector at t=%.2f s (%s)",
          staged ? "staged" : "reef", m_time,
          touching(e) && AlgaeInMouth(e) ? "wheels not pulling" : "hit from outside the mouth");
      m_metrics.hits.emplace_back(text);
      (staged ? m_metrics.stagedAlgaeKnockedOff : m_metrics.algaeKnockedOff)++;
    }
    // Loose algae (carpet or air): drawn in the same way; otherwise the wheels shove it.
    auto& algaeBalls = m_game->Algae();
    const auto& balls = algaeBalls.Balls();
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
        algaeBalls.Remove(static_cast<int>(i));
        m_algae = {Held::kEntering, 0.0};
        m_algaeEe = e;
        m_metrics.intaked++;
        return;
      }
      // Push it out of the deeper row along the contact normal, matching the end effector's speed.
      const int row = AlgaeWheelGap(e, 0) < AlgaeWheelGap(e, 1) ? 0 : 1;
      const double gap = AlgaeWheelGap(e, row);
      const Vec3 wheel =
          EeToWorld(a, {row == 0 ? arm::kAlgaeBottomRollerAlongM : arm::kAlgaeTopRollerAlongM,
                        row == 0 ? arm::kAlgaeBottomRollerUpM : arm::kAlgaeTopRollerUpM,
                        std::clamp(e[2], -arm::kAlgaeWheelHalfWidthM, arm::kAlgaeWheelHalfWidthM)});
      Vec3 n{b.position[0] - wheel[0], b.position[1] - wheel[1], b.position[2] - wheel[2]};
      const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
      if (len < 1e-6) {
        continue;
      }
      n = {n[0] / len, n[1] / len, n[2] / len};
      auto& ball = algaeBalls.Get(static_cast<int>(i));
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
  m_game->Algae().Spawn(at[0], at[1], std::max(at[2], sc::algae::kRadiusM), v);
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
    if (name.rfind(rs::kPerimeterName, 0) == 0) {
      m_metrics.wallHits++;
      m_metrics.worstWallImpulse = std::max(m_metrics.worstWallImpulse, e.impulse);
    } else if (name.rfind(rs::kReefPrefix, 0) == 0) {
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
  if (m_swerve->Beached()) {
    m_metrics.beachedSeconds += dt;
  }
  m_wasBeached = m_swerve->Beached();
  {
    // A wheel lifting (driven onto a coral, the arm's reaction, a bump): the first time it tilts
    // past 3 deg, say where and what it is touching.
    const double tilt = m_swerve->TiltAngle() * 180 / kPi;
    if (tilt > 3.0 && m_metrics.maxTiltDeg <= 3.0) {
      const auto pose = m_swerve->Pose3();
      double nearest = 1e9;
      for (const auto& c : m_game->Coral().Pieces()) {
        if (c.state != mayhem::sim::CylinderState::Held &&
            c.state != mayhem::sim::CylinderState::Removed) {
          nearest = std::min(nearest, std::hypot(c.position[0] - pose.x, c.position[1] - pose.y));
        }
      }
      char text[200];
      std::snprintf(text, sizeof(text),
                    "robot tilted %.1f deg at t=%.2f s at (%.2f, %.2f); nearest loose coral %.2f m "
                    "from its centre",
                    tilt, m_time, pose.x, pose.y, nearest);
      m_metrics.hits.emplace_back(text);
    }
    m_metrics.maxTiltDeg = std::max(m_metrics.maxTiltDeg, tilt);
    m_metrics.maxReachM = std::max(m_metrics.maxReachM, arm::ReachBeyondFrame(ArmTrue()));
  }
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
  // Coral: every piece (loose, held, on a branch), as the rigid bodies the sim moves.
  const std::vector<frc::Pose3d> coral = mayhem::sim::ToPoses(m_game->Coral().Poses());
  m_coralLog.Set(coral);
  std::vector<frc::Translation3d> coralPoints;
  for (const auto& p : coral) {
    coralPoints.push_back(p.Translation());
  }
  m_fuelLog.Set(coralPoints);
  // Algae: on the reefs and staged, loose (carpet and air), and in the end effector.
  std::vector<frc::Translation3d> algae;
  for (const auto& f : m_game->ReefAndStagedAlgae()) {
    if (f.present) {
      algae.push_back(
          frc::Translation3d{units::meter_t{f.x}, units::meter_t{f.y}, units::meter_t{f.z}});
    }
  }
  for (const auto& p : m_game->Algae().GroundPositions()) {
    algae.push_back(
        frc::Translation3d{units::meter_t{p[0]}, units::meter_t{p[1]}, units::meter_t{p[2]}});
  }
  std::vector<frc::Translation3d> flying;
  for (const auto& p : m_game->Algae().FlyingPositions()) {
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
  for (const auto& [group, when] : m_armBlockedAt) {
    if (m_time - when < 0.1) {
      contacts += "arm:" + group + " ";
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
