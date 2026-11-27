// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "DriverControls.h"

#include <cmath>

#include <frc/DriverStation.h>

#include "subsystems/swerve/Drivetrain.h"
#include "subsystems/swerve/SwerveConstants.h"

namespace sc = swerve_constants;

namespace {
/** sign(v) * v^2, inverted: the driver's squared stick response (stick forward is -1). */
double SquareInput(double v) { return -std::copysign(v * v, v); }
}  // namespace

DriverControls::DriverControls() {
  // The translation deadband is applied in DriveRequest(), before the slew and anti-tip ramps:
  // here it would zero the ramp's first small steps, so the wheels would never start.
  m_request.WithDeadband(0_mps)
      .WithRotationalDeadband(units::radians_per_second_t{sc::kDeadband * sc::kMaxAngularRate})
      .WithDriveRequestType(ctre::phoenix6::swerve::DriveRequestType::Velocity);
  Sample();
}

bool DriverControls::Connected() const { return frc::DriverStation::IsJoystickConnected(kPort); }

void DriverControls::Sample() {
  auto& b = m_buttons;
  b.a.Update(m_hid.GetAButton());
  b.b.Update(m_hid.GetBButton());
  b.x.Update(m_hid.GetXButton());
  b.y.Update(m_hid.GetYButton());
  b.leftTrigger.Update(m_hid.GetLeftTriggerAxis() > 0.5);
  b.rightTrigger.Update(m_hid.GetRightTriggerAxis() > 0.5);
  b.leftBumper.Update(m_hid.GetLeftBumperButton());
  b.rightBumper.Update(m_hid.GetRightBumperButton());
  const int pov = m_hid.GetPOV();
  b.povUp.Update(pov == 0);
  b.povRight.Update(pov == 90);
  b.povDown.Update(pov == 180);
  b.povLeft.Update(pov == 270);
  b.leftStick.Update(m_hid.GetLeftStickButton());
  b.rightStick.Update(m_hid.GetRightStickButton());
  b.back.Update(m_hid.GetBackButton());
  b.start.Update(m_hid.GetStartButton());
}

Superstructure::OperatorInputs DriverControls::ArmInputs(bool score) const {
  const auto& b = m_buttons;
  return {.stationPressed = b.leftTrigger.Rose(),
          .stationReleased = b.leftTrigger.Fell(),
          .groundPressed = b.leftBumper.Rose(),
          .groundReleased = b.leftBumper.Fell(),
          .l1Pressed = b.a.Rose(),
          .l2Pressed = b.b.Rose(),
          .l3Pressed = b.x.Rose(),
          .l4Pressed = b.y.Rose(),
          .algaeHighPressed = b.povUp.Rose(),
          .algaeLowPressed = b.povDown.Rose(),
          .algaeGroundPressed = b.povLeft.Rose(),
          .processorPressed = b.povRight.Rose(),
          .bargePressed = b.leftStick.Rose(),
          .stowPressed = b.back.Rose(),
          .scoreHeld = score,
          .ejectHeld = b.rightStick.Get()};
}

ctre::phoenix6::swerve::requests::FieldCentric& DriverControls::DriveRequest(
    subsystems::Drivetrain& drive, double maxSpeed, bool red) {
  namespace au = sc::arm_up;
  // The acceleration limit falls with the speed limit, from all of it to kArmUpAccelFraction.
  const double accelFraction = 1.0 - (1.0 - maxSpeed / sc::kMaxSpeed) /
                                         (1.0 - au::kArmUpSpeedFraction) *
                                         (1.0 - au::kArmUpAccelFraction);
  const double maxStep = au::kMaxDriverAccel * accelFraction * 0.02;
  double vx = SquareInput(m_hid.GetLeftY()) * maxSpeed;
  double vy = SquareInput(m_hid.GetLeftX()) * maxSpeed;
  if (std::hypot(vx, vy) < sc::kDeadband * sc::kMaxSpeed) {
    vx = vy = 0;
  }
  const double dx = vx - m_lastVx, dy = vy - m_lastVy;
  const double step = std::hypot(dx, dy);
  const double scale = step > maxStep ? maxStep / step : 1.0;
  m_lastVx += dx * scale;
  m_lastVy += dy * scale;
  // Anti-tip works in the field frame; the operator's frame is flipped for red.
  const double sign = red ? -1.0 : 1.0;
  const auto limited = drive.LimitForTip(
      frc::ChassisSpeeds{units::meters_per_second_t{sign * m_lastVx},
                         units::meters_per_second_t{sign * m_lastVy}, 0_rad_per_s});
  m_lastVx = sign * limited.vx.value();
  m_lastVy = sign * limited.vy.value();
  m_maxSpeedLog.Set(maxSpeed);
  return m_request.WithVelocityX(units::meters_per_second_t{m_lastVx})
      .WithVelocityY(units::meters_per_second_t{m_lastVy})
      .WithRotationalRate(units::radians_per_second_t{-m_hid.GetRightX() * sc::kMaxAngularRate});
}
