// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "Robot.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>

#include <frc/DriverStation.h>
#include <frc/Filesystem.h>
#include <frc/RobotBase.h>
#include <frc/RobotController.h>
#include <ctre/phoenix6/SignalLogger.hpp>

#include "logging/LoggedTracer.h"
#include "sim/PhysicsWorld.h"
#include "utils/PhoenixUtil.h"

using ctre::phoenix6::SignalLogger;

namespace {
const char* MatchTypeName(frc::DriverStation::MatchType type) {
  switch (type) {
    case frc::DriverStation::MatchType::kPractice:
      return "Practice";
    case frc::DriverStation::MatchType::kQualification:
      return "Qualification";
    case frc::DriverStation::MatchType::kElimination:
      return "Elimination";
    case frc::DriverStation::MatchType::kNone:
    default:
      return "None";
  }
}
}  // namespace

void Robot::ConfigureLogging() {
  std::string dir;
  if (frc::RobotBase::IsReal()) {
    // The USB stick (FAT32) if one is plugged in, else the roboRIO's own storage.
    std::error_code ec;
    dir = std::filesystem::exists("/U", ec) ? "/U/wpilogs" : "/home/lvuser/wpilogs";
  } else if (const char* env = std::getenv("ROBOT_LOG_DIR")) {
    // Empty or "none": NetworkTables only (unit tests; Windows has no empty variables).
    dir = std::string_view{env} == "none" ? "" : env;
  } else {
    dir = "logs";
  }
  logging::Logger::Start(dir);
}

Robot::Robot() {
  // Phoenix's hoot log (every CTRE signal, for Tuner X replay) on the robot, from boot, in practice
  // too; at an event DriverStationConnected() adds the match details.
  SignalLogger::EnableAutoLogging(false);
  if (frc::RobotBase::IsReal()) {
    SignalLogger::Start();
  }
  frc::RobotController::SetBrownoutVoltage(4.75_V);
  ConfigureLogging();
  // Log entries are created after logging starts, so they reach the file too.
  m_logs = std::make_unique<Logs>();
  m_container = std::make_unique<RobotContainer>();
}

Robot::~Robot() = default;

void Robot::RobotPeriodic() {
  const int64_t startUs = static_cast<int64_t>(frc::RobotController::GetFPGATime());
  if (m_lastLoopStartUs != 0) {
    m_logs->loopPeriod.Set(static_cast<double>(startUs - m_lastLoopStartUs) / 1000.0);
  }
  m_lastLoopStartUs = startUs;

  logging::Logger::Periodic();
  if (!m_buildLogged) {
    // So every log says which code it ran (Mayhem: Robot → On the robot now, and feedback anchors).
    m_buildLogged = true;
    std::ifstream stamp{frc::filesystem::GetDeployDirectory() + "/mayhem-build.json"};
    std::stringstream text;
    text << stamp.rdbuf();
    m_logs->build.Set(stamp ? text.str() : std::string{"{}"});
  }
  logging::LoggedTracer::Reset();
  m_container->BeginLoop();
  phoenix_util::RefreshAll();
  phoenix_util::UpdateDeviceAlerts();
  logging::LoggedTracer::Record("Phoenix Refresh");
  // Inputs, buttons, autonomous, drive, then the superstructure's state machines and outputs.
  m_container->Periodic();

  RobotAlerts::Inputs alertInputs;
  alertInputs.batteryVolts = frc::RobotController::GetBatteryVoltage().value();
  alertInputs.brownedOut = frc::RobotController::IsBrownedOut();
  m_logs->battery.Set(alertInputs.batteryVolts);
  m_logs->brownout.Set(alertInputs.brownedOut);
  if (++m_canStatusCounter >= 10) {  // CAN status is a HAL call; 5 Hz is plenty
    m_canStatusCounter = 0;
    alertInputs.canUtilization = frc::RobotController::GetCANStatus().percentBusUtilization;
    m_logs->canUtilization.Set(*alertInputs.canUtilization);
  }
  alertInputs.disabled = frc::DriverStation::IsDisabled();
  alertInputs.loopTimeMs = m_lastLoopTimeMs;
  alertInputs.driverControllerConnected = m_container->DriverConnected();
  alertInputs.autoSelected = m_container->GetAutoChooser().Selected() != AutoChooser::kNoneName;
  m_alerts.Update(alertInputs);

  DriverDashboard::Inputs dash;
  dash.autoSelected = alertInputs.autoSelected;
  dash.autoAtStartPose = m_container->IsAtAutoStartPose();
  dash.batteryOk = !m_alerts.LowBattery();
  dash.controllerConnected = !m_alerts.DriverControllerDisconnected();
  dash.noBrownout = !m_alerts.BrownedOut();
  dash.canOk = !m_alerts.HighCanUtilization();
  dash.devicesConnected =
      phoenix_util::DisconnectedDeviceCount() == 0 && phoenix_util::ConfigFailureCount() == 0;
  dash.devicesCool = phoenix_util::HotDeviceCount() == 0;
  dash.camerasConnected = m_container->GetVision().AllCamerasConnected();
  const auto& ss = m_container->GetSuperstructure();
  dash.readyToScore = ss.ReadyToScore();
  dash.state = std::string{ss.GoalName()} + " · " + std::string{ss.ArmPhaseName()} + " · " +
               std::string{ss.RollersName()} + (ss.HasCoral() ? " · coral" : "") +
               (ss.HasAlgae() ? " · algae" : "");
  dash.batteryVolts = alertInputs.batteryVolts;
  dash.matchTimeSeconds = frc::DriverStation::GetMatchTime().value();
  m_dashboard.Update(dash);

  m_lastLoopTimeMs = static_cast<double>(frc::RobotController::GetFPGATime() - startUs) / 1000.0;
  m_logs->loopTime.Set(m_lastLoopTimeMs);
}

void Robot::DriverStationConnected() {
  if (frc::DriverStation::IsFMSAttached()) {
    SignalLogger::WriteString("MatchStatus", "MatchNotStarted");
    SignalLogger::WriteString("MatchType", MatchTypeName(frc::DriverStation::GetMatchType()));
    SignalLogger::WriteString("MatchNumber", std::to_string(frc::DriverStation::GetMatchNumber()));
    SignalLogger::WriteString("EventName", frc::DriverStation::GetEventName());
    SignalLogger::WriteString("ReplayNum", std::to_string(frc::DriverStation::GetReplayNumber()));
  }
}

void Robot::AutonomousInit() {
  // RobotContainer starts the selected routine when it sees autonomous enabled.
  SignalLogger::WriteString("MatchStatus", "Auto");
}

void Robot::AutonomousExit() { SignalLogger::WriteString("MatchStatus", "AutoEnded"); }

void Robot::TeleopInit() { SignalLogger::WriteString("MatchStatus", "Teleop"); }

void Robot::TeleopExit() { SignalLogger::WriteString("MatchStatus", "TeleopEnded"); }

void Robot::TestInit() {
  // Start test mode from a clean slate: no request carried over.
  m_container->GetSuperstructure().StopAll();
}

void Robot::SimulationPeriodic() {
  // 20 ms of physics (drivetrain, arm, rollers, battery, field, coral and algae) on simulated
  // time, driven by the controls the robot code just sent its motors.
  sim::PhysicsWorld::Get().Step(GetPeriod().value());
}
