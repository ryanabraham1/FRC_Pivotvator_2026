// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <memory>

#include <frc/TimedRobot.h>

#include "RobotContainer.h"
#include "logging/Logger.h"
#include "utils/DriverDashboard.h"
#include "utils/RobotAlerts.h"

class Robot : public frc::TimedRobot {
 public:
  Robot();
  ~Robot() override;

  /** The whole loop (RobotContainer::Periodic), then the dashboard and alerts. */
  void RobotPeriodic() override;
  void DriverStationConnected() override;
  void AutonomousInit() override;
  void AutonomousExit() override;
  void TeleopInit() override;
  void TeleopExit() override;
  void TestInit() override;
  // Empty: the loop runs from RobotPeriodic(). (Overridden so WPILib does not print "Override
  // me!".)
  void DisabledPeriodic() override {}
  void AutonomousPeriodic() override {}
  void TeleopPeriodic() override {}
  void TestPeriodic() override {}
  /** 20 ms of physics on simulated time, from what the robot code just told its motors. */
  void SimulationPeriodic() override;

  RobotContainer& Container() { return *m_container; }
  const RobotAlerts& Alerts() const { return m_alerts; }

  /** Starts logging the way the robot does (file + NT); call before anything creates log entries.
   */
  static void ConfigureLogging();

 private:
  struct Logs {
    logging::Output<double> loopTime{"LoopTimeMS"};
    logging::Output<double> loopPeriod{"LoopPeriodMS"};
    logging::Output<double> battery{"SystemStats/BatteryVoltage"};
    logging::Output<bool> brownout{"SystemStats/BrownedOut"};
    logging::Output<double> canUtilization{"SystemStats/CANBus/Utilization"};
    /** What was deployed (deploy/mayhem-build.json, written by the build), logged once per run. */
    logging::Output<std::string> build{"Mayhem/Build"};
  };
  std::unique_ptr<Logs> m_logs;
  std::unique_ptr<RobotContainer> m_container;
  bool m_buildLogged = false;
  RobotAlerts m_alerts;
  DriverDashboard m_dashboard;
  int64_t m_lastLoopStartUs = 0;
  double m_lastLoopTimeMs = 0.0;
  int m_canStatusCounter = 0;
};
