// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#pragma once

#include <initializer_list>
#include <string_view>

#include <units/temperature.h>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/TalonFX.hpp>

namespace phoenix_util {

namespace hw = ctre::phoenix6::hardware;
namespace cfg = ctre::phoenix6::configs;

bool ReadAndVerifyConfiguration(hw::TalonFX& talon, const cfg::TalonFXConfiguration& config);

/** Applies a config, reads it back and verifies it, retrying up to {@code numTries} times. */
bool ApplyMotorConfigs(hw::TalonFX& motor, const cfg::TalonFXConfiguration& config, int numTries);
/**
 * Registers signals to be refreshed together once per loop by RefreshAll(), which is cheaper than
 * refreshing each signal on its own (one synchronized batch per CAN bus).
 */
void RegisterSignals(bool canivore,
                     std::initializer_list<ctre::phoenix6::BaseStatusSignal*> signals);

/** Refreshes every registered signal. Call once at the start of each robot loop. */
void RefreshAll();

/** Number of registered signals (diagnostics/tests). */
size_t RegisteredSignalCount();

/** Forgets every registered signal, watched device and config alert (tests). */
void ClearRegisteredSignals();

// ------------------------------------------------------------------ hardware health (dashboard)

/** A watched device counts as hot above this temperature, and cools down again below kCoolC. */
inline constexpr double kHotC = 70.0;
inline constexpr double kCoolC = 65.0;

/**
 * Shows a dashboard alert ("Alerts" on SmartDashboard / Elastic) while {@code device} has not been
 * heard from on its CAN bus for 0.5 s (Phoenix's IsConnected()). Only for information: nothing
 * about the robot's behaviour changes.
 */
void WatchDevice(ctre::phoenix6::hardware::ParentDevice& device, std::string_view name);

/**
 * Shows a warning while {@code temperature} (a signal registered with RegisterSignals, so it is
 * refreshed every loop) reads above kHotC.
 */
void WatchTemperature(const ctre::phoenix6::StatusSignal<units::celsius_t>& temperature,
                      std::string_view name);

/** Checks the watched devices. Call once per loop; the checks run at 5 Hz. */
void UpdateDeviceAlerts();

/** Watched devices that are currently reported disconnected / hot (diagnostics and tests). */
int DisconnectedDeviceCount();
int HotDeviceCount();
/** Devices whose configuration could not be applied and verified since boot. */
size_t ConfigFailureCount();

}  // namespace phoenix_util
