// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include "utils/PhoenixUtil.h"

#include <memory>
#include <vector>

#include <frc/Alert.h>
#include <frc/Errors.h>

namespace phoenix_util {

namespace {
struct WatchedDevice {
  ctre::phoenix6::hardware::ParentDevice* device;
  frc::Alert alert;
  bool disconnected = false;
};
struct WatchedTemperature {
  const ctre::phoenix6::StatusSignal<units::celsius_t>* signal;
  frc::Alert alert;
  bool hot = false;
};

std::vector<ctre::phoenix6::BaseStatusSignal*> g_signals;
// frc::Alert is not movable, so each lives behind its own pointer.
std::vector<std::unique_ptr<WatchedDevice>> g_devices;
std::vector<std::unique_ptr<WatchedTemperature>> g_temperatures;
std::vector<std::unique_ptr<frc::Alert>> g_configAlerts;
int g_alertLoop = 0;
constexpr int kAlertPeriodLoops = 10;  // 5 Hz
}  // namespace

void ReportConfigFailure(ctre::phoenix6::hardware::ParentDevice& device, std::string_view name,
                         ctre::phoenix::StatusCode code) {
  const std::string text = std::string{name} + " [" + std::to_string(device.GetDeviceID()) +
                           "] config failed (" + code.GetName() + "); check it in Tuner X.";
  FRC_ReportError(frc::err::Error, "{}", text);
  g_configAlerts.push_back(std::make_unique<frc::Alert>(text, frc::Alert::AlertType::kError));
  g_configAlerts.back()->Set(true);
}

void RegisterSignals(units::hertz_t rate,
                     std::initializer_list<ctre::phoenix6::BaseStatusSignal*> signals) {
  const std::vector<ctre::phoenix6::BaseStatusSignal*> list{signals};
  ctre::phoenix6::BaseStatusSignal::SetUpdateFrequencyForAll(rate, list);
  g_signals.insert(g_signals.end(), list.begin(), list.end());
}

void RefreshAll() {
  if (!g_signals.empty()) {
    ctre::phoenix6::BaseStatusSignal::RefreshAll(g_signals);
  }
}

std::size_t RegisteredSignalCount() { return g_signals.size(); }

void ClearRegisteredSignals() {
  g_signals.clear();
  g_devices.clear();
  g_temperatures.clear();
  g_configAlerts.clear();
  g_alertLoop = 0;
}

void WatchDevice(ctre::phoenix6::hardware::ParentDevice& device, std::string name) {
  g_devices.push_back(std::make_unique<WatchedDevice>(WatchedDevice{
      &device, frc::Alert{name + " [" + std::to_string(device.GetDeviceID()) + "] is disconnected.",
                          frc::Alert::AlertType::kError}}));
}

void WatchTemperature(ctre::phoenix6::StatusSignal<units::celsius_t>& temperature,
                      std::string name) {
  RegisterSignals(4_Hz, {&temperature});
  g_temperatures.push_back(std::make_unique<WatchedTemperature>(WatchedTemperature{
      &temperature, frc::Alert{name + " is over " + std::to_string(static_cast<int>(kHotC)) + " C.",
                               frc::Alert::AlertType::kWarning}}));
}

void UpdateDeviceAlerts() {
  if (++g_alertLoop < kAlertPeriodLoops) {
    return;
  }
  g_alertLoop = 0;
  for (auto& d : g_devices) {
    d->disconnected = !d->device->IsConnected();
    d->alert.Set(d->disconnected);
  }
  for (auto& t : g_temperatures) {
    if (!t->signal->GetStatus().IsOK()) {
      continue;  // a device that is not talking has no reading (its disconnect alert is up)
    }
    const double c = t->signal->GetValueAsDouble();
    t->hot = t->hot ? c > kCoolC : c > kHotC;
    t->alert.Set(t->hot);
  }
}

int DisconnectedDeviceCount() {
  int n = 0;
  for (const auto& d : g_devices) {
    n += d->disconnected ? 1 : 0;
  }
  return n;
}

int HotDeviceCount() {
  int n = 0;
  for (const auto& t : g_temperatures) {
    n += t->hot ? 1 : 0;
  }
  return n;
}

std::size_t ConfigFailureCount() { return g_configAlerts.size(); }

}  // namespace phoenix_util
