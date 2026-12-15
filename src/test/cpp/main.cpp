// Copyright (c) 2025 FRC 3256
// https://github.com/Team3256
//
// Use of this source code is governed by a
// license that can be found in the LICENSE file at
// the root directory of this project.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include <gtest/gtest.h>
#include <hal/HALBase.h>

#include "TestUtil.h"
#include "logging/Logger.h"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

int main(int argc, char** argv) {
#ifdef _WIN32
  // Phoenix's simulated devices answer on their own threads, and each test robot waits on them
  // (configs, signal rates, positions; about 10 ms of simulated CAN timing each). With the CPU
  // busy (a build, another test run), those threads wait their turn and the tests slow down
  // several-fold; above normal priority they get it first (measured: 25-30% faster under a
  // 16-process load). Windows only; the behavior is the same.
  SetPriorityClass(GetCurrentProcess(), ABOVE_NORMAL_PRIORITY_CLASS);
#endif
  HAL_Initialize(500, 0);
  // Tests don't write log files unless asked to ("none": Windows has no empty variables).
  test_util::SetEnv("ROBOT_LOG_DIR", "none", false);
  ::testing::InitGoogleTest(&argc, argv);
  int ret = RUN_ALL_TESTS();
  // WPILib's DataLogManager thread outlives HAL's static data at exit and aborts on a destroyed
  // mutex (exit code 134). Close the log file ourselves (the writer thread does it, so give it a
  // moment), then leave without running static destructors.
  if (auto* log = logging::Logger::GetLog()) {
    log->Flush();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    log->Stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::fflush(nullptr);
  std::_Exit(ret);
}
