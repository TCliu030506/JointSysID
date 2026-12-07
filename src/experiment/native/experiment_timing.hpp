#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <thread>
#include <vector>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

namespace raitdog_parameter_identification {
using ExperimentClock = std::chrono::steady_clock;

inline double elapsedSeconds(ExperimentClock::time_point when, ExperimentClock::time_point start) {
  return std::chrono::duration<double>(when - start).count();
}

class ExperimentPacer {
 public:
  ExperimentPacer() {
#ifdef _WIN32
    PROCESS_POWER_THROTTLING_STATE policy{};
    policy.Version = PROCESS_POWER_THROTTLING_CURRENT_VERSION;
    policy.ControlMask = PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION;
    // Older Windows versions may not support this policy; the high-resolution timer still applies.
    SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, &policy, sizeof(policy));
    timer_ = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                   TIMER_MODIFY_STATE | SYNCHRONIZE);
    resolution_set_ = timeBeginPeriod(1) == TIMERR_NOERROR;
#endif
  }
  ~ExperimentPacer() {
#ifdef _WIN32
    if (timer_) CloseHandle(timer_);
    if (resolution_set_) timeEndPeriod(1);
#endif
  }
  ExperimentPacer(const ExperimentPacer&) = delete;
  ExperimentPacer& operator=(const ExperimentPacer&) = delete;

  bool ready() const noexcept {
#ifdef _WIN32
    return timer_ != nullptr;
#else
    return true;
#endif
  }

  bool waitNext(ExperimentClock::time_point& deadline, ExperimentClock::duration period) const {
    deadline += period;
    const auto now = ExperimentClock::now();
    if (deadline <= now) deadline += period * ((now - deadline) / period + 1);
#ifdef _WIN32
    if (!timer_) return false;
    using Ticks = std::chrono::duration<long long, std::ratio<1, 10000000>>;
    while (ExperimentClock::now() < deadline) {
      const auto ticks = std::chrono::ceil<Ticks>(deadline - ExperimentClock::now()).count();
      if (ticks <= 0) break;
      LARGE_INTEGER due{};
      due.QuadPart = -ticks;
      if (!SetWaitableTimer(timer_, &due, 0, nullptr, nullptr, FALSE) ||
          WaitForSingleObject(timer_, INFINITE) != WAIT_OBJECT_0) return false;
    }
#else
    std::this_thread::sleep_until(deadline);
#endif
    return true;
  }

 private:
#ifdef _WIN32
  HANDLE timer_{nullptr};
  bool resolution_set_{false};
#endif
};

template <std::size_t Columns, std::size_t PhaseColumn>
class SampleBuffer {
 public:
  explicit SampleBuffer(std::size_t capacity) { rows_.reserve(capacity); }
  bool append(const std::array<double, Columns>& row) {
    if (rows_.size() == rows_.capacity()) return false;
    rows_.push_back(row);
    return true;
  }
  bool save(std::ofstream& csv, const char* phase) const {
    for (const auto& row : rows_) {
      for (std::size_t i = 0; i < Columns; ++i) {
        if (i) csv << ',';
        if (i == PhaseColumn) csv << phase;
        else if (std::isfinite(row[i])) csv << row[i];
      }
      csv << '\n';
      if (!csv) return false;
    }
    csv.flush();
    return static_cast<bool>(csv);
  }

 private:
  std::vector<std::array<double, Columns>> rows_;
};
}  // namespace raitdog_parameter_identification
