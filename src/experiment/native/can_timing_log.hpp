#pragma once
#include "experiment_timing.hpp"
#include <motor_control/can_frame.hpp>
#include <filesystem>

namespace raitdog_parameter_identification {
class CanTimingLog {
 public:
  bool open(const std::filesystem::path& path, std::size_t capacity) {
    file_.open(path);
    events_.reserve(capacity);
    file_ << "event,host_begin_s,host_end_s,adapter_ticks,adapter_tick_us,can_id,dlc,flags,status,payload_hex\n";
    file_.flush();
    return static_cast<bool>(file_);
  }

  // A single Kvaser worker invokes this callback. Save only after closing the bus.
  void append(const motor_control::CanTimingEvent& event) noexcept {
    if (events_.size() == events_.capacity()) { overflow_ = true; return; }
    events_.push_back(event);
  }

  bool save(ExperimentClock::time_point start) {
    if (!file_.is_open()) return true;
    using Kind = motor_control::CanTimingKind;
    file_ << std::fixed << std::setprecision(9);
    for (const auto& event : events_) {
      const auto label = event.kind == Kind::driver_write ? "driver_write" :
          event.kind == Kind::tx_ack ? "tx_ack" : event.kind == Kind::receive ? "rx" : "rx_error";
      file_ << label << ',' << elapsedSeconds(event.host_begin, start) << ','
            << elapsedSeconds(event.host_end, start) << ',';
      if (event.tick_us) file_ << event.adapter_ticks << ',' << event.tick_us;
      else file_ << ',';
      file_ << ',' << event.id << ',' << event.dlc << ',' << event.flags << ',' << event.status
            << ',' << std::hex << std::setfill('0');
      for (unsigned i = 0; i < event.dlc && i < event.payload.size(); ++i)
        file_ << std::setw(2) << static_cast<unsigned>(event.payload[i]);
      file_ << std::dec << '\n';
    }
    file_.close();
    return !overflow_ && static_cast<bool>(file_);
  }

 private:
  std::ofstream file_;
  std::vector<motor_control::CanTimingEvent> events_;
  bool overflow_{false};
};
}  // namespace raitdog_parameter_identification
