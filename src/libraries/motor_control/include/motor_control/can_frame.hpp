#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

namespace motor_control {

struct CanFrame {
    std::uint32_t id{0};
    std::uint8_t dlc{0};
    std::array<std::uint8_t, 8> data{};
    bool extended{false};
    bool remote{false};
    std::uint64_t receive_timestamp_ns{0};
    bool receive_timestamp_valid{false};
};

struct CanConfig {
    int channel{0};
    std::string interface_name{"can0"};
  int bitrate{1'000'000};
  std::chrono::milliseconds transmit_period{2};
  bool send_retry_enabled{true};
  std::uint32_t send_retry_count{10U};
  std::chrono::milliseconds send_retry_delay{1};
  bool log_io{false};
};

enum class CanIoStatus {
    ok,
    timeout,
    closed,
    error,
};

}  // namespace motor_control
