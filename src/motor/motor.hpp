#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <motor_control/motor_bus.hpp>

namespace jointsysid {

struct MotorConnection {
  std::string backend;
  std::string interface_name{"can0"};
  int channel{0};
  int bitrate{1000000};
  std::uint8_t node{2};
  std::uint32_t command_id{2};
  std::uint32_t feedback_id{6};
  std::chrono::milliseconds feedback_timeout{50};
  std::chrono::milliseconds transmit_period{2};
  bool feedback_continuity_enabled{true};
  motor_control::CanTimingSink timing_sink;
};

class IMotor {
 public:
  virtual ~IMotor() = default;
  virtual bool connect() = 0;
  virtual bool enable() = 0;
  virtual bool sendMitCommand(const motor_control::MotorCommand& command) = 0;
  virtual std::optional<motor_control::MotorState> readState() const = 0;
  virtual bool disable() = 0;
  virtual void close() noexcept = 0;
  virtual motor_control::MotorBusHealth health() const noexcept = 0;
  virtual motor_control::MotorBusStatistics statistics() const noexcept = 0;
  virtual std::string lastError() const = 0;
};

std::unique_ptr<IMotor> makeJmcuMotor(MotorConnection config);
std::pair<std::unique_ptr<IMotor>, std::unique_ptr<IMotor>> makeJmcuMotorPair(
    MotorConnection first, MotorConnection second);
std::chrono::milliseconds commandTimeout(std::chrono::milliseconds transmit_period);
motor_control::MotorConfig makeMotorConfig(const MotorConnection& config);
motor_control::CanConfig makeCanConfig(const MotorConnection& config);

}  // namespace jointsysid
