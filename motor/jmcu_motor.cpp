#include "motor.hpp"
#include "channel_lock.hpp"

#include <algorithm>
#include <utility>
#include <motor_control/transport_factory.hpp>

namespace jointsysid {

motor_control::MotorConfig makeMotorConfig(const MotorConnection& config) {
  motor_control::MotorConfig motor;
  motor.node = config.node;
  motor.command_id = config.command_id;
  motor.feedback_id = config.feedback_id;
  motor.feedback_timeout = config.feedback_timeout;
  motor.command_timeout = std::max(std::chrono::milliseconds(20),
                                   config.transmit_period * 4);
  motor.disable_on_feedback_timeout = true;
  motor.feedback_continuity_enabled = config.feedback_continuity_enabled;
  return motor;
}

motor_control::CanConfig makeCanConfig(const MotorConnection& config) {
  motor_control::CanConfig can;
  can.channel = config.channel;
  can.interface_name = config.interface_name;
  can.bitrate = config.bitrate;
  can.transmit_period = config.transmit_period;
  return can;
}

namespace {

class JmcuMotor final : public IMotor {
 public:
  explicit JmcuMotor(MotorConnection config) : config_(std::move(config)) {}
  ~JmcuMotor() override { close(); }

  bool connect() override {
    if (bus_) {
      error_ = "motor is already connected";
      return false;
    }
    std::string backend = config_.backend;
    if (backend.empty()) {
#ifdef _WIN32
      backend = "kvaser";
#else
      backend = "socketcan";
#endif
    }
    const std::string channel = backend == "kvaser"
        ? std::to_string(config_.channel) : config_.interface_name;
    if (!lock_.acquire(backend, channel, error_)) return false;

    std::unique_ptr<motor_control::ICanTransport> transport;
#ifdef JOINTSYSID_SOCKETCAN
    if (backend == "socketcan") transport = motor_control::makeSocketCanTransport();
#endif
#ifdef JOINTSYSID_KVASER
    if (backend == "kvaser") transport = motor_control::makeKvaserTransport();
#endif
    if (!transport) {
      error_ = "unsupported CAN backend: " + backend;
      lock_.release();
      return false;
    }
    auto bus = std::make_unique<motor_control::MotorBus>(std::move(transport));
    const auto motor = makeMotorConfig(config_);
    if (!bus->addMotor(motor)) {
      error_ = "failed to register motor";
      lock_.release();
      return false;
    }
    const auto can = makeCanConfig(config_);
    if (bus->open(can) != motor_control::CanIoStatus::ok) {
      error_ = bus->lastError();
      bus->close();
      lock_.release();
      return false;
    }
    bus_ = std::move(bus);
    return true;
  }

  bool enable() override { return bus_ && bus_->enable(config_.node); }
  bool sendMitCommand(const motor_control::MotorCommand& command) override {
    return bus_ && bus_->setCommand(config_.node, command);
  }
  std::optional<motor_control::MotorState> readState() const override {
    return bus_ ? bus_->getState(config_.node) : std::nullopt;
  }
  bool disable() override { return bus_ && bus_->disable(config_.node); }
  void close() noexcept override {
    if (bus_) {
      last_statistics_ = bus_->statistics();
      bus_->close();
      last_statistics_ = bus_->statistics();
      bus_.reset();
    }
    lock_.release();
  }
  motor_control::MotorBusHealth health() const noexcept override {
    return bus_ ? bus_->health() : motor_control::MotorBusHealth{};
  }
  motor_control::MotorBusStatistics statistics() const noexcept override {
    return bus_ ? bus_->statistics() : last_statistics_;
  }
  std::string lastError() const override { return bus_ ? bus_->lastError() : error_; }

 private:
  MotorConnection config_;
  ChannelLock lock_;
  std::unique_ptr<motor_control::MotorBus> bus_;
  motor_control::MotorBusStatistics last_statistics_{};
  std::string error_;
};

}  // namespace

std::unique_ptr<IMotor> makeJmcuMotor(MotorConnection config) {
  return std::make_unique<JmcuMotor>(std::move(config));
}

}  // namespace jointsysid
