#include "motor.hpp"
#include "channel_lock.hpp"

#include <algorithm>
#include <utility>
#include <motor_control/transport_factory.hpp>

namespace jointsysid {

std::chrono::milliseconds commandTimeout(std::chrono::milliseconds transmit_period) {
  return std::max(std::chrono::milliseconds(20), transmit_period * 4);
}

motor_control::MotorConfig makeMotorConfig(const MotorConnection& config) {
  motor_control::MotorConfig motor;
  motor.node = config.node;
  motor.command_id = config.command_id;
  motor.feedback_id = config.feedback_id;
  motor.feedback_timeout = config.feedback_timeout;
  motor.command_timeout = commandTimeout(config.transmit_period);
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
  can.timing_sink = config.timing_sink;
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

// Both handles share one transport, one channel lock and one bus worker.
struct SharedPairBus {
  MotorConnection first;
  MotorConnection second;
  ChannelLock lock;
  std::unique_ptr<motor_control::MotorBus> bus;
  std::string error;
  unsigned connected{0};
  motor_control::MotorBusStatistics last_statistics{};

  bool open() {
    if (bus) return true;
    std::string backend = first.backend;
    if (backend.empty()) {
#ifdef _WIN32
      backend = "kvaser";
#else
      backend = "socketcan";
#endif
    }
    const std::string channel = backend == "kvaser" ? std::to_string(first.channel) : first.interface_name;
    if (!lock.acquire(backend, channel, error)) return false;
    std::unique_ptr<motor_control::ICanTransport> transport;
#ifdef JOINTSYSID_SOCKETCAN
    if (backend == "socketcan") transport = motor_control::makeSocketCanTransport();
#endif
#ifdef JOINTSYSID_KVASER
    if (backend == "kvaser") transport = motor_control::makeKvaserTransport();
#endif
    if (!transport) { error = "unsupported CAN backend: " + backend; lock.release(); return false; }
    auto candidate = std::make_unique<motor_control::MotorBus>(std::move(transport));
    if (!candidate->addMotor(makeMotorConfig(first)) || !candidate->addMotor(makeMotorConfig(second))) {
      error = "failed to register both motors; check node and CAN IDs";
      lock.release();
      return false;
    }
    if (candidate->open(makeCanConfig(first)) != motor_control::CanIoStatus::ok) {
      error = candidate->lastError();
      candidate->close();
      lock.release();
      return false;
    }
    bus = std::move(candidate);
    return true;
  }
};

class SharedJmcuMotor final : public IMotor {
 public:
  SharedJmcuMotor(std::shared_ptr<SharedPairBus> pair, std::uint8_t node)
      : pair_(std::move(pair)), node_(node) {}
  ~SharedJmcuMotor() override { close(); }
  bool connect() override {
    if (connected_ || !pair_->open()) return false;
    connected_ = true;
    ++pair_->connected;
    return true;
  }
  bool enable() override { return connected_ && pair_->bus->enable(node_); }
  bool sendMitCommand(const motor_control::MotorCommand& command) override {
    return connected_ && pair_->bus->setCommand(node_, command);
  }
  std::optional<motor_control::MotorState> readState() const override {
    return connected_ ? pair_->bus->getState(node_) : std::nullopt;
  }
  bool disable() override { return connected_ && pair_->bus->disable(node_); }
  void close() noexcept override {
    if (!connected_) return;
    connected_ = false;
    if (--pair_->connected == 0) {
      pair_->bus->close();
      pair_->last_statistics = pair_->bus->statistics();
      pair_->bus.reset();
      pair_->lock.release();
    }
  }
  motor_control::MotorBusHealth health() const noexcept override {
    return connected_ ? pair_->bus->health() : motor_control::MotorBusHealth{};
  }
  motor_control::MotorBusStatistics statistics() const noexcept override {
    return pair_->bus ? pair_->bus->statistics() : pair_->last_statistics;
  }
  std::string lastError() const override { return pair_->bus ? pair_->bus->lastError() : pair_->error; }
 private:
  std::shared_ptr<SharedPairBus> pair_;
  std::uint8_t node_;
  bool connected_{false};
};

}  // namespace

std::unique_ptr<IMotor> makeJmcuMotor(MotorConnection config) {
  return std::make_unique<JmcuMotor>(std::move(config));
}

std::pair<std::unique_ptr<IMotor>, std::unique_ptr<IMotor>> makeJmcuMotorPair(
    MotorConnection first, MotorConnection second) {
  auto pair = std::make_shared<SharedPairBus>();
  pair->first = std::move(first);
  pair->second = std::move(second);
  return {std::make_unique<SharedJmcuMotor>(pair, pair->first.node),
          std::make_unique<SharedJmcuMotor>(pair, pair->second.node)};
}

}  // namespace jointsysid
