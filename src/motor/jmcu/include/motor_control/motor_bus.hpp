#pragma once

#include <atomic>
#include <condition_variable>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <motor_control/can_transport.hpp>
#include <motor_control/motor_session.hpp>
#include <motor_control/motor_types.hpp>

namespace motor_control {

struct MotorBusStatistics {
    std::uint64_t transmitted_frames{0};
    std::uint64_t received_frames{0};
    std::uint64_t accepted_feedback{0};
    std::uint64_t discontinuous_feedback{0};
    std::uint64_t rejected_position_samples{0};
    std::uint64_t verified_feedback_gaps{0};
    std::uint64_t unknown_frames{0};
    std::uint64_t malformed_frames{0};
    std::uint64_t transport_errors{0};
    std::uint64_t worker_exceptions{0};
    std::uint64_t dropped_frames{0};
    std::uint64_t receive_timestamp_errors{0};
};

struct MotorBusHealth {
    bool running{false};
    bool transport_open{false};
    MotorBusStatistics statistics{};
};

class MotorBus {
public:
    using CanTransmitObserver = std::function<void(
        const std::string&, const CanFrame&, CanIoStatus,
        std::chrono::steady_clock::time_point)>;

    struct CommandUpdate {
        std::uint8_t node{0};
        MotorCommand command{};
    };
    struct StateSnapshotEntry {
        std::uint8_t node{0};
        MotorState state{};
    };
    explicit MotorBus(std::unique_ptr<ICanTransport> transport);
    ~MotorBus();

    MotorBus(const MotorBus&) = delete;
    MotorBus& operator=(const MotorBus&) = delete;

    bool addMotor(const MotorConfig& config);
    CanIoStatus open(const CanConfig& config);
    void close() noexcept;

    bool setCommand(std::uint8_t node, const MotorCommand& command);
    bool setCommands(const std::vector<CommandUpdate>& commands);
    bool enable(std::uint8_t node);
    bool disable(std::uint8_t node);
    void disableAll();
    void setTransmitPayloadOverride(
        std::optional<std::array<std::uint8_t, 8>> payload);
    void setTransmitObserver(CanTransmitObserver observer);
    std::optional<MotorState> getState(std::uint8_t node) const;
    std::vector<StateSnapshotEntry> stateSnapshot() const;
    std::string lastError() const;
    MotorBusStatistics statistics() const noexcept;
    MotorBusHealth health() const noexcept;

private:
    using Clock = std::chrono::steady_clock;

    void transmitLoop();
    void receiveLoop();
    void setLastError(const std::string& message);
    void setRuntimeError(const std::string& message);
    void observeTransmit(const CanFrame& frame, CanIoStatus status,
                         std::chrono::steady_clock::time_point sent_at) noexcept;

    std::unique_ptr<ICanTransport> transport_;
    mutable std::mutex lifecycle_mutex_;
    mutable std::mutex session_mutex_;
    mutable std::mutex error_mutex_;
    std::mutex transmit_wait_mutex_;
    std::condition_variable transmit_wait_;
    MotorSession session_;
    std::optional<std::array<std::uint8_t, 8>> transmit_payload_override_;
    CanTransmitObserver transmit_observer_;
    std::string interface_name_;
    std::atomic<bool> running_{false};
    std::thread transmit_thread_;
    std::thread receive_thread_;
    std::string last_error_;
    std::atomic<std::uint64_t> transmitted_frames_{0};
    std::atomic<std::uint64_t> received_frames_{0};
    std::atomic<std::uint64_t> accepted_feedback_{0};
    std::atomic<std::uint64_t> discontinuous_feedback_{0};
    std::atomic<std::uint64_t> unknown_frames_{0};
    std::atomic<std::uint64_t> malformed_frames_{0};
    std::atomic<std::uint64_t> transport_errors_{0};
    std::atomic<std::uint64_t> worker_exceptions_{0};
    std::chrono::milliseconds transmit_period_{2};
};

}  // namespace motor_control
