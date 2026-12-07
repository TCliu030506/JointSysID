#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <motor_control/can_frame.hpp>

namespace motor_control {

struct TransportStatistics {
    std::uint64_t malformed_receive_frames{0};
    std::uint64_t dropped_receive_frames{0};
    std::uint64_t receive_timestamp_errors{0};
};

class ICanTransport {
public:
    virtual ~ICanTransport() = default;

    virtual CanIoStatus open(const CanConfig& config) = 0;
    virtual CanIoStatus send(const CanFrame& frame) = 0;
    virtual CanIoStatus receive(CanFrame& frame,
                                std::chrono::milliseconds timeout) = 0;
    virtual void close() noexcept = 0;
    virtual bool isOpen() const noexcept = 0;
    virtual std::string lastError() const = 0;
    virtual TransportStatistics statistics() const noexcept { return {}; }
    virtual std::uint64_t receiveProgressTimestampNs() const noexcept { return 0; }
};

}  // namespace motor_control
