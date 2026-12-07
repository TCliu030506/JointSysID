#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <motor_control/can_transport.hpp>

namespace motor_control {

class SocketCanTransport final : public ICanTransport {
public:
    SocketCanTransport();
    ~SocketCanTransport() override;

    SocketCanTransport(const SocketCanTransport&) = delete;
    SocketCanTransport& operator=(const SocketCanTransport&) = delete;

    CanIoStatus open(const CanConfig& config) override;
    CanIoStatus send(const CanFrame& frame) override;
    CanIoStatus receive(CanFrame& frame,
                        std::chrono::milliseconds timeout) override;
    void close() noexcept override;
    bool isOpen() const noexcept override;
    std::string lastError() const override;
    TransportStatistics statistics() const noexcept override;
    std::uint64_t receiveProgressTimestampNs() const noexcept override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

std::unique_ptr<ICanTransport> makeSocketCanTransport();

}  // namespace motor_control
