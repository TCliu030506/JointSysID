#pragma once

#include <memory>

#include <motor_control/can_transport.hpp>

namespace motor_control {

// Link with MOTOR_CONTROL_ENABLE_KVASER=ON on Windows.
std::unique_ptr<ICanTransport> makeKvaserTransport();

// Link with MOTOR_CONTROL_ENABLE_SOCKETCAN=ON on Linux.
std::unique_ptr<ICanTransport> makeSocketCanTransport();

}  // namespace motor_control
