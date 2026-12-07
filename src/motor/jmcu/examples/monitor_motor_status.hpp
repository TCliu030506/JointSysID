#pragma once

#include <motor_control/motor_bus.hpp>

namespace motor_control::examples {

inline bool shouldStopMonitoring(const MotorBusHealth& health) noexcept {
    return !health.running || !health.transport_open;
}

}  // namespace motor_control::examples
