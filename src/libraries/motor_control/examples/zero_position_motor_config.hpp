#pragma once

#include <array>

#include <motor_control/motor_types.hpp>

namespace motor_control::examples {

inline std::array<MotorConfig, 4> zeroPositionMotorConfigs() {
    return {{
        MotorConfig{1, 0x001, 0x005},
        MotorConfig{2, 0x002, 0x006},
        MotorConfig{3, 0x003, 0x007},
        MotorConfig{4, 0x004, 0x008},
    }};
}

inline MotorCommand zeroPositionCommand() {
    return MotorCommand{0.0, 0.0, 0.0, 80.0, 0.0};
}

}  // namespace motor_control::examples
