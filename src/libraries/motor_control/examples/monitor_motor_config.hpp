#pragma once

#include <array>
#include <chrono>

#include <motor_control/motor_types.hpp>

namespace motor_control::examples {

inline constexpr std::array<MotorConfig, 4> kMotorTestConfigs{
    MotorConfig{1, 0x001, 0x005, std::chrono::milliseconds{20},
                std::chrono::milliseconds{20}},
    MotorConfig{2, 0x002, 0x006, std::chrono::milliseconds{20},
                std::chrono::milliseconds{20}},
    MotorConfig{3, 0x003, 0x007, std::chrono::milliseconds{20},
                std::chrono::milliseconds{20}},
    MotorConfig{4, 0x004, 0x008, std::chrono::milliseconds{20},
                std::chrono::milliseconds{20}}};

}  // namespace motor_control::examples
