#include <array>

#include "zero_position_motor_config.hpp"
#include "test_support.hpp"

int main() {
    const auto configs = motor_control::examples::zeroPositionMotorConfigs();
    CHECK(configs.size() == 4);
    for (std::size_t index = 0; index < configs.size(); ++index) {
        const auto node = static_cast<std::uint8_t>(index + 1);
        CHECK(configs[index].node == node);
        CHECK(configs[index].command_id == node);
        CHECK(configs[index].feedback_id == node + 4);
    }

    const auto command = motor_control::examples::zeroPositionCommand();
    CHECK(command.position_rad == 0.0);
    CHECK(command.velocity_rad_s == 0.0);
    CHECK(command.torque_nm == 0.0);
    CHECK(command.kp == 80.0);
    CHECK(command.kd == 0.0);
    return 0;
}
