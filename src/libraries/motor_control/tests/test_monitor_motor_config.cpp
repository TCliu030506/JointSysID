#include "monitor_motor_config.hpp"

#include <array>
#include <cstdint>

int main() {
  using motor_control::examples::kMotorTestConfigs;
  constexpr std::array<std::uint8_t, 4> expected_nodes{1, 2, 3, 4};
  constexpr std::array<std::uint32_t, 4> expected_commands{0x001, 0x002,
                                                            0x003, 0x004};
  constexpr std::array<std::uint32_t, 4> expected_feedback{0x005, 0x006,
                                                             0x007, 0x008};

  for (std::size_t index = 0; index < kMotorTestConfigs.size(); ++index) {
    if (kMotorTestConfigs[index].node != expected_nodes[index] ||
        kMotorTestConfigs[index].command_id != expected_commands[index] ||
        kMotorTestConfigs[index].feedback_id != expected_feedback[index]) {
      return 1;
    }
  }
  return 0;
}
