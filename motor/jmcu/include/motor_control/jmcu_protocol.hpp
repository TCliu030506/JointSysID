#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include <motor_control/can_frame.hpp>
#include <motor_control/motor_types.hpp>

namespace motor_control {

struct RawCommandFields {
    std::uint16_t position{0};
    std::uint16_t speed{0};
    std::uint16_t kp{0};
    std::uint16_t kd{0};
    std::uint16_t torque{0};
    bool enable{false};
    bool set_zero{false};
};

struct RawFeedbackFields {
    std::uint16_t angle{0};
    std::uint16_t speed{0};
    std::uint16_t torque{0};
    std::uint8_t actual_state{0};
    std::uint8_t error_code{0};
    std::uint8_t error_rank{0};
    std::uint8_t motor_temperature{0};
    std::uint8_t mos_temperature{0};
};

class JmcuProtocol {
public:
    static std::array<std::uint8_t, 8> packRaw(const RawCommandFields& fields);
    static RawCommandFields unpackCommand(const std::array<std::uint8_t, 8>& data);
    static RawFeedbackFields unpackRaw(const std::array<std::uint8_t, 8>& data);

    static std::optional<CanFrame> encodeCommand(std::uint32_t command_id,
                                                  const MotorCommand& command,
                                                  bool enabled);
    static std::optional<MotorState> decodeFeedback(const CanFrame& frame);
    static CanFrame makeSafeDisabledFrame(std::uint32_t command_id);
};

}  // namespace motor_control

