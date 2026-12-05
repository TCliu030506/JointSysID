#include <motor_control/jmcu_protocol.hpp>

#include <cmath>
#include <limits>

namespace motor_control {
namespace {

constexpr std::uint16_t kPositionRawMax = 0x3FFF;
constexpr std::uint16_t kTwelveBitRawMax = 0x0FFF;
constexpr double kPositionOffset = -12.5;
constexpr double kPositionScale = 0.0015259720441922;
constexpr double kSpeedOffset = -14.0;
constexpr double kSpeedScale = 0.0068359375;
constexpr double kTorqueOffset = -200.0;
constexpr double kTorqueScale = 0.09768;
constexpr double kKpScale = 0.1220703125;
constexpr double kKdScale = 0.031005859375;
constexpr double kTemperatureOffset = -40.0;
constexpr double kTemperatureScale = 2.0;

std::optional<std::uint16_t> physicalToRaw(double value,
                                            double offset,
                                            double scale,
                                            std::uint16_t raw_max) {
    if (!std::isfinite(value)) {
        return std::nullopt;
    }

    const double minimum = offset;
    const double maximum = offset + static_cast<double>(raw_max) * scale;
    if (value < minimum || value > maximum) {
        return std::nullopt;
    }

    const auto rounded = std::lround((value - offset) / scale);
    if (rounded < 0 || rounded > raw_max) {
        return std::nullopt;
    }
    return static_cast<std::uint16_t>(rounded);
}

double rawToPhysical(std::uint16_t raw, double offset, double scale) {
    return offset + static_cast<double>(raw) * scale;
}

bool validStandardId(std::uint32_t id) {
    return id <= 0x7FF;
}

}  // namespace

std::array<std::uint8_t, 8> JmcuProtocol::packRaw(
    const RawCommandFields& fields) {
    std::array<std::uint8_t, 8> data{};
    data[0] = static_cast<std::uint8_t>(
        (fields.enable ? 0x80 : 0) | (fields.set_zero ? 0x40 : 0) |
        ((fields.position >> 8) & 0x3F));
    data[1] = static_cast<std::uint8_t>(fields.position);
    data[2] = static_cast<std::uint8_t>(fields.speed >> 4);
    data[3] = static_cast<std::uint8_t>(((fields.speed & 0x0F) << 4) |
                                        (fields.kp >> 8));
    data[4] = static_cast<std::uint8_t>(fields.kp);
    data[5] = static_cast<std::uint8_t>(fields.kd >> 4);
    data[6] = static_cast<std::uint8_t>(((fields.kd & 0x0F) << 4) |
                                        (fields.torque >> 8));
    data[7] = static_cast<std::uint8_t>(fields.torque);
    return data;
}

RawCommandFields JmcuProtocol::unpackCommand(
    const std::array<std::uint8_t, 8>& data) {
    RawCommandFields fields{};
    fields.enable = (data[0] & 0x80) != 0;
    fields.set_zero = (data[0] & 0x40) != 0;
    fields.position = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(data[0]) & 0x3F) << 8) | data[1]);
    fields.speed = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(data[2]) << 4) | (data[3] >> 4));
    fields.kp = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(data[3]) & 0x0F) << 8) | data[4]);
    fields.kd = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(data[5]) << 4) | (data[6] >> 4));
    fields.torque = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(data[6]) & 0x0F) << 8) | data[7]);
    return fields;
}

RawFeedbackFields JmcuProtocol::unpackRaw(
    const std::array<std::uint8_t, 8>& data) {
    RawFeedbackFields fields{};
    fields.actual_state = data[0] & 0x03;
    fields.error_code = data[0] >> 2;
    fields.angle = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(data[1]) << 6) | (data[2] >> 2));
    fields.speed = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(data[2]) & 0x03) << 10) |
        (static_cast<std::uint16_t>(data[3]) << 2) | (data[4] >> 6));
    fields.torque = static_cast<std::uint16_t>(
        ((static_cast<std::uint16_t>(data[4]) & 0x3F) << 6) |
        (data[5] >> 2));
    fields.error_rank = static_cast<std::uint8_t>(
        ((data[5] & 0x03) << 2) | (data[6] >> 6));
    fields.motor_temperature = static_cast<std::uint8_t>(
        ((data[6] & 0x3F) << 1) | (data[7] >> 7));
    fields.mos_temperature = data[7] & 0x7F;
    return fields;
}

std::optional<CanFrame> JmcuProtocol::encodeCommand(
    std::uint32_t command_id,
    const MotorCommand& command,
    bool enabled) {
    if (!validStandardId(command_id)) {
        return std::nullopt;
    }

    const auto position = physicalToRaw(
        command.position_rad, kPositionOffset, kPositionScale, kPositionRawMax);
    const auto speed = physicalToRaw(
        command.velocity_rad_s, kSpeedOffset, kSpeedScale, kTwelveBitRawMax);
    const auto torque = physicalToRaw(
        command.torque_nm, kTorqueOffset, kTorqueScale, kTwelveBitRawMax);
    const auto kp = physicalToRaw(command.kp, 0.0, kKpScale, kTwelveBitRawMax);
    const auto kd = physicalToRaw(command.kd, 0.0, kKdScale, kTwelveBitRawMax);
    if (!position || !speed || !torque || !kp || !kd) {
        return std::nullopt;
    }

    CanFrame frame{};
    frame.id = command_id;
    frame.dlc = 8;
    frame.data = packRaw(
        RawCommandFields{*position, *speed, *kp, *kd, *torque, enabled, false});
    return frame;
}

std::optional<MotorState> JmcuProtocol::decodeFeedback(const CanFrame& frame) {
    if (!validStandardId(frame.id) || frame.dlc != 8 || frame.extended ||
        frame.remote) {
        return std::nullopt;
    }

    const auto raw = unpackRaw(frame.data);
    MotorState state{};
    state.position_rad =
        rawToPhysical(raw.angle, kPositionOffset, kPositionScale);
    state.velocity_rad_s = rawToPhysical(raw.speed, kSpeedOffset, kSpeedScale);
    state.torque_nm = rawToPhysical(raw.torque, kTorqueOffset, kTorqueScale);
    state.motor_temperature_raw = raw.motor_temperature;
    state.mos_temperature_raw = raw.mos_temperature;
    if (raw.motor_temperature != 0) {
        state.motor_temperature_c = rawToPhysical(
            raw.motor_temperature, kTemperatureOffset, kTemperatureScale);
    }
    state.mos_temperature_c = rawToPhysical(
        raw.mos_temperature, kTemperatureOffset, kTemperatureScale);
    state.actual_state = raw.actual_state;
    state.error_code = raw.error_code;
    state.error_rank = raw.error_rank;
    state.valid = true;
    return state;
}

CanFrame JmcuProtocol::makeSafeDisabledFrame(std::uint32_t command_id) {
    CanFrame frame{};
    frame.id = command_id;
    frame.dlc = 8;
    frame.data = packRaw(
        RawCommandFields{0x1FFF, 0x0800, 0, 0, 0x0800, false, false});
    return frame;
}

}  // namespace motor_control

