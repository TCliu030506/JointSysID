#include <array>
#include <cstdint>
#include <limits>

#include <motor_control/jmcu_protocol.hpp>

#include "test_support.hpp"

namespace {

using Bytes = std::array<std::uint8_t, 8>;

constexpr Bytes bytes(std::initializer_list<std::uint8_t> values) {
    Bytes result{};
    std::size_t index = 0;
    for (const auto value : values) {
        result[index++] = value;
    }
    return result;
}

}  // namespace

int main() {
    using namespace motor_control;

    const RawCommandFields tx{
        0x1234, 0x0ABC, 0x0DEF, 0x0456, 0x0789, true, false};
    CHECK(JmcuProtocol::packRaw(tx) ==
          bytes({0x92, 0x34, 0xAB, 0xCD, 0xEF, 0x45, 0x67, 0x89}));
    const auto unpacked = JmcuProtocol::unpackCommand(
        bytes({0x92, 0x34, 0xAB, 0xCD, 0xEF, 0x45, 0x67, 0x89}));
    CHECK(unpacked.position == tx.position);
    CHECK(unpacked.speed == tx.speed);
    CHECK(unpacked.kp == tx.kp);
    CHECK(unpacked.kd == tx.kd);
    CHECK(unpacked.torque == tx.torque);
    CHECK(unpacked.enable == tx.enable);
    CHECK(unpacked.set_zero == tx.set_zero);

    const auto rx = JmcuProtocol::unpackRaw(
        bytes({0x55, 0x48, 0xD2, 0xAF, 0x1E, 0x26, 0xAA, 0xE6}));
    CHECK(rx.actual_state == 0x1);
    CHECK(rx.error_code == 0x15);
    CHECK(rx.angle == 0x1234);
    CHECK(rx.speed == 0x0ABC);
    CHECK(rx.torque == 0x0789);
    CHECK(rx.error_rank == 0xA);
    CHECK(rx.motor_temperature == 0x55);
    CHECK(rx.mos_temperature == 0x66);

    const auto safe = JmcuProtocol::makeSafeDisabledFrame(0x002);
    CHECK(safe.id == 0x002);
    CHECK(safe.dlc == 8);
    CHECK(!safe.extended);
    CHECK(!safe.remote);
    CHECK(safe.data ==
          bytes({0x1F, 0xFF, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00}));

    MotorCommand known{};
    known.position_rad = -12.5 + 0x1234 * 0.0015259720441922;
    known.velocity_rad_s = -14.0 + 0x0ABC * 0.0068359375;
    known.torque_nm = -200.0 + 0x0789 * 0.09768;
    known.kp = 0x0DEF * 0.1220703125;
    known.kd = 0x0456 * 0.031005859375;
    const auto encoded = JmcuProtocol::encodeCommand(0x002, known, true);
    CHECK(encoded.has_value());
    CHECK(encoded->data ==
          bytes({0x92, 0x34, 0xAB, 0xCD, 0xEF, 0x45, 0x67, 0x89}));

    MotorCommand invalid{};
    invalid.position_rad = 13.0;
    CHECK(!JmcuProtocol::encodeCommand(0x002, invalid, false).has_value());
    invalid.position_rad = std::numeric_limits<double>::quiet_NaN();
    CHECK(!JmcuProtocol::encodeCommand(0x002, invalid, false).has_value());
    CHECK(!JmcuProtocol::encodeCommand(0x800, MotorCommand{}, false).has_value());

    CanFrame feedback{};
    feedback.id = 0x006;
    feedback.dlc = 8;
    feedback.data = bytes({0x55, 0x48, 0xD2, 0xAF, 0x1E, 0x26, 0xAA, 0xE6});
    const auto decoded = JmcuProtocol::decodeFeedback(feedback);
    CHECK(decoded.has_value());
    CHECK(near(decoded->position_rad, -12.5 + 0x1234 * 0.0015259720441922));
    CHECK(near(decoded->velocity_rad_s, -14.0 + 0x0ABC * 0.0068359375));
    CHECK(near(decoded->torque_nm, -200.0 + 0x0789 * 0.09768));
    CHECK(decoded->motor_temperature_c.has_value());
    CHECK(near(*decoded->motor_temperature_c, 130.0));
    CHECK(decoded->mos_temperature_c.has_value());
    CHECK(near(*decoded->mos_temperature_c, 164.0));
    CHECK(decoded->motor_temperature_raw == 0x55);
    CHECK(decoded->mos_temperature_raw == 0x66);

    feedback.data = {};
    const auto zero_temperature = JmcuProtocol::decodeFeedback(feedback);
    CHECK(zero_temperature.has_value());
    CHECK(!zero_temperature->motor_temperature_c.has_value());
    CHECK(zero_temperature->mos_temperature_c.has_value());
    CHECK(near(*zero_temperature->mos_temperature_c, -40.0));
    CHECK(zero_temperature->motor_temperature_raw == 0);
    CHECK(zero_temperature->mos_temperature_raw == 0);

    feedback.dlc = 7;
    CHECK(!JmcuProtocol::decodeFeedback(feedback).has_value());
    feedback.dlc = 8;
    feedback.extended = true;
    CHECK(!JmcuProtocol::decodeFeedback(feedback).has_value());
    feedback.extended = false;
    feedback.remote = true;
    CHECK(!JmcuProtocol::decodeFeedback(feedback).has_value());

    return 0;
}

