#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

#include <motor_control/motor_session.hpp>

#include "test_support.hpp"

namespace {

using namespace std::chrono_literals;
using motor_control::CanFrame;

CanFrame feedback(std::uint32_t id, std::uint8_t error_code = 0) {
    CanFrame frame{};
    frame.id = id;
    frame.dlc = 8;
    frame.data[0] = static_cast<std::uint8_t>(error_code << 2);
    return frame;
}

CanFrame feedbackWithAngle(std::uint32_t id, std::uint16_t angle) {
    CanFrame frame{};
    frame.id = id;
    frame.dlc = 8;
    frame.data[0] = 0x01;
    frame.data[1] = static_cast<std::uint8_t>(angle >> 6);
    frame.data[2] = static_cast<std::uint8_t>((angle & 0x3F) << 2);
    frame.data[6] = 0x12;
    frame.data[7] = 0x26;
    return frame;
}

const CanFrame* findById(const std::vector<CanFrame>& frames, std::uint32_t id) {
    const auto found = std::find_if(
        frames.begin(), frames.end(), [id](const CanFrame& frame) {
            return frame.id == id;
        });
    return found == frames.end() ? nullptr : &*found;
}

bool enabled(const CanFrame& frame) {
    return (frame.data[0] & 0x80) != 0;
}

}  // namespace

int main() {
    using namespace motor_control;
    using Clock = std::chrono::steady_clock;

    MotorSession session;
    CHECK(!session.addMotor(MotorConfig{0, 0x002, 0x006}));
    CHECK(!session.addMotor(MotorConfig{2, 0x800, 0x006}));
    CHECK(!session.addMotor(MotorConfig{2, 0x002, 0x002}));
    CHECK(session.addMotor(MotorConfig{2, 0x002, 0x006}));
    CHECK(!session.addMotor(MotorConfig{2, 0x003, 0x007}));
    CHECK(!session.addMotor(MotorConfig{3, 0x002, 0x007}));
    CHECK(session.addMotor(MotorConfig{3, 0x003, 0x007}));

    const auto t0 = Clock::time_point{};
    auto frames = session.makeTransmitFrames(t0);
    CHECK(frames.size() == 2);
    CHECK(!enabled(*findById(frames, 0x002)));
    CHECK(!enabled(*findById(frames, 0x003)));
    CHECK(!session.requestEnable(2, t0));

    MotorCommand command{};
    CHECK(session.setCommand(2, command, t0));
    MotorCommand invalid{};
    invalid.position_rad = 13.0;
    CHECK(!session.setCommand(2, invalid, t0));
    CHECK(!session.setCommand(99, command, t0));

    CHECK(session.ingest(feedback(0x006), t0));
    CHECK(!session.ingest(feedback(0x123), t0));
    auto malformed = feedback(0x006);
    malformed.dlc = 7;
    auto malformed_unknown = feedback(0x123);
    malformed_unknown.dlc = 7;
    CHECK(session.ingestDetailed(feedback(0x123), t0) ==
          FeedbackIngestStatus::unknown_id);
    CHECK(session.ingestDetailed(malformed, t0) ==
          FeedbackIngestStatus::invalid_frame);
    CHECK(session.ingestDetailed(malformed_unknown, t0) ==
          FeedbackIngestStatus::invalid_frame);
    const auto state_online = session.getState(2, t0 + 1ms);
    CHECK(state_online.has_value());
    CHECK(state_online->valid);
    CHECK(state_online->online);
    CHECK(session.requestEnable(2, t0 + 1ms));

    frames = session.makeTransmitFrames(t0 + 1ms);
    CHECK(enabled(*findById(frames, 0x002)));

    MotorSession diagnostic_session;
    MotorConfig diagnostic_config{2, 0x010, 0x014};
    diagnostic_config.command_timeout = 100ms;
    diagnostic_config.feedback_timeout = 20ms;
    diagnostic_config.disable_on_feedback_timeout = false;
    CHECK(diagnostic_session.addMotor(diagnostic_config));
    CHECK(diagnostic_session.setCommand(2, command, t0));
    CHECK(diagnostic_session.ingest(feedback(0x014), t0));
    CHECK(diagnostic_session.requestEnable(2, t0 + 1ms));
    CHECK(enabled(*findById(
        diagnostic_session.makeTransmitFrames(t0 + 1ms), 0x010)));
    CHECK(enabled(*findById(
        diagnostic_session.makeTransmitFrames(t0 + 21ms), 0x010)));

    frames = session.makeTransmitFrames(t0 + 21ms);
    CHECK(!enabled(*findById(frames, 0x002)));
    CHECK(!session.getState(2, t0 + 21ms)->online);

    CHECK(session.ingest(feedback(0x006), t0 + 22ms));
    CHECK(session.setCommand(2, command, t0 + 22ms));
    frames = session.makeTransmitFrames(t0 + 22ms);
    CHECK(!enabled(*findById(frames, 0x002)));
    CHECK(session.requestEnable(2, t0 + 22ms));
    CHECK(enabled(*findById(session.makeTransmitFrames(t0 + 22ms), 0x002)));

    CHECK(session.requestDisable(2));
    frames = session.makeTransmitFrames(t0 + 23ms);
    const auto disabled = findById(frames, 0x002);
    CHECK(disabled != nullptr);
    CHECK(disabled->data ==
          JmcuProtocol::makeSafeDisabledFrame(0x002).data);

    CHECK(session.ingest(feedback(0x006, 1), t0 + 24ms));
    CHECK(session.setCommand(2, command, t0 + 24ms));
    CHECK(!session.requestEnable(2, t0 + 24ms));

    CHECK(session.ingest(feedback(0x007), t0 + 25ms));
    CHECK(session.getState(3, t0 + 25ms)->valid);
    CHECK(session.getState(3, t0 + 25ms)->online);
    CHECK(!session.getState(99, t0).has_value());

    session.disableAll();
    frames = session.makeTransmitFrames(t0 + 25ms);
    CHECK(!enabled(*findById(frames, 0x002)));
    CHECK(!enabled(*findById(frames, 0x003)));

    session.resetRuntimeState();
    CHECK(!session.getState(2, t0 + 25ms)->valid);
    CHECK(!session.requestEnable(2, t0 + 25ms));

    MotorSession continuity_session;
    MotorConfig continuity_config{4, 0x004, 0x008};
    continuity_config.max_feedback_velocity_rad_s = 10.0;
    continuity_config.feedback_position_margin_rad = 0.01;
    CHECK(continuity_session.addMotor(continuity_config));

    const auto continuity_t0 = Clock::time_point{};
    CHECK(continuity_session.ingest(
        feedbackWithAngle(0x008, 8192), continuity_t0));
    CHECK(continuity_session.ingest(
        feedbackWithAngle(0x008, 8193), continuity_t0 + 2ms));
    const auto before_jump = continuity_session.getState(
        4, continuity_t0 + 2ms);
    CHECK(before_jump.has_value());
    CHECK(before_jump->received_at == continuity_t0 + 2ms);

    CHECK(continuity_session.ingestDetailed(
              feedbackWithAngle(0x008, 9000), continuity_t0 + 4ms) ==
          FeedbackIngestStatus::position_discontinuity);
    const auto after_jump = continuity_session.getState(
        4, continuity_t0 + 5ms);
    CHECK(after_jump.has_value());
    CHECK(after_jump->position_rad == before_jump->position_rad);
    CHECK(after_jump->received_at == before_jump->received_at);
    CHECK(after_jump->online);
    CHECK(!continuity_session.getState(4, continuity_t0 + 23ms)->online);

    MotorSession long_gap_continuity_session;
    MotorConfig long_gap_config{6, 0x030, 0x034};
    long_gap_config.feedback_timeout = 20ms;
    long_gap_config.max_feedback_velocity_rad_s = 10.0;
    long_gap_config.feedback_position_margin_rad = 0.01;
    CHECK(long_gap_continuity_session.addMotor(long_gap_config));
    CHECK(long_gap_continuity_session.ingest(
        feedbackWithAngle(0x034, 8192), continuity_t0));
    const auto before_long_gap_jump = long_gap_continuity_session.getState(
        6, continuity_t0);
    CHECK(before_long_gap_jump.has_value());
    CHECK(long_gap_continuity_session.ingestDetailed(
              feedbackWithAngle(0x034, 9000), continuity_t0 + 100ms) ==
          FeedbackIngestStatus::position_discontinuity);
    const auto after_long_gap_jump = long_gap_continuity_session.getState(
        6, continuity_t0 + 100ms);
    CHECK(after_long_gap_jump.has_value());
    CHECK(after_long_gap_jump->position_rad == before_long_gap_jump->position_rad);
    CHECK(after_long_gap_jump->received_at == before_long_gap_jump->received_at);

    MotorSession disabled_continuity_session;
    continuity_config.feedback_continuity_enabled = false;
    CHECK(disabled_continuity_session.addMotor(continuity_config));
    CHECK(disabled_continuity_session.ingest(
        feedbackWithAngle(0x008, 8192), continuity_t0));
    CHECK(disabled_continuity_session.ingest(
        feedbackWithAngle(0x008, 9000), continuity_t0 + 2ms));
    const auto unchecked_state = disabled_continuity_session.getState(
        4, continuity_t0 + 2ms);
    CHECK(unchecked_state.has_value());
    CHECK(unchecked_state->position_rad != before_jump->position_rad);

    MotorSession wrap_session;
    MotorConfig wrap_config{5, 0x020, 0x024};
    wrap_config.max_feedback_velocity_rad_s = 10.0;
    wrap_config.feedback_position_margin_rad = 0.01;
    wrap_config.position_unwrap_enabled = true;
    CHECK(wrap_session.addMotor(wrap_config));
    CHECK(wrap_session.ingest(
        feedbackWithAngle(0x024, 16382), continuity_t0));
    const auto before_wrap = wrap_session.getState(5, continuity_t0);
    CHECK(before_wrap.has_value());
    CHECK(wrap_session.ingest(
        feedbackWithAngle(0x024, 0), continuity_t0 + 2ms));
    const auto after_wrap = wrap_session.getState(5, continuity_t0 + 2ms);
    CHECK(after_wrap.has_value());
    CHECK(after_wrap->position_rad > before_wrap->position_rad);
    CHECK(std::abs(after_wrap->position_rad - before_wrap->position_rad) < 0.1);
    CHECK(wrap_session.ingest(
        feedbackWithAngle(0x024, 1), continuity_t0 + 4ms));
    const auto after_wrap_step = wrap_session.getState(5, continuity_t0 + 4ms);
    CHECK(after_wrap_step.has_value());
    CHECK(after_wrap_step->position_rad > after_wrap->position_rad);
    CHECK(wrap_session.ingest(
        feedbackWithAngle(0x024, 16383), continuity_t0 + 6ms));
    const auto after_reverse_wrap = wrap_session.getState(5, continuity_t0 + 6ms);
    CHECK(after_reverse_wrap.has_value());
    CHECK(after_reverse_wrap->position_rad < after_wrap_step->position_rad);
    CHECK(std::abs(after_reverse_wrap->position_rad - after_wrap_step->position_rad) < 0.1);

    wrap_session.resetRuntimeState();
    CHECK(!wrap_session.getState(5, continuity_t0 + 7ms)->valid);
    CHECK(wrap_session.ingest(
        feedbackWithAngle(0x024, 0), continuity_t0 + 8ms));
    const auto after_reset = wrap_session.getState(5, continuity_t0 + 8ms);
    CHECK(after_reset.has_value());
    CHECK(std::abs(after_reset->position_rad - (-12.5)) < 0.01);

    // The current wheel firmware wraps decoded position at +/-pi even though
    // the CAN field itself retains the historical -12.5 rad decoding scale.
    MotorSession pi_wrap_session;
    MotorConfig pi_wrap_config{7, 0x040, 0x044};
    pi_wrap_config.position_unwrap_enabled = true;
    pi_wrap_config.feedback_continuity_enabled = false;
    pi_wrap_config.position_wrap_period_rad = 6.283185307179586;
    pi_wrap_config.position_discontinuity_timeout = 20ms;
    CHECK(pi_wrap_session.addMotor(pi_wrap_config));
    const auto rawForPosition = [](double q) {
        return static_cast<std::uint16_t>(std::lround((q + 12.5) / 0.0015259720441922));
    };
    CHECK(pi_wrap_session.ingest(feedbackWithAngle(0x044,
        rawForPosition(3.13)), continuity_t0));
    const auto before_pi_wrap = pi_wrap_session.getState(7, continuity_t0);
    CHECK(pi_wrap_session.ingest(feedbackWithAngle(0x044,
        rawForPosition(-3.13)), continuity_t0 + 2ms));
    const auto after_pi_wrap = pi_wrap_session.getState(7, continuity_t0 + 2ms);
    CHECK(before_pi_wrap.has_value() && after_pi_wrap.has_value());
    CHECK(after_pi_wrap->position_rad > before_pi_wrap->position_rad);
    CHECK(std::abs(after_pi_wrap->position_rad - before_pi_wrap->position_rad) < 0.05);
    CHECK(pi_wrap_session.ingestDetailed(feedbackWithAngle(0x044,
        rawForPosition(0.0)), continuity_t0 + 4ms) == FeedbackIngestStatus::accepted);
    const auto unchecked_wheel = pi_wrap_session.getState(7, continuity_t0 + 4ms);
    CHECK(unchecked_wheel.has_value() && !unchecked_wheel->position_feedback_pending);
    CHECK(std::abs(unchecked_wheel->position_rad - after_pi_wrap->position_rad) > 1.0);
    CHECK(!pi_wrap_session.getState(7, continuity_t0 + 100ms)->position_feedback_fault);

    MotorSession checked_pi_wrap_session;
    pi_wrap_config.feedback_continuity_enabled = true;
    pi_wrap_config.max_feedback_velocity_rad_s = 100.0;
    CHECK(checked_pi_wrap_session.addMotor(pi_wrap_config));
    CHECK(checked_pi_wrap_session.ingest(feedbackWithAngle(0x044,
        rawForPosition(3.13)), continuity_t0));
    CHECK(checked_pi_wrap_session.ingest(feedbackWithAngle(0x044,
        rawForPosition(-3.13)), continuity_t0 + 2ms));
    MotorSession ambiguous_pi_wrap_session;
    pi_wrap_config.position_discontinuity_timeout = 50ms;
    CHECK(!ambiguous_pi_wrap_session.addMotor(pi_wrap_config));

    return 0;
}
