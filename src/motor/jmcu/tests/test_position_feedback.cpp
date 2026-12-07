#include <chrono>
#include <motor_control/motor_session.hpp>
#include "test_support.hpp"

using namespace std::chrono_literals;
using namespace motor_control;

CanFrame angleFrame(std::uint16_t angle) {
    CanFrame frame{};
    frame.id = 0x006;
    frame.dlc = 8;
    frame.data[0] = 1;
    frame.data[1] = static_cast<std::uint8_t>(angle >> 6);
    frame.data[2] = static_cast<std::uint8_t>((angle & 0x3F) << 2);
    return frame;
}

int main() {
    const auto t0 = MotorSession::TimePoint{};
    MotorConfig first_frame_config{2, 0x002, 0x006};
    first_frame_config.position_unwrap_enabled = true;
    first_frame_config.position_wrap_period_rad = 6.283185307179586;
    first_frame_config.position_unwrap_initial_range_enabled = true;
    first_frame_config.position_unwrap_initial_min_rad = 0.087;
    first_frame_config.position_unwrap_initial_max_rad = 1.484;
    MotorSession first_frame;
    CHECK(first_frame.addMotor(first_frame_config));
    auto first_frame_can = angleFrame(8192);
    first_frame_can.receive_timestamp_valid = true;
    first_frame_can.receive_timestamp_ns = 1'000'000'000ULL;
    CHECK(first_frame.ingestDetailed(first_frame_can, t0) ==
          FeedbackIngestStatus::position_discontinuity);
    const auto first_fault = first_frame.getState(2, t0);
    CHECK(first_fault && first_fault->position_feedback_fault);
    CHECK(first_fault && first_fault->position_feedback_diagnostic.reason ==
          PositionFeedbackRejectReason::initial_unwrap_range);
    CHECK(first_fault && first_fault->position_feedback_diagnostic.rejected_samples == 1U);
    CHECK(first_fault && first_fault->position_feedback_diagnostic.first_timestamp_ns ==
          1'000'000'000ULL);
    CHECK(first_fault && near(first_fault->position_feedback_diagnostic.initial_min_rad, 0.087));
    CHECK(first_fault && near(first_fault->position_feedback_diagnostic.initial_max_rad, 1.484));

    MotorConfig config{2, 0x002, 0x006};
    CHECK(near(config.feedback_position_margin_rad, 0.1));
    config.feedback_timeout = 500ms;
    MotorSession persistent;
    CHECK(persistent.addMotor(config));
    CHECK(persistent.ingest(angleFrame(8192), t0));
    const auto trusted = persistent.getState(2, t0);
    CHECK(!trusted->position_feedback_fault);
    // Approximately 6.267 rad, matching the deployment failure. This must
    // remain rejected even after the velocity term reaches its timeout cap.
    for (const auto elapsed : {2ms, 10ms, 50ms, 100ms, 314ms, 500ms}) {
        CHECK(persistent.ingestDetailed(angleFrame(12299), t0 + elapsed) ==
              FeedbackIngestStatus::position_discontinuity);
        CHECK(persistent.getState(2, t0 + elapsed)->position_rad == trusted->position_rad);
        CHECK(persistent.getState(2, t0 + elapsed)->received_at == t0);
    }
    const auto jump_fault = persistent.getState(2, t0 + 500ms);
    CHECK(jump_fault && jump_fault->position_feedback_diagnostic.reason ==
          PositionFeedbackRejectReason::step_exceeds_limit);
    CHECK(jump_fault && jump_fault->position_feedback_diagnostic.rejected_samples >= 2U);
    CHECK(jump_fault && jump_fault->position_feedback_diagnostic.first_raw_position_rad > 6.0);
    CHECK(jump_fault && near(jump_fault->position_feedback_diagnostic.trusted_position_rad,
                             trusted->position_rad));
    CHECK(jump_fault && jump_fault->position_feedback_diagnostic.delta_rad >
          jump_fault->position_feedback_diagnostic.allowed_delta_rad);

    MotorSession within_margin;
    CHECK(within_margin.addMotor(config));
    CHECK(within_margin.ingest(angleFrame(8192), t0));
    CHECK(within_margin.ingest(angleFrame(8272), t0 + 2ms)); // 0.122 rad <= 0.14

    MotorSession frozen_budget;
    CHECK(frozen_budget.addMotor(config));
    CHECK(frozen_budget.ingest(angleFrame(8192), t0));
    CHECK(!frozen_budget.ingest(angleFrame(8300), t0 + 2ms)); // 0.165 rad > 0.14
    CHECK(!frozen_budget.ingest(angleFrame(8300), t0 + 10ms));
    CHECK(frozen_budget.ingest(angleFrame(8193), t0 + 12ms));
    // Fault timer progresses through polling even if rejected frames stop.
    for (const auto timeout : {20ms, 50ms, 100ms}) {
        config.position_discontinuity_timeout = timeout;
        config.command_timeout = 500ms;
        MotorSession timed;
        CHECK(timed.addMotor(config));
        CHECK(timed.ingest(angleFrame(8192), t0));
        CHECK(timed.setCommand(2, MotorCommand{}, t0));
        CHECK(timed.requestEnable(2, t0));
        CHECK(!timed.ingest(angleFrame(12299), t0 + 2ms));
        CHECK(!timed.getState(2, t0 + timeout + 1ms)->position_feedback_fault);
        CHECK(timed.getState(2, t0 + 3ms)->position_feedback_pending);
        CHECK(timed.getState(2, t0 + timeout + 2ms)->position_feedback_fault);
        CHECK(timed.stateSnapshot(t0 + timeout + 2ms)[0].second.position_feedback_fault);
        CHECK((timed.makeTransmitFrames(t0 + timeout + 2ms)[0].data[0] & 0x80) == 0);
        CHECK(!timed.requestEnable(2, t0 + timeout + 2ms));
        CHECK(!timed.ingest(angleFrame(8192), t0 + timeout + 3ms));
        CHECK(timed.getState(2, t0 + timeout + 3ms)->position_feedback_fault);
        timed.resetRuntimeState();
        CHECK(!timed.getState(2, t0 + timeout + 4ms)->position_feedback_fault);
        CHECK(timed.ingest(angleFrame(8192), t0 + timeout + 4ms));
    }

    // Several bad frames, then good feedback before the deadline: normal
    // updates resume and a later burst starts its own full timeout.
    config.position_discontinuity_timeout = 50ms;
    MotorSession transient;
    CHECK(transient.addMotor(config));
    CHECK(transient.ingest(angleFrame(8192), t0));
    CHECK(!transient.ingest(angleFrame(12299), t0 + 2ms));
    CHECK(!transient.ingest(angleFrame(12299), t0 + 4ms));
    CHECK(transient.ingest(angleFrame(8193), t0 + 6ms));
    CHECK(!transient.getState(2, t0 + 6ms)->position_feedback_pending);
    CHECK(!transient.getState(2, t0 + 100ms)->position_feedback_fault);
    CHECK(!transient.ingest(angleFrame(12299), t0 + 102ms));
    CHECK(!transient.getState(2, t0 + 151ms)->position_feedback_fault);
    CHECK(transient.getState(2, t0 + 152ms)->position_feedback_fault);

    // A first frame after a long gap must not bypass continuity entirely.
    MotorSession late;
    CHECK(late.addMotor(config));
    CHECK(late.ingest(angleFrame(8192), t0));
    CHECK(!late.ingest(angleFrame(12299), t0 + 500ms));
    config.position_discontinuity_timeout = 0ms;
    CHECK(!MotorSession{}.addMotor(config));

    // Kernel ingress time, rather than delayed worker processing time, must
    // control the position-feedback silence deadline.
    MotorConfig ingress_config{3, 0x003, 0x007};
    ingress_config.position_unwrap_enabled = true;
    ingress_config.position_wrap_period_rad = 25.0;
    ingress_config.position_feedback_pending_timeout = 4ms;
    ingress_config.position_discontinuity_timeout = 20ms;
    ingress_config.feedback_timeout = 500ms;
    MotorSession ingress;
    CHECK(ingress.addMotor(ingress_config));
    auto ingress_frame = angleFrame(8192);
    ingress_frame.id = 0x007;
    ingress_frame.receive_timestamp_valid = true;
    ingress_frame.receive_timestamp_ns = 1'000'000'000ULL;
    CHECK(ingress.ingestDetailed(ingress_frame, t0) ==
          FeedbackIngestStatus::accepted);
    ingress.observeReceiveProgress(1'000'000'000ULL, true);
    // The receive worker resumes 40 ms later and drains frames that arrived
    // every 2 ms. The verified ingress watermark is only 40 ms, and the last
    // feedback is at that watermark, so this must not look like a gap.
    for (std::uint64_t i = 1; i <= 20; ++i) {
        ingress_frame.receive_timestamp_ns = 1'000'000'000ULL + i * 2'000'000ULL;
        ingress.observeReceiveProgress(ingress_frame.receive_timestamp_ns, true);
        CHECK(ingress.ingestDetailed(ingress_frame, t0 + 40ms) ==
              FeedbackIngestStatus::accepted);
    }
    CHECK(!ingress.getState(3, t0 + 40ms)->position_feedback_fault);
    // A later proven receive watermark past the motor's deadline detects a
    // real per-motor gap even if sibling motors keep the CAN bus active.
    ingress.observeReceiveProgress(1'061'000'000ULL, true);
    CHECK(ingress.getState(3, t0 + 41ms)->position_feedback_fault);

    ingress_config.position_discontinuity_timeout = 20ms;
    MotorSession ingress_persistent;
    CHECK(ingress_persistent.addMotor(ingress_config));
    ingress_frame.data[1] = static_cast<std::uint8_t>(8192U >> 6U);
    ingress_frame.data[2] = static_cast<std::uint8_t>((8192U & 0x3fU) << 2U);
    ingress_frame.receive_timestamp_ns = 2'000'000'000ULL;
    ingress_persistent.observeReceiveProgress(2'000'000'000ULL, true);
    CHECK(ingress_persistent.ingestDetailed(ingress_frame, t0) ==
          FeedbackIngestStatus::accepted);
    ingress_frame.data[1] = static_cast<std::uint8_t>(12299U >> 6U);
    ingress_frame.data[2] = static_cast<std::uint8_t>((12299U & 0x3fU) << 2U);
    ingress_frame.receive_timestamp_ns = 2'002'000'000ULL;
    ingress_persistent.observeReceiveProgress(ingress_frame.receive_timestamp_ns, true);
    CHECK(ingress_persistent.ingestDetailed(ingress_frame, t0 + 40ms) ==
          FeedbackIngestStatus::position_discontinuity);
    ingress_frame.receive_timestamp_ns = 2'022'000'000ULL;
    ingress_persistent.observeReceiveProgress(ingress_frame.receive_timestamp_ns, true);
    CHECK(ingress_persistent.ingestDetailed(ingress_frame, t0 + 40ms) ==
          FeedbackIngestStatus::position_discontinuity);
    const auto persistent_fault = ingress_persistent.getState(3, t0 + 40ms);
    CHECK(persistent_fault && persistent_fault->position_feedback_fault);
    CHECK(persistent_fault && persistent_fault->position_feedback_fault_cause ==
          PositionFeedbackFaultCause::position_samples);
    CHECK(persistent_fault && persistent_fault->position_feedback_fault_elapsed_ms == 20U);

    MotorSession timestamp_order;
    CHECK(timestamp_order.addMotor(ingress_config));
    auto ordered_frame = ingress_frame;
    ordered_frame.data[1] = static_cast<std::uint8_t>(8192U >> 6U);
    ordered_frame.data[2] = static_cast<std::uint8_t>((8192U & 0x3fU) << 2U);
    ordered_frame.receive_timestamp_ns = 3'000'000'000ULL;
    CHECK(timestamp_order.ingestDetailed(ordered_frame, t0) ==
          FeedbackIngestStatus::accepted);
    CHECK(timestamp_order.ingestDetailed(ordered_frame, t0 + 2ms) ==
          FeedbackIngestStatus::position_discontinuity);
    auto bad_order = timestamp_order.getState(3, t0 + 2ms);
    CHECK(bad_order && bad_order->position_feedback_fault);
    CHECK(bad_order && bad_order->position_feedback_fault_cause ==
          PositionFeedbackFaultCause::timestamp_error);

    MotorSession timestamp_domain;
    CHECK(timestamp_domain.addMotor(ingress_config));
    auto fallback_frame = angleFrame(8192);
    fallback_frame.id = 0x007;
    CHECK(timestamp_domain.ingestDetailed(fallback_frame, t0) ==
          FeedbackIngestStatus::accepted);
    auto kernel_frame = fallback_frame;
    kernel_frame.receive_timestamp_valid = true;
    kernel_frame.receive_timestamp_ns = 4'000'000'000ULL;
    CHECK(timestamp_domain.ingestDetailed(kernel_frame, t0 + 2ms) ==
          FeedbackIngestStatus::position_discontinuity);
    const auto domain_fault = timestamp_domain.getState(3, t0 + 2ms);
    CHECK(domain_fault && domain_fault->position_feedback_fault_cause ==
          PositionFeedbackFaultCause::timestamp_error);
    return 0;
}
