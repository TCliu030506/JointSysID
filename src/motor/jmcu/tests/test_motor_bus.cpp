#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>

#include <motor_control/motor_bus.hpp>

#include "mock_transport.hpp"
#include "test_support.hpp"

namespace {

using namespace std::chrono_literals;

motor_control::CanFrame validFeedback() {
    motor_control::CanFrame frame{};
    frame.id = 0x006;
    frame.dlc = 8;
    return frame;
}

template <typename Predicate>
bool waitUntil(Predicate predicate, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (predicate()) {
            return true;
        }
        std::this_thread::sleep_for(1ms);
    }
    return predicate();
}

bool containsEnabled(const std::vector<motor_control::CanFrame>& frames) {
    return std::any_of(frames.begin(), frames.end(), [](const auto& frame) {
        return frame.id == 0x002 && (frame.data[0] & 0x80) != 0;
    });
}

}  // namespace

int main() {
    using namespace motor_control;

    CHECK(CanConfig{}.transmit_period == 2ms);
    {
        auto slow_transport = std::make_unique<MockTransport>();
        auto* slow_probe = slow_transport.get();
        MotorBus slow_bus(std::move(slow_transport));
        CHECK(slow_bus.addMotor(MotorConfig{2, 0x002, 0x006}));
        CanConfig slow_config;
        slow_config.transmit_period = 1000ms;
        CHECK(slow_bus.open(slow_config) == CanIoStatus::ok);
        CHECK(slow_probe->waitForSentCount(1, 1s));
        const auto start_close = std::chrono::steady_clock::now();
        slow_bus.close();
        CHECK(std::chrono::steady_clock::now() - start_close < 500ms);
    }

    {
        auto mock = std::make_unique<MockTransport>();
        auto* probe = mock.get();
    MotorBus bus(std::move(mock));
        std::atomic<std::size_t> observed{0U};
        std::string observed_interface;
        CanFrame observed_frame{};
        CanIoStatus observed_status{CanIoStatus::closed};
        auto observed_at = std::chrono::steady_clock::time_point{};
        bus.setTransmitObserver([&](const std::string& interface_name,
                                    const CanFrame& frame,
                                    CanIoStatus status,
                                    std::chrono::steady_clock::time_point sent_at) {
            if (observed.fetch_add(1U) == 0U) {
                observed_interface = interface_name;
                observed_frame = frame;
                observed_status = status;
                observed_at = sent_at;
            }
        });
        CHECK(bus.addMotor(MotorConfig{1, 0x001, 0x005}));
        CHECK(bus.addMotor(MotorConfig{2, 0x002, 0x006}));
        CHECK(bus.addMotor(MotorConfig{3, 0x003, 0x007}));
        CHECK(bus.addMotor(MotorConfig{4, 0x004, 0x008}));
        CHECK(bus.open(CanConfig{}) == CanIoStatus::ok);
        CHECK(probe->waitForSentCount(4, 1s));
        CHECK(observed.load() >= 4U);
        CHECK(observed_interface == "can0");
        CHECK(observed_frame.id == 0x001);
        CHECK(observed_status == CanIoStatus::ok);
        CHECK(observed_at != std::chrono::steady_clock::time_point{});

        const auto sent_at = probe->sentAt();
        CHECK(sent_at.size() >= 4);
        const auto span = std::chrono::duration_cast<std::chrono::microseconds>(
            sent_at[3] - sent_at[0]);
        CHECK(span >= 750us);
        bus.close();
    }

    auto mock = std::make_unique<MockTransport>();
    auto* probe = mock.get();
    MotorBus bus(std::move(mock));
    CHECK(!bus.health().running);
    // This test covers bus thread coordination, not the 20 ms watchdog edge.
    // Wider test-only timeouts avoid false failures from Windows scheduling.
    CHECK(bus.addMotor(MotorConfig{2, 0x002, 0x006, 2s, 2s}));
    CHECK(bus.open(CanConfig{}) == CanIoStatus::ok);
    CHECK(bus.open(CanConfig{}) == CanIoStatus::error);
    CHECK(!bus.addMotor(MotorConfig{3, 0x003, 0x007}));
    CHECK(probe->waitForSentCount(3, 1s));

    const auto initial_frames = probe->sent();
    CHECK(std::all_of(initial_frames.begin(), initial_frames.end(),
                      [](const CanFrame& frame) {
                          return frame.id == 0x002 &&
                                 (frame.data[0] & 0x80) == 0;
                      }));

    const std::array<std::uint8_t, 8> forced_payload{
        0x9F, 0xFF, 0x80, 0x00, 0x00, 0x14, 0x38, 0x00};
    bus.setTransmitPayloadOverride(forced_payload);
    const auto sent_before_override = probe->sent().size();
    CHECK(probe->waitForSentCount(sent_before_override + 1U, 1s));
    const auto forced_frames = probe->sent();
    CHECK(forced_frames.back().data == forced_payload);
    bus.setTransmitPayloadOverride(std::nullopt);

    probe->queueReceive(validFeedback());
    CHECK(waitUntil([&bus] {
        const auto state = bus.getState(2);
        return state && state->online;
    }, 1s));

    CHECK(bus.setCommand(2, MotorCommand{}));
    CHECK(bus.enable(2));
    CHECK(waitUntil([probe] { return containsEnabled(probe->sent()); }, 1s));
    CHECK(bus.disable(2));

    const std::vector<MotorBus::CommandUpdate> batch{{2, MotorCommand{}}};
    CHECK(bus.setCommands(batch));
    // A grouped update must be one unambiguous command per motor.
    CHECK(!bus.setCommands({{2, MotorCommand{}}, {2, MotorCommand{}}}));
    const auto snapshot = bus.stateSnapshot();
    CHECK(snapshot.size() == 1);
    CHECK(snapshot.front().node == 2);
    CHECK(snapshot.front().state.online);

    CanFrame unknown{};
    unknown.id = 0x123;
    unknown.dlc = 8;
    probe->queueReceive(unknown);
    auto malformed = validFeedback();
    malformed.dlc = 7;
    probe->queueReceive(malformed);
    CHECK(waitUntil([&bus] {
        const auto stats = bus.statistics();
        return stats.unknown_frames == 1 && stats.malformed_frames == 1;
    }, 1s));

    bus.close();
    CHECK(!probe->isOpen());
    CHECK(probe->lastSentIsDisabled());
    CHECK(!bus.enable(2));
    CHECK(!bus.setCommand(2, MotorCommand{}));

    CHECK(bus.open(CanConfig{}) == CanIoStatus::ok);
    CHECK(bus.setCommand(2, MotorCommand{}));
    CHECK(!bus.enable(2));
    probe->queueReceive(validFeedback());
    CHECK(waitUntil([&bus] {
        const auto state = bus.getState(2);
        return state && state->online;
    }, 1s));
    CHECK(bus.setCommand(2, MotorCommand{}));
    CHECK(bus.enable(2));
    bus.close();
    bus.close();

    auto failing = std::make_unique<MockTransport>();
    failing->setOpenStatus(CanIoStatus::error);
    MotorBus failed_bus(std::move(failing));
    CHECK(failed_bus.addMotor(MotorConfig{2, 0x002, 0x006}));
    CHECK(failed_bus.open(CanConfig{}) == CanIoStatus::error);
    CHECK(!failed_bus.lastError().empty());

    auto throwing = std::make_unique<MockTransport>();
    auto* throwing_probe = throwing.get();
    MotorBus exception_bus(std::move(throwing));
    CHECK(exception_bus.addMotor(MotorConfig{2, 0x002, 0x006}));
    CHECK(exception_bus.open(CanConfig{}) == CanIoStatus::ok);
    throwing_probe->setThrowOnSend(true);
    CHECK(waitUntil([&exception_bus] {
        return exception_bus.statistics().worker_exceptions == 1;
    }, 1s));
    CHECK(!exception_bus.lastError().empty());
    throwing_probe->setThrowOnSend(false);
    exception_bus.close();

    // Diagnostic payload forcing must not re-enable a latched position fault.
    {
        auto fault_mock = std::make_unique<MockTransport>();
        auto* fault_probe = fault_mock.get();
        MotorBus fault_bus(std::move(fault_mock));
        MotorConfig fault_config{2, 0x002, 0x006, 2s, 2s};
        fault_config.position_discontinuity_timeout = 20ms;
        CHECK(fault_bus.addMotor(fault_config));
        fault_bus.setTransmitPayloadOverride(forced_payload);
        CHECK(fault_bus.open(CanConfig{}) == CanIoStatus::ok);
        auto baseline = validFeedback();
        baseline.data[1] = 128; // Raw angle 8192.
        fault_probe->queueReceive(baseline);
        CHECK(waitUntil([&fault_bus] {return fault_bus.getState(2)->valid;}, 1s));
        auto jump = baseline;
        jump.data[1] = static_cast<std::uint8_t>(12299 >> 6);
        jump.data[2] = static_cast<std::uint8_t>((12299 & 0x3F) << 2);
        fault_probe->queueReceive(jump);
        CHECK(waitUntil([&fault_bus] {return fault_bus.getState(2)->position_feedback_fault;}, 1s));
        const auto fault_sent_count = fault_probe->sent().size();
        CHECK(fault_probe->waitForSentCount(fault_sent_count + 2U, 1s));
        CHECK(fault_probe->lastSentIsDisabled());
        fault_bus.close();
    }
    // MotorBus must forward the transport's proven idle-poll watermark so a
    // real per-motor feedback gap is detected from ingress progress.
    {
        auto progress_mock = std::make_unique<MockTransport>();
        auto* progress_probe = progress_mock.get();
        MotorBus progress_bus(std::move(progress_mock));
        MotorConfig wheel{2, 0x002, 0x006, 2s, 500ms};
        wheel.position_unwrap_enabled = true;
        wheel.position_wrap_period_rad = 25.0;
        wheel.position_feedback_pending_timeout = 4ms;
        wheel.position_discontinuity_timeout = 20ms;
        CHECK(progress_bus.addMotor(wheel));
        CHECK(progress_bus.open(CanConfig{}) == CanIoStatus::ok);
        auto baseline = validFeedback();
        baseline.receive_timestamp_valid = true;
        baseline.receive_timestamp_ns = 1'000'000'000ULL;
        progress_probe->setReceiveProgressTimestampNs(baseline.receive_timestamp_ns);
        progress_probe->queueReceive(baseline);
        CHECK(waitUntil([&progress_bus] {
            const auto state = progress_bus.getState(2);
            return state && state->valid;
        }, 1s));
        progress_probe->setReceiveProgressTimestampNs(1'021'000'000ULL);
        CHECK(waitUntil([&progress_bus] {
            const auto state = progress_bus.getState(2);
            return state && state->position_feedback_fault;
        }, 1s));
        CHECK(progress_bus.getState(2)->position_feedback_fault_cause ==
              PositionFeedbackFaultCause::verified_feedback_gap);
        progress_bus.close();
    }
    return 0;
}
