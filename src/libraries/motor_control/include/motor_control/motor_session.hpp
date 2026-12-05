#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include <motor_control/jmcu_protocol.hpp>
#include <motor_control/motor_types.hpp>

namespace motor_control {

enum class FeedbackIngestStatus {
    accepted,
    unknown_id,
    invalid_frame,
    position_discontinuity,
};

class MotorSession {
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    bool addMotor(const MotorConfig& config);
    bool setCommand(std::uint8_t node,
                    const MotorCommand& command,
                    TimePoint now);
    bool setCommands(const std::vector<std::pair<std::uint8_t, MotorCommand>>& commands,
                     TimePoint now);
    bool requestEnable(std::uint8_t node, TimePoint now);
    bool requestDisable(std::uint8_t node);
    void disableAll();
    void resetRuntimeState();

    std::vector<CanFrame> makeTransmitFrames(
        TimePoint now,
        std::optional<std::array<std::uint8_t, 8>> payload_override = std::nullopt);
    bool ingest(const CanFrame& frame, TimePoint now);
    FeedbackIngestStatus ingestDetailed(const CanFrame& frame, TimePoint now);
    void observeReceiveProgress(std::uint64_t timestamp_ns, bool kernel_clock);
    std::uint64_t verifiedFeedbackGapCount() const noexcept;
    std::optional<MotorState> getState(std::uint8_t node, TimePoint now) const;
    std::vector<std::pair<std::uint8_t, MotorState>> stateSnapshot(TimePoint now) const;

private:
    struct PositionUnwrapState {
        double raw_last{0.0};
        double continuous_position{0.0};
        bool initialized{false};
    };

    struct Entry {
        MotorConfig config{};
        MotorCommand command{};
        TimePoint command_updated_at{};
        bool has_command{false};
        bool enable_requested{false};
        MotorState state{};
        bool has_feedback{false};
        TimePoint last_feedback_ingress_at{};
        PositionUnwrapState position_unwrap{};
        std::optional<TimePoint> discontinuity_started_at;
        std::uint64_t receive_progress_ns{0};
        bool receive_progress_valid{false};
        double discontinuity_allowed_delta{0.0};
        std::uint8_t discontinuity_recovery_count{0};
        double discontinuity_expected_delta{0.0};
        double discontinuity_last_velocity_rad_s{0.0};
        TimePoint discontinuity_last_sample_at{};
    };

    static bool positionFeedbackFaulted(const Entry& entry, TimePoint now);
    static bool positionFeedbackPending(const Entry& entry, TimePoint now);
    static bool isFeedbackOnline(const Entry& entry, TimePoint now);
    static bool isCommandFresh(const Entry& entry, TimePoint now);

    std::map<std::uint8_t, Entry> entries_;
    std::map<std::uint32_t, std::uint8_t> command_to_node_;
    std::map<std::uint32_t, std::uint8_t> feedback_to_node_;
    bool timestamp_domain_initialized_{false};
    bool kernel_timestamp_domain_{false};
    bool timestamp_domain_invalid_{false};
    std::uint64_t verified_feedback_gap_count_{0};
};

}  // namespace motor_control
