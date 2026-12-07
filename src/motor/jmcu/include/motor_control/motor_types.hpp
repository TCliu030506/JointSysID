#pragma once

#include <chrono>
#include <cstdint>
#include <optional>

namespace motor_control {

enum class PositionFeedbackFaultCause : std::uint8_t {
    none = 0,
    position_samples = 1,
    verified_feedback_gap = 2,
    timestamp_error = 3,
};

enum class PositionFeedbackRejectReason : std::uint8_t {
    none = 0,
    initial_unwrap_range = 1,
    step_exceeds_limit = 2,
    implausible_wrap = 3,
    recovery_mismatch = 4,
    recovery_confirmation = 5,
};

// Latched first rejection plus the latest rejected sample. Internal diagnostics
// only; this does not change the gateway's UDP packet layout.
struct PositionFeedbackDiagnostic {
    PositionFeedbackRejectReason reason{PositionFeedbackRejectReason::none};
    PositionFeedbackRejectReason latest_reason{PositionFeedbackRejectReason::none};
    std::uint32_t rejected_samples{0};
    std::uint64_t first_timestamp_ns{0};
    std::uint64_t last_timestamp_ns{0};
    double first_raw_position_rad{0.0};
    double last_raw_position_rad{0.0};
    double trusted_position_rad{0.0};
    double delta_rad{0.0};
    double allowed_delta_rad{0.0};
    double dt_ms{0.0};
    double raw_velocity_rad_s{0.0};
    double initial_min_rad{0.0};
    double initial_max_rad{0.0};
    double wrap_period_rad{0.0};
};

struct MotorCommand {
    double position_rad{0.0};
    double velocity_rad_s{0.0};
    double torque_nm{0.0};
    double kp{0.0};
    double kd{0.0};
};

struct MotorConfig {
    std::uint8_t node{0};
    std::uint32_t command_id{0};
    std::uint32_t feedback_id{0};
    std::chrono::milliseconds command_timeout{20};
    std::chrono::milliseconds feedback_timeout{20};
    bool disable_on_feedback_timeout{true};
    bool feedback_continuity_enabled{true};
    double max_feedback_velocity_rad_s{20.0};
    double feedback_position_margin_rad{0.1};
    bool position_unwrap_enabled{false};
    bool position_wrap_velocity_validation_enabled{false};
    double position_wrap_period_rad{25.001525972};
    // Optional unique position interval used to choose the first unwrap branch.
    bool position_unwrap_initial_range_enabled{false};
    double position_unwrap_initial_min_rad{-12.5};
    double position_unwrap_initial_max_rad{12.5};
    std::chrono::milliseconds position_feedback_pending_timeout{4};
    // Deadline measured from the first rejected position sample.
    std::chrono::milliseconds position_discontinuity_timeout{50};
};

struct MotorState {
    double position_rad{0.0};
    double velocity_rad_s{0.0};
    double torque_nm{0.0};
    std::optional<double> motor_temperature_c;
    std::optional<double> mos_temperature_c;
    std::uint8_t motor_temperature_raw{0};
    std::uint8_t mos_temperature_raw{0};
    std::uint8_t actual_state{0};
    std::uint8_t error_code{0};
    std::uint8_t error_rank{0};
    bool valid{false};
    bool online{false};
    std::chrono::steady_clock::time_point received_at{};
    // Software continuity status, separate from the firmware error fields.
    bool position_feedback_fault{false};
    bool position_feedback_pending{false};
    PositionFeedbackFaultCause position_feedback_fault_cause{
        PositionFeedbackFaultCause::none};
    std::uint32_t position_feedback_fault_elapsed_ms{0};
    PositionFeedbackDiagnostic position_feedback_diagnostic{};
};

}  // namespace motor_control
