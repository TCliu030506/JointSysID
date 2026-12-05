#include <motor_control/motor_session.hpp>

#include <algorithm>
#include <cmath>
#include <set>

namespace motor_control {
namespace {

bool validStandardId(std::uint32_t id) {
    return id <= 0x7FF;
}

bool positive(std::chrono::milliseconds value) {
    return value.count() > 0;
}

bool validContinuityConfig(const MotorConfig& config) {
    if (!config.feedback_continuity_enabled) {
        return !config.position_unwrap_enabled ||
               (std::isfinite(config.position_wrap_period_rad) &&
                config.position_wrap_period_rad > 0.0);
    }
    const bool valid_base = positive(config.position_discontinuity_timeout) &&
           std::isfinite(config.max_feedback_velocity_rad_s) &&
           config.max_feedback_velocity_rad_s > 0.0 &&
           std::isfinite(config.feedback_position_margin_rad) &&
           config.feedback_position_margin_rad >= 0.0 &&
           (!config.position_unwrap_enabled ||
            (std::isfinite(config.position_wrap_period_rad) &&
             config.position_wrap_period_rad > 0.0 &&
             positive(config.position_feedback_pending_timeout) &&
             config.position_feedback_pending_timeout <=
               config.position_discontinuity_timeout));
    if (!valid_base || !config.position_unwrap_enabled) {
        return valid_base;
    }
    const double maximum_checked_delta =
        config.max_feedback_velocity_rad_s *
            std::chrono::duration<double>(config.position_discontinuity_timeout).count() +
        config.feedback_position_margin_rad;
    return std::isfinite(maximum_checked_delta) &&
           maximum_checked_delta < config.position_wrap_period_rad * 0.5;
}

bool validInitialUnwrapRange(const MotorConfig& config) {
    if (!config.position_unwrap_initial_range_enabled) {
        return true;
    }
    return config.position_unwrap_enabled &&
           std::isfinite(config.position_unwrap_initial_min_rad) &&
           std::isfinite(config.position_unwrap_initial_max_rad) &&
           config.position_unwrap_initial_max_rad >
               config.position_unwrap_initial_min_rad &&
           config.position_unwrap_initial_max_rad -
                   config.position_unwrap_initial_min_rad <
               config.position_wrap_period_rad;
}

}  // namespace

bool MotorSession::addMotor(const MotorConfig& config) {
    if (config.node == 0 || !validStandardId(config.command_id) ||
        !validStandardId(config.feedback_id) ||
        config.command_id == config.feedback_id ||
        !positive(config.command_timeout) || !positive(config.feedback_timeout) ||
        !validContinuityConfig(config) || !validInitialUnwrapRange(config) ||
        entries_.count(config.node) != 0 ||
        command_to_node_.count(config.command_id) != 0 ||
        feedback_to_node_.count(config.command_id) != 0 ||
        command_to_node_.count(config.feedback_id) != 0 ||
        feedback_to_node_.count(config.feedback_id) != 0) {
        return false;
    }

    Entry entry{};
    entry.config = config;
    entries_.emplace(config.node, entry);
    command_to_node_.emplace(config.command_id, config.node);
    feedback_to_node_.emplace(config.feedback_id, config.node);
    return true;
}

bool MotorSession::setCommand(std::uint8_t node,
                              const MotorCommand& command,
                              TimePoint now) {
    const auto found = entries_.find(node);
    if (found == entries_.end() ||
        !JmcuProtocol::encodeCommand(
             found->second.config.command_id, command, false)) {
        return false;
    }

    found->second.command = command;
    found->second.command_updated_at = now;
    found->second.has_command = true;
    return true;
}

bool MotorSession::setCommands(
    const std::vector<std::pair<std::uint8_t, MotorCommand>>& commands,
    TimePoint now) {
    if (commands.empty()) {
        return false;
    }
    std::set<std::uint8_t> seen_nodes;
    for (const auto& [node, command] : commands) {
        const auto found = entries_.find(node);
        if (!seen_nodes.insert(node).second || found == entries_.end() ||
            !JmcuProtocol::encodeCommand(found->second.config.command_id, command, false)) {
            return false;
        }
    }
    for (const auto& [node, command] : commands) {
        auto& entry = entries_.at(node);
        entry.command = command;
        entry.command_updated_at = now;
        entry.has_command = true;
    }
    return true;
}

bool MotorSession::requestEnable(std::uint8_t node, TimePoint now) {
    const auto found = entries_.find(node);
    if (found == entries_.end()) {
        return false;
    }

    auto& entry = found->second;
    if (positionFeedbackFaulted(entry, now) ||
        !isCommandFresh(entry, now) || !isFeedbackOnline(entry, now) ||
        entry.state.error_code != 0 || entry.state.error_rank != 0) {
        entry.enable_requested = false;
        return false;
    }

    entry.enable_requested = true;
    return true;
}

bool MotorSession::requestDisable(std::uint8_t node) {
    const auto found = entries_.find(node);
    if (found == entries_.end()) {
        return false;
    }
    found->second.enable_requested = false;
    return true;
}

void MotorSession::disableAll() {
    for (auto& item : entries_) {
        item.second.enable_requested = false;
    }
}

void MotorSession::resetRuntimeState() {
    timestamp_domain_initialized_ = false;
    kernel_timestamp_domain_ = false;
    timestamp_domain_invalid_ = false;
    verified_feedback_gap_count_ = 0;
    for (auto& item : entries_) {
        auto& entry = item.second;
        entry.command = {};
        entry.command_updated_at = {};
        entry.has_command = false;
        entry.enable_requested = false;
        entry.state = {};
        entry.has_feedback = false;
        entry.last_feedback_ingress_at = {};
        entry.receive_progress_ns = 0;
        entry.receive_progress_valid = false;
        entry.position_unwrap = {};
        entry.discontinuity_started_at.reset();
        entry.discontinuity_allowed_delta = 0.0;
    }
}

void MotorSession::observeReceiveProgress(std::uint64_t timestamp_ns,
                                          bool kernel_clock) {
    if (timestamp_ns == 0) {
        return;
    }
    if (timestamp_domain_initialized_ &&
        kernel_timestamp_domain_ != kernel_clock) {
        timestamp_domain_invalid_ = true;
        for (auto& [node, entry] : entries_) {
            static_cast<void>(node);
            entry.state.position_feedback_fault = true;
            entry.state.position_feedback_fault_cause =
                PositionFeedbackFaultCause::timestamp_error;
            entry.enable_requested = false;
        }
        return;
    }
    if (!timestamp_domain_initialized_) {
        timestamp_domain_initialized_ = true;
        kernel_timestamp_domain_ = kernel_clock;
    }
    if (timestamp_domain_invalid_) {
        return;
    }
    for (auto& [node, entry] : entries_) {
        static_cast<void>(node);
        if (!entry.receive_progress_valid || timestamp_ns > entry.receive_progress_ns) {
            entry.receive_progress_ns = timestamp_ns;
            entry.receive_progress_valid = true;
        }
        if (!entry.state.position_feedback_fault &&
            positionFeedbackFaulted(entry, TimePoint{})) {
            const bool rejected_samples = entry.discontinuity_started_at.has_value();
            entry.state.position_feedback_fault = true;
            entry.state.position_feedback_fault_cause = rejected_samples
                ? PositionFeedbackFaultCause::position_samples
                : PositionFeedbackFaultCause::verified_feedback_gap;
            const auto origin = rejected_samples
                ? *entry.discontinuity_started_at : entry.last_feedback_ingress_at;
            const TimePoint progress_now{std::chrono::nanoseconds(
                entry.receive_progress_ns)};
            if (progress_now >= origin) {
                entry.state.position_feedback_fault_elapsed_ms =
                    static_cast<std::uint32_t>(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            progress_now - origin).count());
            }
            entry.enable_requested = false;
            if (!rejected_samples) {
                ++verified_feedback_gap_count_;
            }
        }
    }
}

std::uint64_t MotorSession::verifiedFeedbackGapCount() const noexcept {
    return verified_feedback_gap_count_;
}

std::vector<CanFrame> MotorSession::makeTransmitFrames(
    TimePoint now, std::optional<std::array<std::uint8_t, 8>> payload_override) {
    std::vector<CanFrame> frames;
    frames.reserve(entries_.size());

    for (auto& item : entries_) {
        auto& entry = item.second;
        const bool feedback_available =
            isFeedbackOnline(entry, now) ||
            (!entry.config.disable_on_feedback_timeout && entry.has_feedback);
        const bool safe_to_enable =
            !positionFeedbackFaulted(entry, now) &&
            isCommandFresh(entry, now) && feedback_available &&
            entry.state.error_code == 0 && entry.state.error_rank == 0;
        if (!safe_to_enable) {
            entry.enable_requested = false;
        }

        if (!entry.enable_requested) {
            frames.push_back(
                JmcuProtocol::makeSafeDisabledFrame(entry.config.command_id));
            continue;
        }

        const auto frame = JmcuProtocol::encodeCommand(
            entry.config.command_id, entry.command, true);
        if (!frame) {
            entry.enable_requested = false;
            frames.push_back(
                JmcuProtocol::makeSafeDisabledFrame(entry.config.command_id));
            continue;
        }
        frames.push_back(*frame);
    }

    if (payload_override) {
        for (auto& frame : frames) {
            const auto& entry = entries_.at(command_to_node_.at(frame.id));
            // Preserve diagnostic forcing for other states, but a position
            // feedback fault always has priority over the enable-bit override.
            if (!positionFeedbackFaulted(entry, now)) {
                frame.data = *payload_override;
            }
        }
    }
    return frames;
}

bool MotorSession::ingest(const CanFrame& frame, TimePoint now) {
    return ingestDetailed(frame, now) == FeedbackIngestStatus::accepted;
}

FeedbackIngestStatus MotorSession::ingestDetailed(const CanFrame& frame,
                                                   TimePoint now) {
    auto decoded = JmcuProtocol::decodeFeedback(frame);
    if (!decoded) {
        return FeedbackIngestStatus::invalid_frame;
    }

    const auto route = feedback_to_node_.find(frame.id);
    if (route == feedback_to_node_.end()) {
        return FeedbackIngestStatus::unknown_id;
    }

    auto& entry = entries_.at(route->second);

    const bool kernel_clock = frame.receive_timestamp_valid;
    if (timestamp_domain_initialized_ &&
        kernel_timestamp_domain_ != kernel_clock) {
        timestamp_domain_invalid_ = true;
        entry.state.position_feedback_fault = true;
        entry.state.position_feedback_fault_cause =
            PositionFeedbackFaultCause::timestamp_error;
        entry.enable_requested = false;
        return FeedbackIngestStatus::position_discontinuity;
    }
    if (!timestamp_domain_initialized_) {
        timestamp_domain_initialized_ = true;
        kernel_timestamp_domain_ = kernel_clock;
    }
    if (timestamp_domain_invalid_ || (kernel_clock && frame.receive_timestamp_ns == 0)) {
        entry.state.position_feedback_fault = true;
        entry.state.position_feedback_fault_cause =
            PositionFeedbackFaultCause::timestamp_error;
        entry.enable_requested = false;
        return FeedbackIngestStatus::position_discontinuity;
    }
    const TimePoint feedback_now = kernel_clock
        ? TimePoint{std::chrono::nanoseconds(frame.receive_timestamp_ns)}
        : now;
    if (kernel_clock && entry.has_feedback &&
        feedback_now <= entry.last_feedback_ingress_at) {
        entry.state.position_feedback_fault = true;
        entry.state.position_feedback_fault_cause =
            PositionFeedbackFaultCause::timestamp_error;
        entry.enable_requested = false;
        return FeedbackIngestStatus::position_discontinuity;
    }
    if (kernel_clock) {
        const auto progress_ns = entry.receive_progress_valid
            ? entry.receive_progress_ns : frame.receive_timestamp_ns;
        if (progress_ns < frame.receive_timestamp_ns) {
            entry.receive_progress_ns = frame.receive_timestamp_ns;
            entry.receive_progress_valid = true;
        }
    }

    const double raw_position = decoded->position_rad;
    double position_delta = raw_position - entry.state.position_rad;
    double candidate_continuous_position = raw_position;
    bool wrapped_transition = false;
    bool wrap_transition_plausible = true;
    double continuity_dt = 0.0;
    double continuity_allowed_delta = 0.0;
    if (entry.config.feedback_continuity_enabled && entry.has_feedback) {
        continuity_dt = std::clamp(
            std::chrono::duration<double>(feedback_now - entry.last_feedback_ingress_at).count(),
            0.0, std::chrono::duration<double>(
                entry.config.position_discontinuity_timeout).count());
        continuity_allowed_delta = entry.config.max_feedback_velocity_rad_s *
            continuity_dt + entry.config.feedback_position_margin_rad;
    }
    const auto record_rejected_position = [&](
        PositionFeedbackRejectReason reason, double delta, double allowed_delta) {
        auto& diagnostic = entry.state.position_feedback_diagnostic;
        const auto timestamp_ns = kernel_clock ? frame.receive_timestamp_ns : 0U;
        if (diagnostic.rejected_samples == 0U) {
            diagnostic.reason = reason;
            diagnostic.first_timestamp_ns = timestamp_ns;
            diagnostic.first_raw_position_rad = raw_position;
            diagnostic.trusted_position_rad = entry.state.position_rad;
        }
        diagnostic.latest_reason = reason;
        ++diagnostic.rejected_samples;
        diagnostic.last_timestamp_ns = timestamp_ns;
        diagnostic.last_raw_position_rad = raw_position;
        diagnostic.delta_rad = delta;
        diagnostic.allowed_delta_rad = allowed_delta;
        diagnostic.dt_ms = continuity_dt * 1000.0;
        diagnostic.raw_velocity_rad_s = decoded->velocity_rad_s;
        diagnostic.initial_min_rad = entry.config.position_unwrap_initial_min_rad;
        diagnostic.initial_max_rad = entry.config.position_unwrap_initial_max_rad;
        diagnostic.wrap_period_rad = entry.config.position_wrap_period_rad;
    };
    if (entry.config.position_unwrap_enabled) {
        const auto& unwrap = entry.position_unwrap;
        if (unwrap.initialized) {
            position_delta = raw_position - unwrap.raw_last;
            const double half_period = entry.config.position_wrap_period_rad * 0.5;
            if (position_delta > half_period) {
                position_delta -= entry.config.position_wrap_period_rad;
                wrapped_transition = true;
            } else if (position_delta < -half_period) {
                position_delta += entry.config.position_wrap_period_rad;
                wrapped_transition = true;
            }
            if (wrapped_transition &&
                entry.config.position_wrap_velocity_validation_enabled &&
                entry.config.feedback_continuity_enabled && entry.has_feedback) {
                // Treat a period-sized delta as a real wrap only when both raw
                // samples are near opposite boundaries and measured velocity
                // agrees with the unwrapped displacement. A 2-pi encoder
                // offset that also mimics valid motion is inherently
                // indistinguishable from a real wrap using this sensor alone.
                constexpr double kJmcuPositionPeriodRad = 25.001525972;
                const double position_resolution = kJmcuPositionPeriodRad / 16384.0;
                const double boundary_tolerance = continuity_allowed_delta +
                    3.0 * position_resolution;
                const double previous_boundary_distance =
                    half_period - std::abs(unwrap.raw_last);
                const double current_boundary_distance =
                    half_period - std::abs(raw_position);
                const double expected_delta = 0.5 *
                    (entry.state.velocity_rad_s + decoded->velocity_rad_s) * continuity_dt;
                const double wrap_tolerance =
                    entry.config.feedback_position_margin_rad +
                    3.0 * position_resolution;
                const bool direction_consistent =
                    std::abs(position_delta) <= 3.0 * position_resolution ||
                    std::abs(expected_delta) <= 3.0 * position_resolution ||
                    position_delta * expected_delta > 0.0;
                wrap_transition_plausible =
                    previous_boundary_distance >= 0.0 &&
                    current_boundary_distance >= 0.0 &&
                    previous_boundary_distance <= boundary_tolerance &&
                    current_boundary_distance <= boundary_tolerance &&
                    std::abs(position_delta) <= continuity_allowed_delta &&
                    direction_consistent &&
                    std::abs(position_delta - expected_delta) <= wrap_tolerance;
            }
            candidate_continuous_position = unwrap.continuous_position + position_delta;
        } else if (entry.config.position_unwrap_initial_range_enabled) {
            const double period = entry.config.position_wrap_period_rad;
            constexpr double kTurnBoundaryTolerance = 1.0e-9;
            const double first_turn = std::ceil(
                (entry.config.position_unwrap_initial_min_rad - raw_position) / period -
                kTurnBoundaryTolerance);
            const double last_turn = std::floor(
                (entry.config.position_unwrap_initial_max_rad - raw_position) / period +
                kTurnBoundaryTolerance);
            if (!std::isfinite(first_turn) || !std::isfinite(last_turn) ||
                first_turn != last_turn) {
                // The initial single-turn sample cannot be mapped to exactly
                // one configured leg position. Keep the feedback untrusted
                // and fail closed instead of guessing its revolution count.
                decoded->position_feedback_fault = true;
                decoded->received_at = now;
                decoded->online = true;
                record_rejected_position(
                    PositionFeedbackRejectReason::initial_unwrap_range,
                    position_delta, 0.0);
                decoded->position_feedback_diagnostic =
                    entry.state.position_feedback_diagnostic;
                entry.state = *decoded;
                entry.state.position_feedback_fault_cause =
                    PositionFeedbackFaultCause::position_samples;
                entry.has_feedback = true;
                entry.last_feedback_ingress_at = feedback_now;
                entry.enable_requested = false;
                return FeedbackIngestStatus::position_discontinuity;
            }
            candidate_continuous_position = raw_position + first_turn * period;
        }
        decoded->position_rad = candidate_continuous_position;
    }

    // Once the deadline is reached, even a returning normal frame cannot
    // clear the fault. Recovery requires an explicit runtime reset/restart.
    if (positionFeedbackFaulted(entry, now)) {
        entry.state.position_feedback_fault = true;
        entry.state.position_feedback_fault_cause =
            entry.discontinuity_started_at
                ? PositionFeedbackFaultCause::position_samples
                : PositionFeedbackFaultCause::verified_feedback_gap;
        entry.enable_requested = false;
        return FeedbackIngestStatus::position_discontinuity;
    }

    if (entry.config.feedback_continuity_enabled && entry.has_feedback) {
        const double dt = continuity_dt;
        if (entry.config.position_unwrap_enabled && entry.discontinuity_started_at) {
            // A wheel may legitimately move farther between accepted samples
            // after a rejected spike. Permit an immediate single-frame return;
            // longer pending intervals require two consecutive samples on the
            // trajectory predicted from trusted position and measured velocity.
            // Elapsed time alone must never make a persistent offset acceptable.
            const double pending_sample_dt = std::max(
                0.0, std::chrono::duration<double>(
                    feedback_now - entry.discontinuity_last_sample_at).count());
            const double interval_average_velocity = 0.5 *
                (entry.discontinuity_last_velocity_rad_s + decoded->velocity_rad_s);
            const double expected_delta = entry.discontinuity_expected_delta +
                interval_average_velocity * pending_sample_dt;
            const double position_resolution =
                entry.config.position_wrap_period_rad / 16384.0;
            const double nominal_sample_period =
                std::chrono::duration<double>(
                    entry.config.position_feedback_pending_timeout).count() / 2.0;
            const double recovery_tolerance = std::min(
                entry.config.feedback_position_margin_rad,
                std::max(3.0 * position_resolution,
                         0.25 * std::abs(interval_average_velocity) *
                             nominal_sample_period));
            const auto pending_age = feedback_now - *entry.discontinuity_started_at;
            const bool immediate_recovery_within_first_gate =
                pending_age <= entry.config.position_feedback_pending_timeout &&
                std::abs(position_delta) <= entry.discontinuity_allowed_delta;
            const bool follows_trusted_velocity_trajectory =
                std::isfinite(expected_delta) &&
                std::abs(position_delta - expected_delta) <= recovery_tolerance;
            entry.discontinuity_expected_delta = expected_delta;
            entry.discontinuity_last_velocity_rad_s = decoded->velocity_rad_s;
            entry.discontinuity_last_sample_at = feedback_now;
            if (wrapped_transition &&
                entry.config.position_wrap_velocity_validation_enabled &&
                !wrap_transition_plausible) {
                entry.discontinuity_recovery_count = 0U;
                record_rejected_position(
                    PositionFeedbackRejectReason::implausible_wrap,
                    position_delta, continuity_allowed_delta);
                return FeedbackIngestStatus::position_discontinuity;
            }
            if (immediate_recovery_within_first_gate ||
                follows_trusted_velocity_trajectory) {
                ++entry.discontinuity_recovery_count;
                const std::uint8_t required_recovery_samples =
                    pending_age <= entry.config.position_feedback_pending_timeout ? 1U : 2U;
                if (entry.discontinuity_recovery_count < required_recovery_samples) {
                    record_rejected_position(
                        PositionFeedbackRejectReason::recovery_confirmation,
                        position_delta - expected_delta, recovery_tolerance);
                    return FeedbackIngestStatus::position_discontinuity;
                }
            } else {
                entry.discontinuity_recovery_count = 0U;
                record_rejected_position(
                    PositionFeedbackRejectReason::recovery_mismatch,
                    position_delta - expected_delta, recovery_tolerance);
                return FeedbackIngestStatus::position_discontinuity;
            }
        } else {
            const double allowed_delta = entry.discontinuity_started_at ?
                entry.discontinuity_allowed_delta :
                entry.config.max_feedback_velocity_rad_s * dt +
                    entry.config.feedback_position_margin_rad;
            if (!wrap_transition_plausible || std::abs(position_delta) > allowed_delta) {
                if (!entry.discontinuity_started_at) {
                    entry.discontinuity_started_at = feedback_now;
                    entry.discontinuity_allowed_delta = allowed_delta;
                    entry.discontinuity_recovery_count = 0U;
                    entry.discontinuity_expected_delta = 0.5 *
                        (entry.state.velocity_rad_s + decoded->velocity_rad_s) * dt;
                    entry.discontinuity_last_velocity_rad_s = decoded->velocity_rad_s;
                    entry.discontinuity_last_sample_at = feedback_now;
                }
                record_rejected_position(
                    !wrap_transition_plausible ?
                      PositionFeedbackRejectReason::implausible_wrap :
                      PositionFeedbackRejectReason::step_exceeds_limit,
                    position_delta, allowed_delta);
                return FeedbackIngestStatus::position_discontinuity;
            }
        }
    }

    entry.discontinuity_started_at.reset();
    entry.discontinuity_recovery_count = 0U;
    entry.discontinuity_expected_delta = 0.0;
    entry.discontinuity_last_velocity_rad_s = 0.0;
    entry.discontinuity_last_sample_at = TimePoint{};
    entry.state = *decoded;
    entry.state.received_at = now;
    entry.state.online = true;
    entry.has_feedback = true;
    entry.last_feedback_ingress_at = feedback_now;
    if (entry.config.position_unwrap_enabled) {
        entry.position_unwrap.raw_last = raw_position;
        entry.position_unwrap.continuous_position = decoded->position_rad;
        entry.position_unwrap.initialized = true;
    }
    if (entry.state.error_code != 0 || entry.state.error_rank != 0) {
        entry.enable_requested = false;
    }
    return FeedbackIngestStatus::accepted;
}

std::optional<MotorState> MotorSession::getState(std::uint8_t node,
                                                  TimePoint now) const {
    const auto found = entries_.find(node);
    if (found == entries_.end()) {
        return std::nullopt;
    }

    auto state = found->second.state;
    state.online = isFeedbackOnline(found->second, now);
    state.position_feedback_fault = positionFeedbackFaulted(found->second, now);
    state.position_feedback_pending = positionFeedbackPending(found->second, now);
    if (state.position_feedback_fault &&
        state.position_feedback_fault_cause == PositionFeedbackFaultCause::none) {
        const auto& entry = found->second;
        state.position_feedback_fault_cause = entry.discontinuity_started_at
            ? PositionFeedbackFaultCause::position_samples
            : PositionFeedbackFaultCause::verified_feedback_gap;
        const TimePoint progress_now = entry.receive_progress_valid
            ? TimePoint{std::chrono::nanoseconds(entry.receive_progress_ns)} : now;
        const auto origin = entry.discontinuity_started_at.value_or(
            entry.last_feedback_ingress_at);
        if (progress_now >= origin) {
            state.position_feedback_fault_elapsed_ms = static_cast<std::uint32_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    progress_now - origin).count());
        }
    }
    return state;
}

std::vector<std::pair<std::uint8_t, MotorState>> MotorSession::stateSnapshot(
    TimePoint now) const {
    std::vector<std::pair<std::uint8_t, MotorState>> snapshot;
    snapshot.reserve(entries_.size());
    for (const auto& [node, entry] : entries_) {
        auto state = entry.state;
        state.online = isFeedbackOnline(entry, now);
        state.position_feedback_fault = positionFeedbackFaulted(entry, now);
        state.position_feedback_pending = positionFeedbackPending(entry, now);
        if (state.position_feedback_fault &&
            state.position_feedback_fault_cause == PositionFeedbackFaultCause::none) {
            state.position_feedback_fault_cause = entry.discontinuity_started_at
                ? PositionFeedbackFaultCause::position_samples
                : PositionFeedbackFaultCause::verified_feedback_gap;
            const TimePoint progress_now = entry.receive_progress_valid
                ? TimePoint{std::chrono::nanoseconds(entry.receive_progress_ns)} : now;
            const auto origin = entry.discontinuity_started_at.value_or(
                entry.last_feedback_ingress_at);
            if (progress_now >= origin) {
                state.position_feedback_fault_elapsed_ms = static_cast<std::uint32_t>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        progress_now - origin).count());
            }
        }
        snapshot.emplace_back(node, state);
    }
    return snapshot;
}

bool MotorSession::positionFeedbackFaulted(const Entry& entry, TimePoint now) {
    if (entry.state.position_feedback_fault) {
        return true;
    }
    const TimePoint progress_now = entry.receive_progress_valid
        ? TimePoint{std::chrono::nanoseconds(entry.receive_progress_ns)} : now;
    if (entry.discontinuity_started_at) {
        return progress_now >= *entry.discontinuity_started_at &&
               progress_now - *entry.discontinuity_started_at >=
                   entry.config.position_discontinuity_timeout;
    }
    // A wrapped angle cannot reveal how many turns occurred if wheel feedback
    // is absent too long. Fault at the continuity deadline before accepting an
    // ambiguous return sample. Pending position anomalies retain their own
    // timer, measured from the first rejected sample above.
    return entry.config.position_unwrap_enabled &&
           entry.config.feedback_continuity_enabled && entry.has_feedback &&
           progress_now >= entry.last_feedback_ingress_at &&
           progress_now - entry.last_feedback_ingress_at >=
               entry.config.position_discontinuity_timeout;
}

bool MotorSession::positionFeedbackPending(const Entry& entry, TimePoint now) {
    if (positionFeedbackFaulted(entry, now)) {
        return false;
    }
    const TimePoint progress_now = entry.receive_progress_valid
        ? TimePoint{std::chrono::nanoseconds(entry.receive_progress_ns)} : now;
    if (entry.discontinuity_started_at) {
        return true;
    }
    return entry.config.position_unwrap_enabled &&
           entry.config.feedback_continuity_enabled && entry.has_feedback &&
           progress_now >= entry.last_feedback_ingress_at &&
           progress_now - entry.last_feedback_ingress_at >=
               entry.config.position_feedback_pending_timeout;
}

bool MotorSession::isFeedbackOnline(const Entry& entry, TimePoint now) {
    return entry.has_feedback && now >= entry.state.received_at &&
           now - entry.state.received_at <= entry.config.feedback_timeout;
}

bool MotorSession::isCommandFresh(const Entry& entry, TimePoint now) {
    return entry.has_command && now >= entry.command_updated_at &&
           now - entry.command_updated_at <= entry.config.command_timeout;
}

}  // namespace motor_control
