#include <motor_control/motor_bus.hpp>

#include <chrono>
#include <exception>
#include <utility>
#include <vector>

namespace motor_control {
namespace {

constexpr auto kReceiveTimeout = std::chrono::milliseconds(5);

}  // namespace

MotorBus::MotorBus(std::unique_ptr<ICanTransport> transport)
    : transport_(std::move(transport)) {}

MotorBus::~MotorBus() {
    close();
}

bool MotorBus::addMotor(const MotorConfig& config) {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!transport_ || running_.load() || transport_->isOpen()) {
        return false;
    }
    std::lock_guard<std::mutex> session_lock(session_mutex_);
    return session_.addMotor(config);
}

CanIoStatus MotorBus::open(const CanConfig& config) {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!transport_) {
        setLastError("CAN transport is not configured");
        return CanIoStatus::error;
    }
    if (running_.load() || transport_->isOpen()) {
        setLastError("motor bus is already open");
        return CanIoStatus::error;
    }
    if (config.transmit_period.count() <= 0) {
        setLastError("CAN transmit period must be positive");
        return CanIoStatus::error;
    }
    transmit_period_ = config.transmit_period;
    interface_name_ = config.interface_name;

    {
        std::lock_guard<std::mutex> error_lock(error_mutex_);
        last_error_.clear();
    }
    {
        std::lock_guard<std::mutex> session_lock(session_mutex_);
        session_.resetRuntimeState();
    }
    transmitted_frames_.store(0);
    received_frames_.store(0);
    accepted_feedback_.store(0);
    discontinuous_feedback_.store(0);
    unknown_frames_.store(0);
    malformed_frames_.store(0);
    transport_errors_.store(0);
    worker_exceptions_.store(0);

    const auto status = transport_->open(config);
    if (status != CanIoStatus::ok) {
        setLastError(transport_->lastError());
        return status;
    }

    running_.store(true);
    try {
        transmit_thread_ = std::thread(&MotorBus::transmitLoop, this);
        receive_thread_ = std::thread(&MotorBus::receiveLoop, this);
    } catch (const std::exception& error) {
        {
            std::lock_guard<std::mutex> wait_lock(transmit_wait_mutex_);
            running_.store(false);
        }
        transmit_wait_.notify_all();
        transport_->close();
        if (transmit_thread_.joinable()) {
            transmit_thread_.join();
        }
        setLastError(error.what());
        return CanIoStatus::error;
    }

    return CanIoStatus::ok;
}

void MotorBus::close() noexcept {
    std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
    if (!transport_) {
        return;
    }
    const auto record_close_error = [this](const char* message) noexcept {
        try {
            setLastError(message);
        } catch (...) {
        }
    };

    {
        std::lock_guard<std::mutex> wait_lock(transmit_wait_mutex_);
        running_.store(false);
    }
    transmit_wait_.notify_all();
    if (transmit_thread_.joinable()) {
        transmit_thread_.join();
    }

    std::vector<CanFrame> safe_frames;
    try {
        std::lock_guard<std::mutex> session_lock(session_mutex_);
        session_.disableAll();
        safe_frames = session_.makeTransmitFrames(Clock::now());
    } catch (const std::exception& error) {
        ++worker_exceptions_;
        record_close_error(error.what());
    } catch (...) {
        ++worker_exceptions_;
        record_close_error("unable to construct final disabled CAN frames");
    }
    if (transport_->isOpen()) {
        for (const auto& frame : safe_frames) {
            try {
                const auto sent_at = Clock::now();
                const auto status = transport_->send(frame);
                observeTransmit(frame, status, sent_at);
                if (status == CanIoStatus::ok) {
                    ++transmitted_frames_;
                } else if (status == CanIoStatus::error) {
                    ++transport_errors_;
                    setLastError(transport_->lastError());
                }
            } catch (const std::exception& error) {
                ++worker_exceptions_;
                record_close_error(error.what());
            } catch (...) {
                ++worker_exceptions_;
                record_close_error(
                    "unknown exception while sending final disabled frame");
            }
        }
    }

    transport_->close();
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }
    {
        std::lock_guard<std::mutex> session_lock(session_mutex_);
        session_.resetRuntimeState();
    }
}

bool MotorBus::setCommand(std::uint8_t node, const MotorCommand& command) {
    if (!running_.load()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!running_.load()) {
        return false;
    }
    return session_.setCommand(node, command, Clock::now());
}

bool MotorBus::setCommands(const std::vector<CommandUpdate>& commands) {
    if (!running_.load() || commands.empty()) {
        return false;
    }
    std::vector<std::pair<std::uint8_t, MotorCommand>> updates;
    updates.reserve(commands.size());
    for (const auto& update : commands) {
        updates.emplace_back(update.node, update.command);
    }
    std::lock_guard<std::mutex> lock(session_mutex_);
    return running_.load() && session_.setCommands(updates, Clock::now());
}

bool MotorBus::enable(std::uint8_t node) {
    if (!running_.load()) {
        return false;
    }
    std::lock_guard<std::mutex> lock(session_mutex_);
    if (!running_.load()) {
        return false;
    }
    return session_.requestEnable(node, Clock::now());
}

bool MotorBus::disable(std::uint8_t node) {
    std::lock_guard<std::mutex> lock(session_mutex_);
    return session_.requestDisable(node);
}

void MotorBus::disableAll() {
    std::lock_guard<std::mutex> lock(session_mutex_);
    session_.disableAll();
}

void MotorBus::setTransmitPayloadOverride(
    std::optional<std::array<std::uint8_t, 8>> payload) {
    std::lock_guard<std::mutex> lock(session_mutex_);
    transmit_payload_override_ = std::move(payload);
}

void MotorBus::setTransmitObserver(CanTransmitObserver observer) {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (running_.load()) {
        return;
    }
    transmit_observer_ = std::move(observer);
}

void MotorBus::observeTransmit(
    const CanFrame& frame, CanIoStatus status,
    std::chrono::steady_clock::time_point sent_at) noexcept {
    if (!transmit_observer_) {
        return;
    }
    try {
        transmit_observer_(interface_name_, frame, status, sent_at);
    } catch (...) {
        // Diagnostics must never stop the CAN transmit worker.
    }
}

std::optional<MotorState> MotorBus::getState(std::uint8_t node) const {
    std::lock_guard<std::mutex> lock(session_mutex_);
    return session_.getState(node, Clock::now());
}

std::vector<MotorBus::StateSnapshotEntry> MotorBus::stateSnapshot() const {
    std::lock_guard<std::mutex> lock(session_mutex_);
    const auto states = session_.stateSnapshot(Clock::now());
    std::vector<StateSnapshotEntry> snapshot;
    snapshot.reserve(states.size());
    for (const auto& [node, state] : states) {
        snapshot.push_back(StateSnapshotEntry{node, state});
    }
    return snapshot;
}

std::string MotorBus::lastError() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    if (!last_error_.empty()) {
        return last_error_;
    }
    return transport_ ? transport_->lastError() : "CAN transport is not configured";
}

MotorBusStatistics MotorBus::statistics() const noexcept {
    MotorBusStatistics result{};
    result.transmitted_frames = transmitted_frames_.load();
    result.received_frames = received_frames_.load();
    result.accepted_feedback = accepted_feedback_.load();
    result.discontinuous_feedback = discontinuous_feedback_.load();
    result.rejected_position_samples = discontinuous_feedback_.load();
    result.unknown_frames = unknown_frames_.load();
    result.malformed_frames = malformed_frames_.load();
    result.transport_errors = transport_errors_.load();
    result.worker_exceptions = worker_exceptions_.load();
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        result.verified_feedback_gaps = session_.verifiedFeedbackGapCount();
    }
    if (transport_) {
        const auto transport_statistics = transport_->statistics();
        result.malformed_frames +=
            transport_statistics.malformed_receive_frames;
        result.dropped_frames = transport_statistics.dropped_receive_frames;
        result.receive_timestamp_errors =
            transport_statistics.receive_timestamp_errors;
    }
    return result;
}

MotorBusHealth MotorBus::health() const noexcept {
    MotorBusHealth result{};
    result.running = running_.load();
    result.transport_open = transport_ && transport_->isOpen();
    result.statistics = statistics();
    return result;
}

void MotorBus::transmitLoop() {
    try {
        auto next = Clock::now();
        while (running_.load()) {
            std::vector<CanFrame> frames;
            {
                std::lock_guard<std::mutex> lock(session_mutex_);
                frames = session_.makeTransmitFrames(Clock::now(), transmit_payload_override_);
            }

            if (!frames.empty()) {
                const auto cycle_start = next;
                const auto slot =
                    std::chrono::duration_cast<Clock::duration>(
                        transmit_period_) /
                    frames.size();

                for (std::size_t index = 0; index < frames.size(); ++index) {
                    {
                        std::unique_lock<std::mutex> wait_lock(transmit_wait_mutex_);
                        if (transmit_wait_.wait_until(wait_lock, cycle_start + slot * index,
                                                     [this] { return !running_.load(); })) {
                            return;
                        }
                    }

                    const auto& frame = frames[index];
                    const auto sent_at = Clock::now();
                    const auto status = transport_->send(frame);
                    observeTransmit(frame, status, sent_at);
                    if (status != CanIoStatus::ok) {
                        if (status != CanIoStatus::closed || running_.load()) {
                            ++transport_errors_;
                            setRuntimeError(transport_->lastError());
                        }
                        return;
                    }
                    ++transmitted_frames_;
                }
            }

            next += transmit_period_;
            {
                std::unique_lock<std::mutex> wait_lock(transmit_wait_mutex_);
                if (transmit_wait_.wait_until(wait_lock, next,
                                             [this] { return !running_.load(); })) {
                    return;
                }
            }
            if (Clock::now() > next + transmit_period_) {
                next = Clock::now();
            }
        }
    } catch (const std::exception& error) {
        ++worker_exceptions_;
        setRuntimeError(error.what());
    } catch (...) {
        ++worker_exceptions_;
        setRuntimeError("unknown exception in CAN transmit thread");
    }
}

void MotorBus::receiveLoop() {
    try {
        while (running_.load()) {
            CanFrame frame{};
            const auto status = transport_->receive(frame, kReceiveTimeout);
            if (status == CanIoStatus::ok) {
                ++received_frames_;
                FeedbackIngestStatus ingest_status{};
                {
                    std::lock_guard<std::mutex> lock(session_mutex_);
                    if (frame.receive_timestamp_valid) {
                        session_.observeReceiveProgress(frame.receive_timestamp_ns,
                                                        true);
                    }
                    ingest_status = session_.ingestDetailed(frame, Clock::now());
                }
                if (ingest_status == FeedbackIngestStatus::accepted) {
                    ++accepted_feedback_;
                } else if (ingest_status ==
                           FeedbackIngestStatus::position_discontinuity) {
                    ++discontinuous_feedback_;
                } else if (ingest_status == FeedbackIngestStatus::unknown_id) {
                    ++unknown_frames_;
                } else {
                    ++malformed_frames_;
                }
            } else if (status == CanIoStatus::timeout) {
                const auto progress_ns = transport_->receiveProgressTimestampNs();
                if (progress_ns != 0) {
                    std::lock_guard<std::mutex> lock(session_mutex_);
                    session_.observeReceiveProgress(progress_ns, true);
                }
                continue;
            } else if (status == CanIoStatus::closed && !running_.load()) {
                return;
            } else {
                ++transport_errors_;
                setRuntimeError(transport_->lastError());
                return;
            }
        }
    } catch (const std::exception& error) {
        ++worker_exceptions_;
        setRuntimeError(error.what());
    } catch (...) {
        ++worker_exceptions_;
        setRuntimeError("unknown exception in CAN receive thread");
    }
}

void MotorBus::setLastError(const std::string& message) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_ = message.empty() ? "CAN transport error" : message;
}

void MotorBus::setRuntimeError(const std::string& message) {
    setLastError(message);
    running_.store(false);
}

}  // namespace motor_control
