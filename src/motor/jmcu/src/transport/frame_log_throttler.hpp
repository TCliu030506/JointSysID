#pragma once

#include <chrono>
#include <cstdint>

namespace motor_control {

class FrameLogThrottler {
public:
    struct Decision {
        bool should_log{false};
        std::uint64_t frame_count{0};
    };

    Decision record(std::chrono::steady_clock::time_point now) {
        if (!started_) {
            started_ = true;
            last_log_time_ = now;
            return {true, 1};
        }

        ++frames_since_last_log_;
        if (now - last_log_time_ < kLogInterval) {
            return {};
        }

        const auto frame_count = frames_since_last_log_;
        frames_since_last_log_ = 0;
        last_log_time_ = now;
        return {true, frame_count};
    }

    void reset() {
        started_ = false;
        frames_since_last_log_ = 0;
    }

private:
    static constexpr std::chrono::seconds kLogInterval{1};

    bool started_{false};
    std::chrono::steady_clock::time_point last_log_time_{};
    std::uint64_t frames_since_last_log_{0};
};

}  // namespace motor_control
