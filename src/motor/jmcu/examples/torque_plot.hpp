#pragma once

#include <algorithm>
#include <cstddef>
#include <memory>
#include <mutex>
#include <vector>

namespace motor_control::examples {

struct TorqueSample {
    double time_s{0.0};
    double torque_nm{0.0};
};

class TorqueSampleBuffer {
public:
    explicit TorqueSampleBuffer(double window_seconds)
        : window_seconds_(window_seconds) {}

    void append(double time_s, double torque_nm) {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.push_back(TorqueSample{time_s, torque_nm});
        if (window_seconds_ <= 0.0) {
            return;
        }
        const double oldest_time = time_s - window_seconds_;
        const auto first_kept = std::lower_bound(
            samples_.begin(), samples_.end(), oldest_time,
            [](const TorqueSample& sample, double threshold) {
                return sample.time_s < threshold;
            });
        samples_.erase(samples_.begin(), first_kept);
    }

    std::vector<TorqueSample> snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_;
    }

private:
    double window_seconds_;
    mutable std::mutex mutex_;
    std::vector<TorqueSample> samples_;
};

class TorquePlotWindow {
public:
    TorquePlotWindow();
    ~TorquePlotWindow();

    TorquePlotWindow(const TorquePlotWindow&) = delete;
    TorquePlotWindow& operator=(const TorquePlotWindow&) = delete;

    bool start();
    void append(double time_s, double torque_nm);
    bool closeRequested() const;
    void stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace motor_control::examples
