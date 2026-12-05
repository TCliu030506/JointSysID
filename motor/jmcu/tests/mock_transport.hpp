#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <motor_control/can_transport.hpp>

class MockTransport final : public motor_control::ICanTransport {
public:
    motor_control::CanIoStatus open(const motor_control::CanConfig&) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (open_status_ != motor_control::CanIoStatus::ok) {
            error_ = "configured open failure";
            return open_status_;
        }
        open_ = true;
        condition_.notify_all();
        return motor_control::CanIoStatus::ok;
    }

    motor_control::CanIoStatus send(
        const motor_control::CanFrame& frame) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (throw_on_send_) {
            throw std::runtime_error("configured send exception");
        }
        if (!open_) {
            return motor_control::CanIoStatus::closed;
        }
        if (send_status_ != motor_control::CanIoStatus::ok) {
            error_ = "configured send failure";
            return send_status_;
        }
        sent_.push_back(frame);
        sent_at_.push_back(std::chrono::steady_clock::now());
        condition_.notify_all();
        return motor_control::CanIoStatus::ok;
    }

    motor_control::CanIoStatus receive(
        motor_control::CanFrame& frame,
        std::chrono::milliseconds timeout) override {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!condition_.wait_for(lock, timeout, [this] {
                return !open_ || !received_.empty();
            })) {
            return motor_control::CanIoStatus::timeout;
        }
        if (!open_) {
            return motor_control::CanIoStatus::closed;
        }
        frame = received_.front();
        received_.pop_front();
        return motor_control::CanIoStatus::ok;
    }

    void close() noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        open_ = false;
        condition_.notify_all();
    }

    bool isOpen() const noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        return open_;
    }

    std::string lastError() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return error_;
    }

    std::uint64_t receiveProgressTimestampNs() const noexcept override {
        std::lock_guard<std::mutex> lock(mutex_);
        return receive_progress_timestamp_ns_;
    }

    void setReceiveProgressTimestampNs(std::uint64_t value) {
        std::lock_guard<std::mutex> lock(mutex_);
        receive_progress_timestamp_ns_ = value;
    }

    void queueReceive(const motor_control::CanFrame& frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        received_.push_back(frame);
        condition_.notify_all();
    }

    bool waitForSentCount(std::size_t count,
                          std::chrono::milliseconds timeout) const {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this, count] {
            return sent_.size() >= count;
        });
    }

    std::vector<motor_control::CanFrame> sent() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sent_;
    }

    std::vector<std::chrono::steady_clock::time_point> sentAt() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return sent_at_;
    }

    bool lastSentIsDisabled() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return !sent_.empty() && (sent_.back().data[0] & 0x80) == 0;
    }

    void setOpenStatus(motor_control::CanIoStatus status) {
        std::lock_guard<std::mutex> lock(mutex_);
        open_status_ = status;
    }

    void setSendStatus(motor_control::CanIoStatus status) {
        std::lock_guard<std::mutex> lock(mutex_);
        send_status_ = status;
    }

    void setThrowOnSend(bool value) {
        std::lock_guard<std::mutex> lock(mutex_);
        throw_on_send_ = value;
    }

private:
    mutable std::mutex mutex_;
    mutable std::condition_variable condition_;
    bool open_{false};
    motor_control::CanIoStatus open_status_{motor_control::CanIoStatus::ok};
    motor_control::CanIoStatus send_status_{motor_control::CanIoStatus::ok};
    bool throw_on_send_{false};
    std::string error_;
    std::vector<motor_control::CanFrame> sent_;
    std::vector<std::chrono::steady_clock::time_point> sent_at_;
    std::deque<motor_control::CanFrame> received_;
    std::uint64_t receive_progress_timestamp_ns_{0};
};
