#include "kvaser_transport.hpp"
#include "kvaser_worker_iteration.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

#include <canlib.h>

namespace motor_control {
namespace {

constexpr unsigned long kTraceTickUs = 10;
constexpr auto kIdleWait = std::chrono::milliseconds(1);
constexpr unsigned long kTransmitCompletionTimeoutMilliseconds = 10;
constexpr std::size_t kMaxReceiveQueueDepth = 1024;

std::string statusText(canStatus status) {
    std::array<char, 256> buffer{};
    if (canGetErrorText(status, buffer.data(),
                        static_cast<unsigned int>(buffer.size())) == canOK) {
        return buffer.data();
    }
    return "Kvaser CANlib error " + std::to_string(status);
}

}  // namespace

struct KvaserTransport::Impl {
    struct SendRequest {
        explicit SendRequest(const CanFrame& value) : frame(value) {}

        CanFrame frame;
        std::mutex mutex;
        std::condition_variable condition;
        bool complete{false};
        CanIoStatus status{CanIoStatus::error};
    };

    mutable std::mutex mutex;
    std::condition_variable condition;
    std::deque<std::shared_ptr<SendRequest>> pending_sends;
    std::shared_ptr<SendRequest> active_send;
    std::deque<CanFrame> received_frames;
    std::thread worker;
    std::atomic<bool> open{false};
    std::atomic<std::uint64_t> malformed_receive_frames{0};
    std::atomic<std::uint64_t> dropped_receive_frames{0};
    bool start_complete{false};
    bool stop_requested{false};
    bool failed{false};
    int channel{0};
    CanTimingSink timing_sink;
    canHandle worker_handle{-1};
    std::string error;

    void setErrorLocked(const std::string& message) {
        error = message.empty() ? "Kvaser CANlib error" : message;
        failed = true;
    }

    void completeRequest(const std::shared_ptr<SendRequest>& request,
                         CanIoStatus status) {
        {
            std::lock_guard<std::mutex> lock(request->mutex);
            request->status = status;
            request->complete = true;
        }
        request->condition.notify_one();
    }

    void failPendingSends() {
        std::deque<std::shared_ptr<SendRequest>> requests;
        {
            std::lock_guard<std::mutex> lock(mutex);
            requests.swap(pending_sends);
        }
        for (const auto& request : requests) {
            completeRequest(request, CanIoStatus::error);
        }
    }

    void recoverFromWorkerException(const char* message) noexcept {
        if (worker_handle >= 0) {
            static_cast<void>(canBusOff(worker_handle));
            static_cast<void>(canClose(worker_handle));
            worker_handle = -1;
        }

        std::shared_ptr<SendRequest> request;
        try {
            std::lock_guard<std::mutex> lock(mutex);
            request = active_send;
            active_send.reset();
            failed = true;
            open.store(false);
            start_complete = true;
            try {
                error = message;
            } catch (...) {
            }
        } catch (...) {
            open.store(false);
        }
        try {
            if (request) {
                completeRequest(request, CanIoStatus::error);
            }
            failPendingSends();
        } catch (...) {
            // The worker is already failing; notification below remains
            // best-effort if synchronization itself is no longer usable.
        }
        try {
            condition.notify_all();
        } catch (...) {
        }
    }

    void runCanlib() {
        canInitializeLibrary();
        worker_handle = canOpenChannel(channel, canOPEN_ACCEPT_VIRTUAL);
        if (worker_handle < 0) {
            std::lock_guard<std::mutex> lock(mutex);
            setErrorLocked(statusText(static_cast<canStatus>(worker_handle)));
            worker_handle = -1;
            start_complete = true;
            condition.notify_all();
            return;
        }

        if (timing_sink) {
            unsigned long resolution = kTraceTickUs;
            unsigned long tx_ack = 1;
            auto status = canIoCtl(worker_handle, canIOCTL_SET_TIMER_SCALE, &resolution, sizeof(resolution));
            if (status == canOK)
                status = canIoCtl(worker_handle, canIOCTL_SET_TXACK, &tx_ack, sizeof(tx_ack));
            if (status != canOK) {
                canClose(worker_handle);
                worker_handle = -1;
                std::lock_guard<std::mutex> lock(mutex);
                setErrorLocked("Kvaser timing trace setup: " + statusText(status));
                start_complete = true;
                condition.notify_all();
                return;
            }
        }

        canStatus status = canSetBusParams(worker_handle, canBITRATE_1M,
                                           0, 0, 0, 0, 0);
        if (status == canOK) {
            status = canBusOn(worker_handle);
        }
        if (status != canOK) {
            canClose(worker_handle);
            worker_handle = -1;
            std::lock_guard<std::mutex> lock(mutex);
            setErrorLocked(statusText(status));
            start_complete = true;
            condition.notify_all();
            return;
        }

        {
            std::lock_guard<std::mutex> lock(mutex);
            open.store(true);
            start_complete = true;
        }
        condition.notify_all();

        for (;;) {
            std::shared_ptr<SendRequest> request;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (!pending_sends.empty()) {
                    request = pending_sends.front();
                    pending_sends.pop_front();
                    active_send = request;
                } else if (stop_requested) {
                    break;
                }
            }

            bool iteration_failed = false;
            bool received_any = false;
            detail::runKvaserWorkerIteration(
                request != nullptr,
                [this, &request, &iteration_failed] {
                    const auto begin = timing_sink ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                    const auto write_status = canWrite(
                        worker_handle, static_cast<long>(request->frame.id),
                        request->frame.data.data(), request->frame.dlc,
                        canMSG_STD);
                    if (timing_sink)
                        timing_sink({CanTimingKind::driver_write, begin, std::chrono::steady_clock::now(),
                                     static_cast<long>(request->frame.id), request->frame.dlc,
                                     canMSG_STD, 0, 0, write_status, request->frame.data});
                    if (write_status == canOK) {
                        completeRequest(request, CanIoStatus::ok);
                    } else {
                        {
                            std::lock_guard<std::mutex> lock(mutex);
                            setErrorLocked(statusText(write_status));
                            open.store(false);
                        }
                        completeRequest(request, CanIoStatus::error);
                        iteration_failed = true;
                        condition.notify_all();
                    }
                    std::lock_guard<std::mutex> lock(mutex);
                    active_send.reset();
                },
                [this, &iteration_failed, &received_any] {
                    if (iteration_failed) {
                        return;
                    }
                    for (;;) {
                        CanFrame frame{};
                        long id = 0;
                        unsigned int dlc = 0;
                        unsigned int flags = 0;
                        unsigned long timestamp = 0;
                        std::array<std::uint8_t, 8> data{};
                        const auto begin = timing_sink ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                        const auto read_status = canRead(
                            worker_handle, &id, data.data(), &dlc, &flags,
                            &timestamp);
                        const auto end = timing_sink ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                        if (read_status == canERR_NOMSG) {
                            return;
                        }
                        if (read_status != canOK) {
                            std::lock_guard<std::mutex> lock(mutex);
                            setErrorLocked(statusText(read_status));
                            open.store(false);
                            iteration_failed = true;
                            condition.notify_all();
                            return;
                        }

                        received_any = true;
                        const bool tx_ack = (flags & canMSG_TXACK) != 0;
                        if (timing_sink) {
                            const auto kind = tx_ack ? CanTimingKind::tx_ack :
                                (flags & (canMSG_ERROR_FRAME | canMSGERR_OVERRUN)) ?
                                    CanTimingKind::receive_error : CanTimingKind::receive;
                            timing_sink({kind, begin, end, id, dlc, flags, static_cast<std::uint32_t>(timestamp),
                                         kTraceTickUs, read_status, data});
                        }
                        if (tx_ack) continue;
                        const bool invalid =
                            id < 0 || id > 0x7FF || dlc != 8 ||
                            (flags & (canMSG_EXT | canMSG_RTR |
                                      canMSG_ERROR_FRAME)) != 0;
                        if (invalid) {
                            ++malformed_receive_frames;
                            continue;
                        }

                        frame.id = static_cast<std::uint32_t>(id);
                        frame.dlc = static_cast<std::uint8_t>(dlc);
                        frame.data = data;
                        {
                            std::lock_guard<std::mutex> lock(mutex);
                            if (received_frames.size() >=
                                kMaxReceiveQueueDepth) {
                                received_frames.pop_front();
                                ++dropped_receive_frames;
                            }
                            received_frames.push_back(frame);
                        }
                        condition.notify_all();
                    }
                });

            if (iteration_failed) {
                break;
            }
            if (!request && !received_any) {
                std::unique_lock<std::mutex> lock(mutex);
                condition.wait_for(lock, kIdleWait, [this] {
                    return !pending_sends.empty() || stop_requested;
                });
            }
        }

        failPendingSends();
        const auto sync_status = canWriteSync(
            worker_handle, kTransmitCompletionTimeoutMilliseconds);
        const auto bus_off_status = canBusOff(worker_handle);
        const auto close_status = canClose(worker_handle);
        worker_handle = -1;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!failed && sync_status != canOK) {
                setErrorLocked(statusText(sync_status));
            }
            if (!failed && bus_off_status != canOK) {
                setErrorLocked(statusText(bus_off_status));
            }
            if (!failed && close_status != canOK) {
                setErrorLocked(statusText(close_status));
            }
            open.store(false);
        }
        condition.notify_all();
    }

    void run() noexcept {
        try {
            runCanlib();
        } catch (const std::exception& exception) {
            recoverFromWorkerException(exception.what());
        } catch (...) {
            recoverFromWorkerException("unknown exception in Kvaser CANlib worker");
        }
    }
};

KvaserTransport::KvaserTransport() : impl_(std::make_unique<Impl>()) {}

KvaserTransport::~KvaserTransport() {
    close();
}

CanIoStatus KvaserTransport::open(const CanConfig& config) {
    if (config.bitrate != 1'000'000) {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->setErrorLocked("Kvaser backend currently supports only 1000000 bit/s");
        return CanIoStatus::error;
    }

    std::unique_lock<std::mutex> lock(impl_->mutex);
    if (impl_->worker.joinable() || impl_->open.load()) {
        impl_->setErrorLocked("Kvaser transport is already open");
        return CanIoStatus::error;
    }

    impl_->start_complete = false;
    impl_->stop_requested = false;
    impl_->failed = false;
    impl_->error.clear();
    impl_->pending_sends.clear();
    impl_->active_send.reset();
    impl_->received_frames.clear();
    impl_->malformed_receive_frames.store(0);
    impl_->dropped_receive_frames.store(0);
    impl_->channel = config.channel;
    impl_->timing_sink = config.timing_sink;
    impl_->worker = std::thread(&Impl::run, impl_.get());
    impl_->condition.wait(lock, [this] { return impl_->start_complete; });
    const bool opened = impl_->open.load();
    lock.unlock();

    if (!opened && impl_->worker.joinable()) {
        impl_->worker.join();
    }
    return opened ? CanIoStatus::ok : CanIoStatus::error;
}

CanIoStatus KvaserTransport::send(const CanFrame& frame) {
    if (frame.id > 0x7FF || frame.dlc != 8 || frame.extended || frame.remote) {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->error = "Kvaser transport requires an 11-bit standard data frame with DLC 8";
        return CanIoStatus::error;
    }

    auto request = std::make_shared<Impl::SendRequest>(frame);
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (!impl_->open.load()) {
            return impl_->failed ? CanIoStatus::error : CanIoStatus::closed;
        }
        impl_->pending_sends.push_back(request);
    }
    impl_->condition.notify_all();

    std::unique_lock<std::mutex> request_lock(request->mutex);
    request->condition.wait(request_lock, [&request] { return request->complete; });
    return request->status;
}

CanIoStatus KvaserTransport::receive(CanFrame& frame,
                                     std::chrono::milliseconds timeout) {
    const auto bounded_timeout = timeout < std::chrono::milliseconds::zero()
                                     ? std::chrono::milliseconds::zero()
                                     : timeout;
    std::unique_lock<std::mutex> lock(impl_->mutex);
    const bool ready = impl_->condition.wait_for(lock, bounded_timeout, [this] {
        return !impl_->received_frames.empty() || !impl_->open.load();
    });
    if (!ready) {
        return CanIoStatus::timeout;
    }
    if (!impl_->received_frames.empty()) {
        frame = impl_->received_frames.front();
        impl_->received_frames.pop_front();
        return CanIoStatus::ok;
    }
    return impl_->failed ? CanIoStatus::error : CanIoStatus::closed;
}

void KvaserTransport::close() noexcept {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        if (!impl_->worker.joinable()) {
            impl_->open.store(false);
            return;
        }
        impl_->stop_requested = true;
        impl_->open.store(false);
    }
    impl_->condition.notify_all();
    impl_->worker.join();
}

bool KvaserTransport::isOpen() const noexcept {
    return impl_->open.load();
}

std::string KvaserTransport::lastError() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->error;
}

TransportStatistics KvaserTransport::statistics() const noexcept {
    return {impl_->malformed_receive_frames.load(),
            impl_->dropped_receive_frames.load()};
}

std::unique_ptr<ICanTransport> makeKvaserTransport() {
    return std::make_unique<KvaserTransport>();
}

}  // namespace motor_control
