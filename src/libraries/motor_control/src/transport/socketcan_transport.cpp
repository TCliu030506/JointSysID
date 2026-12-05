#include "socketcan_transport.hpp"
#include "frame_log_throttler.hpp"
#include "socketcan_send_retry.hpp"
#include "socketcan_timestamp.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstring>
#include <cstdlib>
#include <iterator>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

namespace motor_control {

struct SocketCanTransport::Impl {
    mutable std::mutex lifecycle_mutex;
    mutable std::mutex error_mutex;
    std::mutex receive_mutex;
    std::atomic<bool> open{false};
    std::atomic<std::uint64_t> malformed_receive_frames{0};
    std::atomic<std::uint64_t> receive_timestamp_errors{0};
    std::atomic<std::uint64_t> receive_progress_timestamp_ns{0};
    std::int64_t clock_offset_ns{0};
    bool clock_offset_initialized{false};
    int socket_fd{-1};
    int wake_read_fd{-1};
    int wake_write_fd{-1};
    std::string interface_name;
    bool send_retry_enabled{true};
    std::uint32_t send_retry_count{detail::kMaxWriteRetries};
    std::chrono::milliseconds send_retry_delay{detail::kWriteRetryDelay};
    bool log_io{false};
    std::string error;
    FrameLogThrottler tx_log_throttler;
    FrameLogThrottler rx_log_throttler;

    void setError(const std::string& message) {
        std::lock_guard<std::mutex> lock(error_mutex);
        error = message;
    }

    void setSystemError(const char* operation) {
        setError(std::string(operation) + ": " + std::strerror(errno));
    }

    static std::string formatFrame(const char* direction,
                                   const std::string& interface_name,
                                   const CanFrame& frame,
                                   std::uint64_t frame_count) {
        std::ostringstream output;
        output << "[CAN " << direction << "] " << interface_name
               << " frames=" << frame_count
               << " id=0x" << std::hex << std::uppercase << frame.id
               << std::dec << " dlc=" << static_cast<unsigned>(frame.dlc)
               << " data=";
        for (std::size_t index = 0; index < frame.dlc; ++index) {
            if (index != 0) {
                output << ' ';
            }
            output << std::hex << std::uppercase << std::setw(2)
                   << std::setfill('0')
                   << static_cast<unsigned>(frame.data[index]);
        }
        return output.str();
    }
};

namespace {

bool readClockPair(std::uint64_t& realtime_ns, std::uint64_t& steady_ns,
                   std::uint64_t& uncertainty_ns) {
    const auto steady_before = std::chrono::steady_clock::now().time_since_epoch();
    timespec realtime{};
    if (::clock_gettime(CLOCK_REALTIME, &realtime) != 0 ||
        realtime.tv_sec < 0 || realtime.tv_nsec < 0 ||
        realtime.tv_nsec >= 1'000'000'000L) {
        return false;
    }
    const auto steady_after = std::chrono::steady_clock::now().time_since_epoch();
    realtime_ns = static_cast<std::uint64_t>(realtime.tv_sec) * 1'000'000'000ULL +
                  static_cast<std::uint64_t>(realtime.tv_nsec);
    const auto before_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        steady_before).count();
    const auto after_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        steady_after).count();
    uncertainty_ns = static_cast<std::uint64_t>(after_ns - before_ns);
    steady_ns = static_cast<std::uint64_t>(before_ns + (after_ns - before_ns) / 2);
    return true;
}

}  // namespace

SocketCanTransport::SocketCanTransport() : impl_(std::make_unique<Impl>()) {}

SocketCanTransport::~SocketCanTransport() {
    close();
}

CanIoStatus SocketCanTransport::open(const CanConfig& config) {
    if (config.bitrate != 1'000'000) {
        impl_->setError("SocketCAN backend currently expects 1000000 bit/s");
        return CanIoStatus::error;
    }
    if (config.interface_name.empty() ||
        config.interface_name.size() >= IFNAMSIZ) {
        impl_->setError("invalid SocketCAN interface name");
        return CanIoStatus::error;
    }

    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    if (impl_->open.load()) {
        impl_->setError("SocketCAN transport is already open");
        return CanIoStatus::error;
    }

    const int socket_fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (socket_fd < 0) {
        impl_->setSystemError("socket");
        return CanIoStatus::error;
    }

    const int timestamp_enabled = 1;
    if (::setsockopt(socket_fd, SOL_SOCKET, SO_TIMESTAMPNS,
                     &timestamp_enabled, sizeof(timestamp_enabled)) < 0) {
        impl_->setSystemError("setsockopt(SO_TIMESTAMPNS)");
        ::close(socket_fd);
        return CanIoStatus::error;
    }

    ifreq interface_request{};
    std::strncpy(interface_request.ifr_name, config.interface_name.c_str(),
                 IFNAMSIZ - 1);
    if (::ioctl(socket_fd, SIOCGIFINDEX, &interface_request) < 0) {
        impl_->setSystemError("ioctl(SIOCGIFINDEX)");
        ::close(socket_fd);
        return CanIoStatus::error;
    }

    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = interface_request.ifr_ifindex;
    if (::bind(socket_fd, reinterpret_cast<sockaddr*>(&address),
               sizeof(address)) < 0) {
        impl_->setSystemError("bind");
        ::close(socket_fd);
        return CanIoStatus::error;
    }

    int wake_pipe[2] = {-1, -1};
    if (::pipe(wake_pipe) < 0) {
        impl_->setSystemError("pipe");
        ::close(socket_fd);
        return CanIoStatus::error;
    }

    impl_->socket_fd = socket_fd;
    impl_->wake_read_fd = wake_pipe[0];
    impl_->wake_write_fd = wake_pipe[1];
    impl_->interface_name = config.interface_name;
    impl_->send_retry_enabled = config.send_retry_enabled;
    impl_->send_retry_count = config.send_retry_count;
    impl_->send_retry_delay = config.send_retry_delay;
    impl_->log_io = config.log_io;
    impl_->open.store(true);
    impl_->malformed_receive_frames.store(0);
    impl_->receive_timestamp_errors.store(0);
    impl_->receive_progress_timestamp_ns.store(0);
    impl_->clock_offset_initialized = false;
    impl_->tx_log_throttler.reset();
    impl_->rx_log_throttler.reset();
    {
        std::lock_guard<std::mutex> error_lock(impl_->error_mutex);
        impl_->error.clear();
    }
    return CanIoStatus::ok;
}

CanIoStatus SocketCanTransport::send(const CanFrame& frame) {
    if (frame.id > CAN_SFF_MASK || frame.dlc != 8 ||
        frame.extended || frame.remote) {
        impl_->setError(
            "SocketCAN transport requires an 11-bit standard data frame with DLC 8");
        return CanIoStatus::error;
    }

    std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
    if (!impl_->open.load()) {
        return CanIoStatus::closed;
    }

    can_frame native_frame{};
    native_frame.can_id = frame.id & CAN_SFF_MASK;
    native_frame.can_dlc = frame.dlc;
    std::copy(frame.data.begin(), frame.data.end(), native_frame.data);
    const auto written = detail::writeWithRetry(
        [this](const void *data, const std::size_t size) {
            return ::write(impl_->socket_fd, data, size);
        },
        &native_frame, sizeof(native_frame), impl_->send_retry_enabled,
        impl_->send_retry_count, impl_->send_retry_delay);
    if (written != static_cast<ssize_t>(sizeof(native_frame))) {
        impl_->setSystemError("write");
        return CanIoStatus::error;
    }
    if (impl_->log_io) {
        const auto log_decision = impl_->tx_log_throttler.record(
            std::chrono::steady_clock::now());
        if (log_decision.should_log) {
            std::cerr << Impl::formatFrame("TX", impl_->interface_name, frame,
                                           log_decision.frame_count)
                      << '\n';
        }
    }
    return CanIoStatus::ok;
}

CanIoStatus SocketCanTransport::receive(CanFrame& frame,
                                        std::chrono::milliseconds timeout) {
    std::lock_guard<std::mutex> receive_lock(impl_->receive_mutex);
    int socket_fd = -1;
    int wake_fd = -1;
    {
        std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
        if (!impl_->open.load()) {
            return CanIoStatus::closed;
        }
        socket_fd = impl_->socket_fd;
        wake_fd = impl_->wake_read_fd;
    }

    const auto nonnegative_timeout = timeout < std::chrono::milliseconds::zero()
                                         ? std::chrono::milliseconds::zero()
                                         : timeout;
    const auto timeout_count = nonnegative_timeout.count();
    const int timeout_ms = timeout_count > INT_MAX
                               ? INT_MAX
                               : static_cast<int>(timeout_count);
    std::uint64_t poll_start_realtime_ns = 0;
    std::uint64_t poll_start_steady_ns = 0;
    std::uint64_t poll_start_uncertainty_ns = 0;
    if (!readClockPair(poll_start_realtime_ns, poll_start_steady_ns,
                       poll_start_uncertainty_ns)) {
        ++impl_->receive_timestamp_errors;
        impl_->setError("clock_gettime failed before SocketCAN poll");
        return CanIoStatus::error;
    }
    const auto poll_start_offset = static_cast<std::int64_t>(poll_start_realtime_ns) -
                                   static_cast<std::int64_t>(poll_start_steady_ns);
    constexpr std::uint64_t kMaximumClockPairUncertaintyNs = 1'000'000ULL;
    if (poll_start_uncertainty_ns <= kMaximumClockPairUncertaintyNs &&
        !impl_->clock_offset_initialized) {
        impl_->clock_offset_ns = poll_start_offset;
        impl_->clock_offset_initialized = true;
    } else if (poll_start_uncertainty_ns <= kMaximumClockPairUncertaintyNs &&
               std::llabs(poll_start_offset - impl_->clock_offset_ns) > 2'000'000LL) {
        ++impl_->receive_timestamp_errors;
        impl_->setError("CLOCK_REALTIME shifted by more than 2 ms relative to steady clock");
        return CanIoStatus::error;
    }
    pollfd descriptors[2] = {
        {socket_fd, POLLIN, 0},
        {wake_fd, POLLIN, 0},
    };
    const int poll_status = ::poll(descriptors, 2, timeout_ms);
    if (poll_status == 0) {
        std::uint64_t after_realtime_ns = 0;
        std::uint64_t after_steady_ns = 0;
        std::uint64_t after_uncertainty_ns = 0;
        if (!readClockPair(after_realtime_ns, after_steady_ns,
                           after_uncertainty_ns)) {
            ++impl_->receive_timestamp_errors;
            impl_->setError("clock pair invalid during SocketCAN poll");
            return CanIoStatus::error;
        }
        if (after_uncertainty_ns <= kMaximumClockPairUncertaintyNs) {
            const auto offset = static_cast<std::int64_t>(after_realtime_ns) -
                                static_cast<std::int64_t>(after_steady_ns);
            if (!impl_->clock_offset_initialized) {
                impl_->clock_offset_ns = offset;
                impl_->clock_offset_initialized = true;
            } else if (std::llabs(offset - impl_->clock_offset_ns) > 2'000'000LL) {
                ++impl_->receive_timestamp_errors;
                impl_->setError("CLOCK_REALTIME shifted by more than 2 ms during SocketCAN poll");
                return CanIoStatus::error;
            }
        }
        // This is deliberately the poll-start timestamp. If this thread is
        // descheduled after poll returns, the watermark cannot jump forward.
        auto previous = impl_->receive_progress_timestamp_ns.load();
        while (previous < poll_start_realtime_ns &&
               !impl_->receive_progress_timestamp_ns.compare_exchange_weak(
                   previous, poll_start_realtime_ns)) {}
        return CanIoStatus::timeout;
    }
    if (poll_status < 0) {
        if (errno == EINTR) {
            return CanIoStatus::timeout;
        }
        impl_->setSystemError("poll");
        return CanIoStatus::error;
    }
    if ((descriptors[1].revents & POLLIN) != 0) {
        char wake_byte = 0;
        static_cast<void>(::read(wake_fd, &wake_byte, 1));
        return CanIoStatus::closed;
    }
    if ((descriptors[0].revents & POLLIN) == 0) {
        impl_->setError("SocketCAN poll reported an invalid descriptor state");
        return CanIoStatus::error;
    }

    can_frame native_frame{};
    iovec payload{&native_frame, sizeof(native_frame)};
    alignas(cmsghdr) unsigned char control[CMSG_SPACE(sizeof(timespec))]{};
    msghdr message{};
    message.msg_iov = &payload;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);
    const auto received = ::recvmsg(socket_fd, &message, 0);
    if (received != static_cast<ssize_t>(sizeof(native_frame))) {
        impl_->setSystemError("recvmsg");
        return CanIoStatus::error;
    }
    const auto ingress_timestamp_ns = detail::parseSocketCanTimestamp(message);
    std::uint64_t after_realtime_ns = 0;
    std::uint64_t after_steady_ns = 0;
    std::uint64_t after_uncertainty_ns = 0;
    if (!ingress_timestamp_ns ||
        !readClockPair(after_realtime_ns, after_steady_ns,
                       after_uncertainty_ns)) {
        ++impl_->receive_timestamp_errors;
        impl_->setError("SocketCAN frame has a missing or invalid kernel receive timestamp");
        return CanIoStatus::error;
    }
    const auto after_offset = static_cast<std::int64_t>(after_realtime_ns) -
                             static_cast<std::int64_t>(after_steady_ns);
    if (after_uncertainty_ns <= kMaximumClockPairUncertaintyNs) {
        if (!impl_->clock_offset_initialized) {
            impl_->clock_offset_ns = after_offset;
            impl_->clock_offset_initialized = true;
        } else if (std::llabs(after_offset - impl_->clock_offset_ns) > 2'000'000LL) {
            ++impl_->receive_timestamp_errors;
            impl_->setError("CLOCK_REALTIME shifted by more than 2 ms relative to steady clock");
            return CanIoStatus::error;
        }
    }
    const auto previous_progress = impl_->receive_progress_timestamp_ns.load();
    if (*ingress_timestamp_ns < previous_progress) {
        ++impl_->receive_timestamp_errors;
        impl_->setError("SocketCAN kernel receive timestamp moved backwards");
        return CanIoStatus::error;
    }
    impl_->receive_progress_timestamp_ns.store(*ingress_timestamp_ns);
    if ((native_frame.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0 ||
        native_frame.can_dlc != 8) {
        ++impl_->malformed_receive_frames;
        return CanIoStatus::timeout;
    }

    frame.id = native_frame.can_id & CAN_SFF_MASK;
    frame.dlc = native_frame.can_dlc;
    std::copy(std::begin(native_frame.data), std::end(native_frame.data),
              frame.data.begin());
    frame.extended = false;
    frame.remote = false;
    frame.receive_timestamp_ns = *ingress_timestamp_ns;
    frame.receive_timestamp_valid = true;
    if (impl_->log_io) {
        const auto log_decision = impl_->rx_log_throttler.record(
            std::chrono::steady_clock::now());
        if (log_decision.should_log) {
            std::cerr << Impl::formatFrame("RX", impl_->interface_name, frame,
                                           log_decision.frame_count)
                      << '\n';
        }
    }
    return CanIoStatus::ok;
}

void SocketCanTransport::close() noexcept {
    {
        std::lock_guard<std::mutex> lock(impl_->lifecycle_mutex);
        if (!impl_->open.exchange(false)) {
            return;
        }
        const char wake_byte = 1;
        static_cast<void>(::write(impl_->wake_write_fd, &wake_byte, 1));
    }

    std::lock_guard<std::mutex> receive_lock(impl_->receive_mutex);
    std::lock_guard<std::mutex> lifecycle_lock(impl_->lifecycle_mutex);
    ::close(impl_->socket_fd);
    ::close(impl_->wake_read_fd);
    ::close(impl_->wake_write_fd);
    impl_->socket_fd = -1;
    impl_->wake_read_fd = -1;
    impl_->wake_write_fd = -1;
}

bool SocketCanTransport::isOpen() const noexcept {
    return impl_->open.load();
}

std::string SocketCanTransport::lastError() const {
    std::lock_guard<std::mutex> lock(impl_->error_mutex);
    return impl_->error;
}

TransportStatistics SocketCanTransport::statistics() const noexcept {
    return {impl_->malformed_receive_frames.load(), 0,
            impl_->receive_timestamp_errors.load()};
}

std::uint64_t SocketCanTransport::receiveProgressTimestampNs() const noexcept {
    return impl_->receive_progress_timestamp_ns.load();
}

std::unique_ptr<ICanTransport> makeSocketCanTransport() {
    return std::make_unique<SocketCanTransport>();
}

}  // namespace motor_control
