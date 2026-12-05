#pragma once

#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>

#include <sys/socket.h>
#include <time.h>

namespace motor_control::detail {

inline std::optional<std::uint64_t> parseSocketCanTimestamp(
    const msghdr& message) noexcept {
    if ((message.msg_flags & (MSG_CTRUNC | MSG_TRUNC)) != 0) {
        return std::nullopt;
    }
    const cmsghdr* timestamp_header = nullptr;
    for (auto* header = CMSG_FIRSTHDR(const_cast<msghdr*>(&message)); header;
         header = CMSG_NXTHDR(const_cast<msghdr*>(&message),
                              const_cast<cmsghdr*>(header))) {
        if (header->cmsg_level == SOL_SOCKET &&
            header->cmsg_type == SCM_TIMESTAMPNS) {
            if (timestamp_header != nullptr ||
                header->cmsg_len != CMSG_LEN(sizeof(timespec))) {
                return std::nullopt;
            }
            timestamp_header = header;
        }
    }
    if (timestamp_header == nullptr) {
        return std::nullopt;
    }
    timespec timestamp{};
    std::memcpy(&timestamp, CMSG_DATA(timestamp_header), sizeof(timestamp));
    if (timestamp.tv_sec < 0 || timestamp.tv_nsec < 0 ||
        timestamp.tv_nsec >= 1'000'000'000L ||
        static_cast<std::uint64_t>(timestamp.tv_sec) >
            (std::numeric_limits<std::uint64_t>::max() -
             static_cast<std::uint64_t>(timestamp.tv_nsec)) /
                1'000'000'000ULL) {
        return std::nullopt;
    }
    return static_cast<std::uint64_t>(timestamp.tv_sec) * 1'000'000'000ULL +
           static_cast<std::uint64_t>(timestamp.tv_nsec);
}

}  // namespace motor_control::detail
