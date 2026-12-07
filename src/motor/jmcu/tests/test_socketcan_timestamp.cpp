#include "../src/transport/socketcan_timestamp.hpp"

#include <array>
#include <cstring>

#include "test_support.hpp"

namespace {

void setHeader(cmsghdr* header, const timespec value) {
    header->cmsg_level = SOL_SOCKET;
    header->cmsg_type = SCM_TIMESTAMPNS;
    header->cmsg_len = CMSG_LEN(sizeof(timespec));
    std::memcpy(CMSG_DATA(header), &value, sizeof(value));
}

msghdr messageFor(void* control, std::size_t size) {
    msghdr message{};
    message.msg_control = control;
    message.msg_controllen = size;
    return message;
}

}  // namespace

int main() {
    alignas(cmsghdr) std::array<unsigned char, CMSG_SPACE(sizeof(timespec))> bytes{};
    auto* header = reinterpret_cast<cmsghdr*>(bytes.data());
    setHeader(header, timespec{123, 456});
    auto message = messageFor(bytes.data(), bytes.size());
    const auto timestamp = motor_control::detail::parseSocketCanTimestamp(message);
    CHECK(timestamp.has_value());
    CHECK(*timestamp == 123'000'000'456ULL);

    CHECK(!motor_control::detail::parseSocketCanTimestamp(messageFor(nullptr, 0)).has_value());

    header->cmsg_len = CMSG_LEN(sizeof(timespec)) - 1;
    CHECK(!motor_control::detail::parseSocketCanTimestamp(message).has_value());

    setHeader(header, timespec{-1, 0});
    CHECK(!motor_control::detail::parseSocketCanTimestamp(message).has_value());
    setHeader(header, timespec{1, 1'000'000'000L});
    CHECK(!motor_control::detail::parseSocketCanTimestamp(message).has_value());

    alignas(cmsghdr) std::array<unsigned char,
        CMSG_SPACE(sizeof(timespec)) * 2> duplicates{};
    auto* first = reinterpret_cast<cmsghdr*>(duplicates.data());
    setHeader(first, timespec{1, 1});
    auto* second = reinterpret_cast<cmsghdr*>(
        duplicates.data() + CMSG_SPACE(sizeof(timespec)));
    setHeader(second, timespec{1, 2});
    CHECK(!motor_control::detail::parseSocketCanTimestamp(
        messageFor(duplicates.data(), duplicates.size())).has_value());
    return 0;
}
