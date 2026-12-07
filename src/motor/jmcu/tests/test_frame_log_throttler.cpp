#include "transport/frame_log_throttler.hpp"

#include <chrono>

#include "test_support.hpp"

int main() {
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    motor_control::FrameLogThrottler throttler;
    const auto start = Clock::time_point{};

    const auto first = throttler.record(start);
    CHECK(first.should_log);
    CHECK(first.frame_count == 1);

    CHECK(!throttler.record(start + 100ms).should_log);
    CHECK(!throttler.record(start + 999ms).should_log);

    const auto one_second = throttler.record(start + 1s);
    CHECK(one_second.should_log);
    CHECK(one_second.frame_count == 3);

    CHECK(!throttler.record(start + 1500ms).should_log);
    return 0;
}
