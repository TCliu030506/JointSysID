#include <chrono>

#include "control_motor_trajectory.hpp"
#include "test_support.hpp"

int main() {
    using namespace std::chrono_literals;
    using motor_control::examples::reciprocatingPosition;
    using motor_control::examples::reciprocatingVelocity;

    constexpr double start_position_rad = 1.0;
    CHECK(near(reciprocatingPosition(start_position_rad, 0s), 1.0));
    CHECK(near(reciprocatingPosition(start_position_rad, 2s), 0.9));
    CHECK(near(reciprocatingPosition(start_position_rad, 4s), 0.8));
    CHECK(near(reciprocatingPosition(start_position_rad, 6s), 0.9));
    CHECK(near(reciprocatingPosition(start_position_rad, 8s), 1.0));
    CHECK(near(reciprocatingPosition(start_position_rad, 10s), 0.9));

    CHECK(near(reciprocatingVelocity(0s), 0.0));
    CHECK(near(reciprocatingVelocity(2s), -0.07853981633974483));
    CHECK(near(reciprocatingVelocity(4s), 0.0));
    CHECK(near(reciprocatingVelocity(6s), 0.07853981633974483));
    CHECK(near(reciprocatingVelocity(8s), 0.0));
    return 0;
}
