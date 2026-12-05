#pragma once

#include <chrono>
#include <cmath>

namespace motor_control::examples {

// Eight-second cosine cycle: start -> start - 0.2 rad -> start.
inline double reciprocatingPosition(
    double start_position_rad,
    std::chrono::steady_clock::duration elapsed) {
    constexpr double kTravelRad = 0.2;
    constexpr double kCycleSeconds = 8.0;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double seconds = std::chrono::duration<double>(elapsed).count();
    return start_position_rad -
           0.5 * kTravelRad *
               (1.0 - std::cos(kTwoPi * seconds / kCycleSeconds));
}

// Analytic velocity of the cosine trajectory; zero at both turnarounds.
inline double reciprocatingVelocity(
    std::chrono::steady_clock::duration elapsed) {
    constexpr double kTravelRad = 0.2;
    constexpr double kCycleSeconds = 8.0;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double seconds = std::chrono::duration<double>(elapsed).count();
    const double angular_frequency = kTwoPi / kCycleSeconds;
    return -0.5 * kTravelRad * angular_frequency *
           std::sin(angular_frequency * seconds);
}

}  // namespace motor_control::examples
