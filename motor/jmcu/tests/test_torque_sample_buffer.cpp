#include "test_support.hpp"
#include "torque_plot.hpp"

int main() {
    using motor_control::examples::TorqueSampleBuffer;

    TorqueSampleBuffer buffer(10.0);
    buffer.append(0.0, 1.0);
    buffer.append(5.0, 2.0);
    buffer.append(10.0, 3.0);

    auto samples = buffer.snapshot();
    CHECK(samples.size() == 3);
    CHECK(near(samples.front().time_s, 0.0));
    CHECK(near(samples.back().torque_nm, 3.0));

    buffer.append(10.1, 4.0);
    samples = buffer.snapshot();
    CHECK(samples.size() == 3);
    CHECK(near(samples.front().time_s, 5.0));
    CHECK(near(samples.back().time_s, 10.1));
    return 0;
}
