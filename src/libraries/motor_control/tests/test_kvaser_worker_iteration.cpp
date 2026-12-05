#include "transport/kvaser_worker_iteration.hpp"

#include "test_support.hpp"

int main() {
    int sends = 0;
    int receive_drains = 0;
    for (int iteration = 0; iteration < 100; ++iteration) {
        motor_control::detail::runKvaserWorkerIteration(
            true,
            [&sends] { ++sends; },
            [&receive_drains] { ++receive_drains; });
    }

    CHECK(sends == 100);
    CHECK(receive_drains == 100);
    return 0;
}
