#pragma once

#include <utility>

namespace motor_control::detail {

template <typename SendOne, typename DrainReceive>
void runKvaserWorkerIteration(bool has_send,
                              SendOne&& send_one,
                              DrainReceive&& drain_receive) {
    if (has_send) {
        std::forward<SendOne>(send_one)();
    }
    std::forward<DrainReceive>(drain_receive)();
}

}  // namespace motor_control::detail
