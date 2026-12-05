#include "transport/socketcan_transport.hpp"

#include <type_traits>

#include <motor_control/can_transport.hpp>

static_assert(std::is_base_of_v<motor_control::ICanTransport,
                                motor_control::SocketCanTransport>);

int main() {
    return 0;
}
