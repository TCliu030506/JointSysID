#include <motor_control/can_transport.hpp>

int main() {
    motor_control::CanFrame frame{};
    return frame.dlc == 0 &&
                   motor_control::CanIoStatus::ok != motor_control::CanIoStatus::error
               ? 0
               : 1;
}

