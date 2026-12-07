#include "monitor_motor_status.hpp"

#include <motor_control/motor_bus.hpp>

int main() {
  using motor_control::examples::shouldStopMonitoring;
  motor_control::MotorBusHealth healthy{};
  healthy.running = true;
  healthy.transport_open = true;
  if (shouldStopMonitoring(healthy)) {
    return 1;
  }

  healthy.running = false;
  if (!shouldStopMonitoring(healthy)) {
    return 1;
  }

  healthy.running = true;
  healthy.transport_open = false;
  if (!shouldStopMonitoring(healthy)) {
    return 1;
  }

  return 0;
}
