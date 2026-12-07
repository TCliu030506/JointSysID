#pragma once

#include <optional>

namespace raitdog_parameter_identification {

// Signed load torque in the tested motor positive direction, or no reading.
class TorqueSensor {
 public:
  virtual ~TorqueSensor() = default;
  virtual std::optional<double> readTorqueNm() noexcept = 0;
};

}  // namespace raitdog_parameter_identification
