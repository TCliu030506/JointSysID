#include "raitdog_parameter_identification/RaitdogIdentificationController.hpp"

#include <vector>

#include <gtest/gtest.h>

TEST(RaitdogIdentificationController, SumsMultisineTorqueComponents)
{
  using raitdog_parameter_identification::RaitdogIdentificationController;
  const std::vector<double> amplitudes_nm{0.3, 0.1};
  const std::vector<double> frequencies_hz{0.5, 1.0};

  EXPECT_NEAR(
    RaitdogIdentificationController::multisineTorque(amplitudes_nm, frequencies_hz, 0.0), 0.0,
    1e-12);
  EXPECT_NEAR(
    RaitdogIdentificationController::multisineTorque(amplitudes_nm, frequencies_hz, 0.5), 0.3,
    1e-12);
  EXPECT_NEAR(
    RaitdogIdentificationController::multisineTorque(amplitudes_nm, frequencies_hz, 0.25),
    0.312132034355964, 1e-12);
}

TEST(RaitdogIdentificationController, ReturnsZeroForMismatchedMultisineVectors)
{
  using raitdog_parameter_identification::RaitdogIdentificationController;

  EXPECT_DOUBLE_EQ(
    RaitdogIdentificationController::multisineTorque({0.3, 0.1}, {0.5}, 0.25), 0.0);
}
