#pragma once

#include <cstdint>
#include <memory>
#include "motor.hpp"
#include "torque_sensor.hpp"
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace raitdog_parameter_identification {

struct CompensationTestConfig {
  std::string torque_source{"drive_feedback"};
  std::string axis_side{"unknown"};
  std::string load_description{"unknown"};
  std::string backend;
  int channel{0};
  std::string interface_name{"can0"};
  int bitrate{1'000'000};
  int transmit_period_ms{2};
  std::uint8_t node{2};
  std::uint32_t command_id{0x002};
  std::uint32_t feedback_id{0x006};

  double sample_rate_hz{500.0};
  double duration_s{10.0};
  double torque_amplitude_nm{0.2};
  double excitation_frequency_hz{0.1};
  double acceleration_filter_s{0.05};

  double coulomb_friction_nm{0.0};
  double viscous_damping_nms_rad{0.0};
  double equivalent_inertia_kgm2{0.0};
  bool compensation_enabled{true};
  bool feedback_continuity_enabled{true};

  double max_position_delta_rad{0.5};
  double max_velocity_rad_s{8.0};
  double max_torque_nm{20.0};
  double max_temperature_c{80.0};
  double startup_timeout_s{3.0};
  double feedback_timeout_s{0.05};

  std::filesystem::path output_dir{"raitdog_compensation_test"};
  bool overwrite{false};
  bool dry_run{false};
};

class CompensationTestRunner {
 public:
  static bool parseArguments(int argc, char** argv, CompensationTestConfig& config,
                             std::string& error);
  static std::string usage();
  static bool validate(const CompensationTestConfig& config, std::string& error);
  static double targetTorque(const CompensationTestConfig& config, double time_s);
  static double feedforwardTorque(const CompensationTestConfig& config,
                                  double velocity_rad_s, double acceleration_rad_s2);

  explicit CompensationTestRunner(CompensationTestConfig config, std::unique_ptr<jointsysid::IMotor> motor = nullptr,
                                  std::unique_ptr<TorqueSensor> sensor = nullptr);
  int run();

 private:
  CompensationTestConfig config_;
  std::unique_ptr<jointsysid::IMotor> motor_;
  std::unique_ptr<TorqueSensor> sensor_;
};

}  // namespace raitdog_parameter_identification
