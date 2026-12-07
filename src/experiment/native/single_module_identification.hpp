#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include "motor.hpp"
#include "torque_sensor.hpp"
#include <string>
#include <vector>

namespace raitdog_parameter_identification {

struct SingleModuleConfig {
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
  double excitation_duration_s{10.0};
  std::vector<double> excitation_frequencies_hz{0.5};
  std::vector<double> excitation_amplitudes_nm{0.2};

  bool drag_enabled{false};
  std::uint8_t drag_node{3};
  std::uint32_t drag_command_id{3};
  std::uint32_t drag_feedback_id{7};
  std::vector<double> drag_frequencies_hz;
  std::vector<double> drag_amplitudes_rad_s;
  double drag_kd{0.0}; // MIT velocity error gain
  double drag_ki{0.0};
  double drag_error_derivative_gain{0.0};
  double drag_load_feedforward_gain{0.0};
  double drag_derivative_filter_s{0.02};
  double drag_integral_limit_nm{0.0};
  double drag_max_torque_nm{0.0};
  double drag_max_velocity_rad_s{0.0};
  double drag_max_temperature_c{0.0};

  double excitation_kp{0.0};
  double excitation_kd{0.0};

  double max_position_delta_rad{0.75};
  double max_velocity_rad_s{8.0};
  double max_torque_nm{1.0};
  double max_temperature_c{80.0};
  double startup_timeout_s{3.0};
  double feedback_timeout_s{0.05};
  bool feedback_continuity_enabled{true};

  std::string output_dir{"raitdog_single_module_run"};
  bool overwrite{false};
  bool dry_run{false};
};

class SingleModuleIdentificationRunner {
 public:
  static bool parseArguments(int argc, char **argv, SingleModuleConfig &config,
                             std::string &error);
  static std::string usage();
  static bool validate(const SingleModuleConfig &config, std::string &error);
  static double multisineTorque(const SingleModuleConfig &config, double time_s);

  explicit SingleModuleIdentificationRunner(SingleModuleConfig config, std::unique_ptr<jointsysid::IMotor> motor = nullptr,
                                            std::unique_ptr<TorqueSensor> sensor = nullptr,
                                            std::unique_ptr<jointsysid::IMotor> drag_motor = nullptr);
  int run();

 private:
  SingleModuleConfig config_;
  std::unique_ptr<jointsysid::IMotor> motor_;
  std::unique_ptr<TorqueSensor> sensor_;
  std::unique_ptr<jointsysid::IMotor> drag_motor_;
};

}  // namespace raitdog_parameter_identification
