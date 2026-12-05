#pragma once

#include <cstddef>
#include <fstream>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"

namespace raitdog_parameter_identification {

class RaitdogIdentificationController final
  : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  static double multisineTorque(
    const std::vector<double> & amplitudes_nm, const std::vector<double> & frequencies_hz,
    double time_s);

private:
  static constexpr std::size_t kJointCount = 16U;

  void setSafeCommands();
  void setCommands(double elapsed_s, std::size_t active_joint, bool excitation);
  bool readStates(std::vector<double> * positions, std::vector<double> * velocities,
                  std::vector<double> * efforts) const;
  void writeHeader();
  void writeSample(double timestamp_s, const std::string & phase, std::size_t active_joint,
                   const std::vector<double> & positions, const std::vector<double> & velocities,
                   const std::vector<double> & efforts, double elapsed_s);
  void finish(const std::string & status, const std::string & reason);

  std::vector<std::string> joint_names_;
  std::vector<double> excitation_frequencies_hz_;
  std::vector<double> excitation_amplitudes_nm_;
  std::vector<double> excitation_scales_;
  std::vector<double> max_position_delta_rad_;
  std::vector<double> max_velocity_rad_s_;
  std::vector<double> max_feedback_effort_nm_;
  std::vector<double> initial_positions_;

  std::vector<hardware_interface::LoanedCommandInterface *> position_commands_;
  std::vector<hardware_interface::LoanedCommandInterface *> velocity_commands_;
  std::vector<hardware_interface::LoanedCommandInterface *> effort_commands_;
  std::vector<hardware_interface::LoanedCommandInterface *> kp_commands_;
  std::vector<hardware_interface::LoanedCommandInterface *> kd_commands_;
  std::vector<hardware_interface::LoanedStateInterface *> position_states_;
  std::vector<hardware_interface::LoanedStateInterface *> velocity_states_;
  std::vector<hardware_interface::LoanedStateInterface *> effort_states_;

  double sample_rate_hz_{500.0};
  double settle_time_s_{2.0};
  double excitation_duration_s_{10.0};
  double inter_joint_settle_s_{1.0};
  double hold_kp_{20.0};
  double hold_kd_{0.5};
  std::string output_dir_{"raitdog_robot_identification_run"};
  bool overwrite_{false};
  bool initialized_{false};
  bool finished_{false};
  bool aborted_{false};
  rclcpp::Time start_time_;
  std::size_t sample_index_{0U};
  std::ofstream csv_;
  std::string metadata_path_;
};

}  // namespace raitdog_parameter_identification
