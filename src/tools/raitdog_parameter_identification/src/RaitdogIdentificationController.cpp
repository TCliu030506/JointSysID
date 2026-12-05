#include "raitdog_parameter_identification/RaitdogIdentificationController.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <pluginlib/class_list_macros.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kJointCount = 16U;

const std::vector<std::string> kDefaultJointNames{
  "FL_hip_roll_joint", "FL_thigh_pitch_joint", "FL_knee_joint", "FL_wheel_joint",
  "FR_hip_roll_joint", "FR_thigh_pitch_joint", "FR_knee_joint", "FR_wheel_joint",
  "RL_hip_roll_joint", "RL_thigh_pitch_joint", "RL_knee_joint", "RL_wheel_joint",
  "RR_hip_roll_joint", "RR_thigh_pitch_joint", "RR_knee_joint", "RR_wheel_joint"};

std::vector<double> repeated(double value) { return std::vector<double>(kJointCount, value); }

bool finiteVector(const std::vector<double> & values) {
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  });
}

}  // namespace

namespace raitdog_parameter_identification {

controller_interface::InterfaceConfiguration
RaitdogIdentificationController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration{
    controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    for (const auto & interface : {"position", "velocity", "effort", "kp", "kd"}) {
      configuration.names.push_back(joint + "/" + interface);
    }
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
RaitdogIdentificationController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration{
    controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    for (const auto & interface : {"position", "velocity", "effort"}) {
      configuration.names.push_back(joint + "/" + interface);
    }
  }
  return configuration;
}

controller_interface::CallbackReturn RaitdogIdentificationController::on_init()
{
  try {
    joint_names_ = auto_declare<std::vector<std::string>>("joints", kDefaultJointNames);
    excitation_frequencies_hz_ = auto_declare<std::vector<double>>(
      "excitation_frequencies_hz", {0.5});
    excitation_amplitudes_nm_ = auto_declare<std::vector<double>>(
      "excitation_amplitudes_nm", {0.2});
    excitation_scales_ = auto_declare<std::vector<double>>(
      "excitation_scales", repeated(1.0));
    max_position_delta_rad_ = auto_declare<std::vector<double>>(
      "max_position_delta_rad", repeated(0.75));
    max_velocity_rad_s_ = auto_declare<std::vector<double>>(
      "max_velocity_rad_s", repeated(8.0));
    max_feedback_effort_nm_ = auto_declare<std::vector<double>>(
      "max_feedback_effort_nm", repeated(20.0));
    sample_rate_hz_ = auto_declare<double>("sample_rate_hz", sample_rate_hz_);
    settle_time_s_ = auto_declare<double>("settle_time_s", settle_time_s_);
    excitation_duration_s_ = auto_declare<double>(
      "excitation_duration_s", excitation_duration_s_);
    inter_joint_settle_s_ = auto_declare<double>(
      "inter_joint_settle_s", inter_joint_settle_s_);
    hold_kp_ = auto_declare<double>("hold_kp", hold_kp_);
    hold_kd_ = auto_declare<double>("hold_kd", hold_kd_);
    output_dir_ = auto_declare<std::string>("output_dir", output_dir_);
    overwrite_ = auto_declare<bool>("overwrite", overwrite_);

    if (joint_names_.size() != kJointCount || excitation_scales_.size() != kJointCount ||
      max_position_delta_rad_.size() != kJointCount || max_velocity_rad_s_.size() != kJointCount ||
      max_feedback_effort_nm_.size() != kJointCount)
    {
      throw std::invalid_argument("all joint arrays must contain exactly 16 values");
    }
    if (!finiteVector(excitation_frequencies_hz_) || !finiteVector(excitation_amplitudes_nm_) ||
      !finiteVector(excitation_scales_) || !finiteVector(max_position_delta_rad_) ||
      !finiteVector(max_velocity_rad_s_) ||
      !finiteVector(max_feedback_effort_nm_) || !std::isfinite(sample_rate_hz_) ||
      !std::isfinite(settle_time_s_) || !std::isfinite(excitation_duration_s_) ||
      !std::isfinite(inter_joint_settle_s_) || !std::isfinite(hold_kp_) ||
      !std::isfinite(hold_kd_))
    {
      throw std::invalid_argument("identification parameters must be finite");
    }
    if (sample_rate_hz_ < 100.0 || settle_time_s_ < 0.0 || excitation_duration_s_ <= 0.0 ||
      inter_joint_settle_s_ < 0.0 || hold_kp_ < 0.0 || hold_kd_ < 0.0)
    {
      throw std::invalid_argument("identification timing/gain parameters are invalid");
    }
    if (excitation_frequencies_hz_.empty() || excitation_amplitudes_nm_.empty() ||
      excitation_frequencies_hz_.size() != excitation_amplitudes_nm_.size())
    {
      throw std::invalid_argument("excitation frequency and amplitude arrays must be non-empty and match");
    }
    for (std::size_t index = 0; index < excitation_frequencies_hz_.size(); ++index) {
      if (excitation_frequencies_hz_[index] <= 0.0 ||
      excitation_frequencies_hz_[index] >= sample_rate_hz_ / 2.0 ||
        excitation_amplitudes_nm_[index] <= 0.0)
      {
        throw std::invalid_argument("excitation components must be positive and below the Nyquist limit");
      }
    }
    for (std::size_t index = 0; index < kJointCount; ++index) {
      if (excitation_scales_[index] <= 0.0 || max_position_delta_rad_[index] <= 0.0 ||
        max_velocity_rad_s_[index] <= 0.0 ||
        max_feedback_effort_nm_[index] <= 0.0)
      {
        throw std::invalid_argument("joint excitation and safety values must be positive");
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Identification parameter error: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RaitdogIdentificationController::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    const std::filesystem::path directory(output_dir_);
    if (directory.empty()) throw std::invalid_argument("output_dir must not be empty");
    if (std::filesystem::exists(directory) && !overwrite_) {
      throw std::invalid_argument("output_dir already exists; set overwrite=true to reuse it");
    }
    std::filesystem::create_directories(directory);
    const auto csv_path = directory / "raw_measurements.csv";
    metadata_path_ = (directory / "metadata.json").string();
    csv_.open(csv_path);
    if (!csv_) throw std::runtime_error("unable to open " + csv_path.string());
    csv_ << "timestamp_s,phase,active_joint_index";
    for (std::size_t index = 0; index < kJointCount; ++index) {
      const auto suffix = index < 10U ? "0" + std::to_string(index) : std::to_string(index);
      csv_ << ",position_rad_" << suffix << ",velocity_rad_s_" << suffix
           << ",torque_nm_" << suffix << ",command_torque_nm_" << suffix
           << ",kp_" << suffix << ",kd_" << suffix;
    }
    csv_ << '\n' << std::setprecision(17);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Identification output setup failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RaitdogIdentificationController::on_activate(
  const rclcpp_lifecycle::State &)
{
  try {
    std::unordered_map<std::string, hardware_interface::LoanedCommandInterface *> commands;
    for (auto & interface : command_interfaces_) commands.emplace(interface.get_name(), &interface);
    std::unordered_map<std::string, hardware_interface::LoanedStateInterface *> states;
    for (auto & interface : state_interfaces_) states.emplace(interface.get_name(), &interface);
    position_commands_.clear();
    velocity_commands_.clear();
    effort_commands_.clear();
    kp_commands_.clear();
    kd_commands_.clear();
    position_states_.clear();
    velocity_states_.clear();
    effort_states_.clear();
    for (const auto & joint : joint_names_) {
      auto command = [&commands](const std::string & name) {
          const auto found = commands.find(name);
          if (found == commands.end()) throw std::runtime_error("missing command " + name);
          return found->second;
        };
      auto state = [&states](const std::string & name) {
          const auto found = states.find(name);
          if (found == states.end()) throw std::runtime_error("missing state " + name);
          return found->second;
        };
      position_commands_.push_back(command(joint + "/position"));
      velocity_commands_.push_back(command(joint + "/velocity"));
      effort_commands_.push_back(command(joint + "/effort"));
      kp_commands_.push_back(command(joint + "/kp"));
      kd_commands_.push_back(command(joint + "/kd"));
      position_states_.push_back(state(joint + "/position"));
      velocity_states_.push_back(state(joint + "/velocity"));
      effort_states_.push_back(state(joint + "/effort"));
    }
    initial_positions_.assign(kJointCount, 0.0);
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
    if (!readStates(&positions, &velocities, &efforts)) {
      throw std::runtime_error("state interfaces are not finite at activation");
    }
    initial_positions_ = positions;
    initialized_ = false;
    finished_ = false;
    aborted_ = false;
    sample_index_ = 0U;
    setSafeCommands();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Identification activation failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_node()->get_logger(), "RaitDog 16-joint identification controller activated");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RaitdogIdentificationController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  setSafeCommands();
  if (!finished_) finish(aborted_ ? "aborted" : "deactivated", "controller deactivated");
  return controller_interface::CallbackReturn::SUCCESS;
}

double RaitdogIdentificationController::multisineTorque(
  const std::vector<double> & amplitudes_nm, const std::vector<double> & frequencies_hz,
  double time_s)
{
  if (amplitudes_nm.size() != frequencies_hz.size()) return 0.0;

  double torque_nm = 0.0;
  for (std::size_t index = 0; index < amplitudes_nm.size(); ++index) {
    torque_nm += amplitudes_nm[index] * std::sin(2.0 * kPi * frequencies_hz[index] * time_s);
  }
  return torque_nm;
}

bool RaitdogIdentificationController::readStates(
  std::vector<double> * positions, std::vector<double> * velocities,
  std::vector<double> * efforts) const
{
  if (!positions || !velocities || !efforts) return false;
  positions->resize(kJointCount);
  velocities->resize(kJointCount);
  efforts->resize(kJointCount);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    (*positions)[index] = position_states_[index]->get_value();
    (*velocities)[index] = velocity_states_[index]->get_value();
    (*efforts)[index] = effort_states_[index]->get_value();
  }
  return finiteVector(*positions) && finiteVector(*velocities) && finiteVector(*efforts);
}

void RaitdogIdentificationController::setSafeCommands()
{
  if (position_commands_.size() != kJointCount || initial_positions_.size() != kJointCount) return;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    position_commands_[index]->set_value(initial_positions_[index]);
    velocity_commands_[index]->set_value(0.0);
    effort_commands_[index]->set_value(0.0);
    kp_commands_[index]->set_value(hold_kp_);
    kd_commands_[index]->set_value(hold_kd_);
  }
}

void RaitdogIdentificationController::setCommands(
  double elapsed_s, std::size_t active_joint, bool excitation)
{
  const double active_time = elapsed_s -
    static_cast<double>(active_joint) * (settle_time_s_ + excitation_duration_s_ + inter_joint_settle_s_) -
    settle_time_s_;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    position_commands_[index]->set_value(initial_positions_[index]);
    velocity_commands_[index]->set_value(0.0);
    const bool active = excitation && index == active_joint;
    effort_commands_[index]->set_value(active ? excitation_scales_[index] * multisineTorque(
        excitation_amplitudes_nm_, excitation_frequencies_hz_, active_time) : 0.0);
    kp_commands_[index]->set_value(active ? 0.0 : hold_kp_);
    kd_commands_[index]->set_value(active ? 0.0 : hold_kd_);
  }
}

void RaitdogIdentificationController::writeSample(
  double timestamp_s, const std::string & phase, std::size_t active_joint,
  const std::vector<double> & positions, const std::vector<double> & velocities,
  const std::vector<double> & efforts, double elapsed_s)
{
  if (!csv_) return;
  const double cycle = settle_time_s_ + excitation_duration_s_ + inter_joint_settle_s_;
  const auto selected = std::min(kJointCount - 1U, static_cast<std::size_t>(elapsed_s / cycle));
  const double local = elapsed_s - static_cast<double>(selected) * cycle;
  const double active_time = local - settle_time_s_;
  csv_ << timestamp_s << ',' << phase << ',' << active_joint;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    const bool active = phase == "excitation" && index == active_joint;
    const double command_torque = active ? excitation_scales_[index] * multisineTorque(
      excitation_amplitudes_nm_, excitation_frequencies_hz_, active_time) : 0.0;
    csv_ << ',' << positions[index] << ',' << velocities[index] << ',' << efforts[index]
         << ',' << command_torque << ',' << (active ? 0.0 : hold_kp_)
         << ',' << (active ? 0.0 : hold_kd_);
  }
  csv_ << '\n';
}

void RaitdogIdentificationController::finish(
  const std::string & status, const std::string & reason)
{
  if (finished_) return;
  finished_ = true;
  if (csv_) csv_.flush();
  if (csv_) csv_.close();
  std::ofstream metadata(metadata_path_);
  if (metadata) {
    metadata << "{\n  \"status\": \"" << status << "\",\n"
             << "  \"reason\": \"" << reason << "\",\n"
             << "  \"joint_count\": 16,\n"
             << "  \"sample_rate_hz\": " << sample_rate_hz_ << ",\n"
             << "  \"excitation_frequencies_hz\": [";
    for (std::size_t index = 0; index < excitation_frequencies_hz_.size(); ++index) {
      metadata << (index == 0U ? "" : ", ") << excitation_frequencies_hz_[index];
    }
    metadata << "],\n  \"excitation_amplitudes_nm\": [";
    for (std::size_t index = 0; index < excitation_amplitudes_nm_.size(); ++index) {
      metadata << (index == 0U ? "" : ", ") << excitation_amplitudes_nm_[index];
    }
    metadata << "],\n  \"excitation_scales\": [";
    for (std::size_t index = 0; index < excitation_scales_.size(); ++index) {
      metadata << (index == 0U ? "" : ", ") << excitation_scales_[index];
    }
    metadata << "],\n"
             << "  \"settle_time_s\": " << settle_time_s_ << ",\n"
             << "  \"excitation_duration_s\": " << excitation_duration_s_ << ",\n"
             << "  \"inter_joint_settle_s\": " << inter_joint_settle_s_ << "\n}\n";
  }
  RCLCPP_INFO(get_node()->get_logger(), "Robot identification %s: %s", status.c_str(), reason.c_str());
}

controller_interface::return_type RaitdogIdentificationController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  if (finished_) {
    setSafeCommands();
    return controller_interface::return_type::OK;
  }
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> efforts;
  if (!readStates(&positions, &velocities, &efforts)) {
    aborted_ = true;
    setSafeCommands();
    finish("aborted", "non-finite state interface");
    return controller_interface::return_type::ERROR;
  }
  if (!initialized_) {
    start_time_ = time;
    initialized_ = true;
    sample_index_ = 0U;
  }
  const double elapsed_s = (time - start_time_).seconds();
  const double cycle = settle_time_s_ + excitation_duration_s_ + inter_joint_settle_s_;
  const double total = static_cast<double>(kJointCount) * cycle;
  if (elapsed_s >= total) {
    setSafeCommands();
    finish("completed", "all 16 joints excited");
    return controller_interface::return_type::OK;
  }
  for (std::size_t index = 0; index < kJointCount; ++index) {
    if (std::abs(positions[index] - initial_positions_[index]) > max_position_delta_rad_[index] ||
      std::abs(velocities[index]) > max_velocity_rad_s_[index] ||
      std::abs(efforts[index]) > max_feedback_effort_nm_[index])
    {
      aborted_ = true;
      setSafeCommands();
      finish("aborted", "joint safety limit exceeded");
      return controller_interface::return_type::ERROR;
    }
  }
  const auto active_joint = std::min(
    kJointCount - 1U, static_cast<std::size_t>(elapsed_s / cycle));
  const double local = elapsed_s - static_cast<double>(active_joint) * cycle;
  const bool excitation = local >= settle_time_s_ && local < settle_time_s_ + excitation_duration_s_;
  setCommands(elapsed_s, active_joint, excitation);
  const double timestamp_s = static_cast<double>(sample_index_) / sample_rate_hz_;
  writeSample(timestamp_s, excitation ? "excitation" : "hold", excitation ? active_joint : kJointCount,
              positions, velocities, efforts, elapsed_s);
  ++sample_index_;
  return controller_interface::return_type::OK;
}

}  // namespace raitdog_parameter_identification

PLUGINLIB_EXPORT_CLASS(
  raitdog_parameter_identification::RaitdogIdentificationController,
  controller_interface::ControllerInterface)
