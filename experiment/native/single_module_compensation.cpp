#include "single_module_compensation.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>


#include <yaml-cpp/yaml.h>

#include <motor_control/motor_bus.hpp>
#include "motor.hpp"

namespace {

using namespace std::chrono_literals;
using raitdog_parameter_identification::CompensationTestConfig;
using raitdog_parameter_identification::CompensationTestRunner;

constexpr double kPi = 3.14159265358979323846;
volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int) { stop_requested = 1; }

template <typename T>
bool parseNumber(const std::string& text, T& value) {
  try {
    std::size_t consumed = 0;
    if constexpr (std::is_integral_v<T>) {
      const auto parsed = std::stoll(text, &consumed, 0);
      if (consumed != text.size()) return false;
      value = static_cast<T>(parsed);
    } else {
      const auto parsed = std::stod(text, &consumed);
      if (consumed != text.size() || !std::isfinite(parsed)) return false;
      value = static_cast<T>(parsed);
    }
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool requireValue(int& index, int argc, char** argv, std::string& value,
                  std::string& error) {
  if (index + 1 >= argc) {
    error = std::string("missing value for ") + argv[index];
    return false;
  }
  value = argv[++index];
  return true;
}

bool loadYamlConfig(const std::filesystem::path& path,
                    CompensationTestConfig& config,
                    std::string& error) {
  try {
    std::ifstream config_stream(path);
    if (!config_stream) { error = "cannot open config: " + path.u8string(); return false; }
    const YAML::Node root = YAML::Load(config_stream);
    if (!root.IsMap()) {
      error = "config file must contain a YAML mapping";
      return false;
    }

    const auto readDouble = [&](const char* key, double& target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsScalar()) {
        error = std::string("config key must be scalar: ") + key;
        return false;
      }
      if (!parseNumber(node.Scalar(), target)) {
        error = std::string("invalid numeric config key: ") + key;
        return false;
      }
      return true;
    };
    const auto readInt = [&](const char* key, int& target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsScalar() || !parseNumber(node.Scalar(), target)) {
        error = std::string("invalid integer config key: ") + key;
        return false;
      }
      return true;
    };
    const auto readUint = [&](const char* key, std::uint32_t& target) {
      const auto node = root[key];
      if (!node) return true;
      long long parsed = 0;
      if (!node.IsScalar() || !parseNumber(node.Scalar(), parsed) || parsed < 0 ||
          parsed > 0x7fffffff) {
        error = std::string("invalid CAN ID config key: ") + key;
        return false;
      }
      target = static_cast<std::uint32_t>(parsed);
      return true;
    };
    const auto readBool = [&](const char* key, bool& target) {
      const auto node = root[key];
      if (!node) return true;
      try {
        target = node.as<bool>();
      } catch (const YAML::Exception&) {
        error = std::string("invalid boolean config key: ") + key;
        return false;
      }
      return true;
    };
    const auto readString = [&](const char* key, std::string& target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsScalar()) {
        error = std::string("config key must be scalar: ") + key;
        return false;
      }
      target = node.Scalar();
      return true;
    };

    int node = static_cast<int>(config.node);
    std::string output_dir = config.output_dir.u8string();
    if (!readString("torque_source", config.torque_source) ||
        !readString("axis_side", config.axis_side) ||
        !readString("load_description", config.load_description) ||
        !readString("backend", config.backend) || !readInt("channel", config.channel) ||
        !readString("interface", config.interface_name) ||
        !readInt("bitrate", config.bitrate) || !readInt("transmit_period_ms", config.transmit_period_ms) || !readInt("node", node) ||
        !readUint("command_id", config.command_id) ||
        !readUint("feedback_id", config.feedback_id) ||
        !readDouble("sample_rate_hz", config.sample_rate_hz) ||
        !readDouble("settle_time_s", config.settle_time_s) ||
        !readDouble("duration_s", config.duration_s) ||
        !readDouble("position_amplitude_rad", config.position_amplitude_rad) ||
        !readDouble("excitation_frequency_hz", config.excitation_frequency_hz) ||
        !readDouble("kp", config.kp) || !readDouble("kd", config.kd) ||
        !readDouble("coulomb_friction_nm", config.coulomb_friction_nm) ||
        !readDouble("viscous_damping_nms_rad", config.viscous_damping_nms_rad) ||
        !readDouble("equivalent_inertia_kgm2", config.equivalent_inertia_kgm2) ||
        !readBool("compensation_enabled", config.compensation_enabled) ||
        !readBool("plot_enabled", config.plot_enabled) ||
        !readBool("feedback_continuity_enabled", config.feedback_continuity_enabled) ||
        !readDouble("max_position_delta_rad", config.max_position_delta_rad) ||
        !readDouble("max_velocity_rad_s", config.max_velocity_rad_s) ||
        !readDouble("max_torque_nm", config.max_torque_nm) ||
        !readDouble("max_temperature_c", config.max_temperature_c) ||
        !readDouble("startup_timeout_s", config.startup_timeout_s) ||
        !readDouble("feedback_timeout_s", config.feedback_timeout_s) ||
        !readString("output_dir", output_dir)) {
      return false;
    }
    if (node < 1 || node > 255) {
      error = "config node must be between 1 and 255";
      return false;
    }
    config.node = static_cast<std::uint8_t>(node);
    config.output_dir = std::filesystem::u8path(output_dir);
    return true;
  } catch (const YAML::Exception& exception) {
    error = "failed to load config " + path.string() + ": " + exception.what();
    return false;
  }
}

void writeJsonString(std::ostream& stream, const std::string& value) {
  stream << '"';
  for (const char character : value) {
    if (character == '"' || character == '\\') stream << '\\';
    stream << character;
  }
  stream << '"';
}

bool writeMetadata(const CompensationTestConfig& config,
                   const std::filesystem::path& path,
                   double initial_position_rad,
                   const std::string& status,
                   const std::string& reason,
                   std::uint64_t discontinuous_feedback) {
  std::ofstream stream(path);
  if (!stream) return false;
  stream << std::setprecision(17) << "{\n"
         << "  \"status\": ";
  writeJsonString(stream, status);
  stream << ",\n  \"reason\": ";
  writeJsonString(stream, reason);
  stream << ",\n  \"backend\": ";
  writeJsonString(stream, config.backend.empty() ? "auto" : config.backend);
  stream << ",\n  \"channel\": " << config.channel;
  stream << ",\n  \"interface\": ";
  writeJsonString(stream, config.interface_name);
  stream << ",\n  \"node\": " << static_cast<int>(config.node)
         << ",\n  \"command_id\": " << config.command_id
         << ",\n  \"feedback_id\": " << config.feedback_id
         << ",\n  \"initial_position_rad\": " << initial_position_rad
         << ",\n  \"transmit_period_ms\": " << config.transmit_period_ms
         << ",\n  \"sample_rate_hz\": " << config.sample_rate_hz
         << ",\n  \"settle_time_s\": " << config.settle_time_s
         << ",\n  \"duration_s\": " << config.duration_s
         << ",\n  \"position_amplitude_rad\": " << config.position_amplitude_rad
         << ",\n  \"frequency_hz\": " << config.excitation_frequency_hz
         << ",\n  \"kp\": " << config.kp
         << ",\n  \"kd\": " << config.kd
         << ",\n  \"coulomb_friction_nm\": " << config.coulomb_friction_nm
         << ",\n  \"viscous_damping_nms_rad\": " << config.viscous_damping_nms_rad
         << ",\n  \"equivalent_inertia_kgm2\": " << config.equivalent_inertia_kgm2
         << ",\n  \"compensation_enabled\": "
         << (config.compensation_enabled ? "true" : "false")
         << ",\n  \"plot_enabled\": " << (config.plot_enabled ? "true" : "false")
         << ",\n  \"max_position_delta_rad\": " << config.max_position_delta_rad
         << ",\n  \"max_velocity_rad_s\": " << config.max_velocity_rad_s
         << ",\n  \"max_torque_nm\": " << config.max_torque_nm
         << ",\n  \"max_temperature_c\": " << config.max_temperature_c
         << ",\n  \"feedback_continuity_enabled\": "
         << (config.feedback_continuity_enabled ? "true" : "false")
         << ",\n  \"discontinuous_feedback_frames\": "
         << discontinuous_feedback
         << ",\n  \"torque_source\": ";
  writeJsonString(stream, config.torque_source);
  stream << ",\n  \"axis_side\": ";
  writeJsonString(stream, config.axis_side);
  stream << ",\n  \"load_description\": ";
  writeJsonString(stream, config.load_description);
  stream << ",\n  \"torque_unit\": \"Nm\","
         << "\n  \"velocity_unit\": \"rad/s\","
         << "\n  \"identification_time_axis\": \"timestamp_s\""
         << "\n}\n";
  stream.flush();
  return static_cast<bool>(stream);
}

}  // namespace

namespace raitdog_parameter_identification {

std::string CompensationTestRunner::usage() {
  return R"USAGE(Usage:
  single_module_compensation_test [options]

CAN:
  --interface NAME             SocketCAN interface (default: can0)
  --node N                     Motor node (default: 2)
  --command-id ID              Command CAN ID (default: 0x002)
  --feedback-id ID             Feedback CAN ID (default: 0x006)
  --bitrate BPS                CAN bitrate (default: 1000000)

Trajectory and controller:
  --sample-rate HZ             Command/logging rate (default: 500)
  --settle-time SEC            Initial hold time (default: 2)
  --duration SEC               Motion duration (default: 10)
  --amplitude RAD              Position sine amplitude (default: 0.2)
  --frequency HZ               Position sine frequency (default: 0.1)
  --kp VALUE                   Position gain (default: 10)
  --kd VALUE                   Velocity gain (default: 0.2)

Configuration:
  --config FILE                YAML configuration file; CLI values override YAML

Identified model:
  --friction NM                Coulomb friction f
  --damping NM_S_PER_RAD       Viscous damping b
  --inertia KGM2               Equivalent inertia I
  --no-compensation            Send zero feedforward torque
  --no-plot                    Do not generate tracking_position.png and tracking_velocity.png
  --feedback-continuity        Enable feedback position continuity check (default)
  --no-feedback-continuity     Disable feedback position continuity check

Safety and output:
  --max-position-delta RAD     Position range around initial angle (default: 0.5)
  --max-velocity RAD_PER_SEC   Absolute velocity limit (default: 8)
  --max-torque NM              Estimated/feedback torque limit (default: 20)
  --max-temperature C          Motor/MOS temperature limit (default: 80)
  --output DIR                 Output directory
  --overwrite                  Permit reuse of an existing output directory
  --dry-run                    Validate and print configuration without opening CAN
  --help                       Show this help
)USAGE";
}

bool CompensationTestRunner::validate(const CompensationTestConfig& config,
                                       std::string& error) {
  if (config.transmit_period_ms < 1) error = "transmit_period_ms must be positive";
  else if (config.channel < 0) error = "channel must be non-negative";
  else if (!config.backend.empty() && config.backend != "socketcan" && config.backend != "kvaser") error = "unknown backend";
  else if (config.interface_name.empty()) error = "interface must not be empty";
  else if (config.bitrate != 1'000'000) error = "SocketCAN currently requires bitrate 1000000";
  else if (config.node == 0) error = "node must be non-zero";
  else if (config.command_id == 0 || config.feedback_id == 0) error = "CAN IDs must be non-zero";
  else if (config.command_id > 0x7ff || config.feedback_id > 0x7ff)
    error = "CAN IDs must be standard 11-bit IDs";
  else if (config.command_id == config.feedback_id)
    error = "command-id and feedback-id must differ";
  else if (config.sample_rate_hz < 100.0)
    error = "sample-rate must be at least 100 Hz";
  else if (config.settle_time_s < 0.0 || config.duration_s <= 0.0)
    error = "settle-time must be non-negative and duration must be positive";
  else if (!(config.position_amplitude_rad > 0.0) || !(config.excitation_frequency_hz > 0.0))
    error = "amplitude and frequency must be positive";
  else if (config.kp < 0.0 || config.kd < 0.0)
    error = "kp and kd must be non-negative";
  else if (config.coulomb_friction_nm < 0.0)
    error = "friction must be non-negative";
  else if (config.viscous_damping_nms_rad < 0.0)
    error = "damping must be non-negative";
  else if (config.equivalent_inertia_kgm2 < 0.0)
    error = "inertia must be non-negative";
  else if (!(config.max_position_delta_rad > 0.0) || !(config.max_velocity_rad_s > 0.0) ||
           !(config.max_torque_nm > 0.0) || !(config.max_temperature_c > 0.0))
    error = "safety limits must be positive";
  else if (!(config.startup_timeout_s > 0.0) || !(config.feedback_timeout_s > 0.0))
    error = "timeouts must be positive";
  else if (config.output_dir.empty()) error = "output directory must not be empty";
  else return true;
  return false;
}

bool CompensationTestRunner::parseArguments(int argc, char** argv,
                                             CompensationTestConfig& config,
                                             std::string& error) {
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) != "--config") continue;
    if (index + 1 >= argc) {
      error = "missing value for --config";
      return false;
    }
    if (!loadYamlConfig(std::filesystem::u8path(argv[index + 1]), config, error)) return false;
    ++index;
  }

  for (int index = 1; index < argc; ++index) {
    const std::string option = argv[index];
    if (option == "--help" || option == "-h") continue;
    if (option == "--config") {
      if (index + 1 >= argc) {
        error = "missing value for --config";
        return false;
      }
      ++index;
      continue;
    }
    if (option == "--overwrite") {
      config.overwrite = true;
      continue;
    }
    if (option == "--dry-run") {
      config.dry_run = true;
      continue;
    }
    if (option == "--enable-compensation") {
      config.compensation_enabled = true;
      continue;
    }
    if (option == "--no-compensation") {
      config.compensation_enabled = false;
      continue;
    }
    if (option == "--no-plot") {
      config.plot_enabled = false;
      continue;
    }
    if (option == "--feedback-continuity") {
      config.feedback_continuity_enabled = true;
      continue;
    }
    if (option == "--no-feedback-continuity") {
      config.feedback_continuity_enabled = false;
      continue;
    }

    std::string value;
    if (!requireValue(index, argc, argv, value, error)) return false;
    if (option == "--interface") config.interface_name = value;
    else if (option == "--node") {
      int parsed = 0;
      if (!parseNumber(value, parsed) || parsed < 1 || parsed > 255) { error = "invalid node"; return false; }
      config.node = static_cast<std::uint8_t>(parsed);
    } else if (option == "--command-id") {
      if (!parseNumber(value, config.command_id)) { error = "invalid command-id"; return false; }
    } else if (option == "--feedback-id") {
      if (!parseNumber(value, config.feedback_id)) { error = "invalid feedback-id"; return false; }
    } else if (option == "--bitrate") {
      if (!parseNumber(value, config.bitrate)) { error = "invalid bitrate"; return false; }
    } else if (option == "--sample-rate") {
      if (!parseNumber(value, config.sample_rate_hz)) { error = "invalid sample-rate"; return false; }
    } else if (option == "--settle-time") {
      if (!parseNumber(value, config.settle_time_s)) { error = "invalid settle-time"; return false; }
    } else if (option == "--duration") {
      if (!parseNumber(value, config.duration_s)) { error = "invalid duration"; return false; }
    } else if (option == "--amplitude") {
      if (!parseNumber(value, config.position_amplitude_rad)) { error = "invalid amplitude"; return false; }
    } else if (option == "--frequency") {
      if (!parseNumber(value, config.excitation_frequency_hz)) { error = "invalid frequency"; return false; }
    } else if (option == "--kp") {
      if (!parseNumber(value, config.kp)) { error = "invalid kp"; return false; }
    } else if (option == "--kd") {
      if (!parseNumber(value, config.kd)) { error = "invalid kd"; return false; }
    } else if (option == "--friction") {
      if (!parseNumber(value, config.coulomb_friction_nm)) { error = "invalid friction"; return false; }
    } else if (option == "--damping") {
      if (!parseNumber(value, config.viscous_damping_nms_rad)) { error = "invalid damping"; return false; }
    } else if (option == "--inertia") {
      if (!parseNumber(value, config.equivalent_inertia_kgm2)) { error = "invalid inertia"; return false; }
    } else if (option == "--max-position-delta") {
      if (!parseNumber(value, config.max_position_delta_rad)) { error = "invalid max-position-delta"; return false; }
    } else if (option == "--max-velocity") {
      if (!parseNumber(value, config.max_velocity_rad_s)) { error = "invalid max-velocity"; return false; }
    } else if (option == "--max-torque") {
      if (!parseNumber(value, config.max_torque_nm)) { error = "invalid max-torque"; return false; }
    } else if (option == "--max-temperature") {
      if (!parseNumber(value, config.max_temperature_c)) { error = "invalid max-temperature"; return false; }
    } else if (option == "--output") {
      config.output_dir = std::filesystem::u8path(value);
    } else {
      error = "unknown option: " + option;
      return false;
    }
  }
  return validate(config, error);
}

CompensationTrajectory CompensationTestRunner::trajectory(
    const CompensationTestConfig& config, double time_s, double initial_position_rad) {
  if (time_s < config.settle_time_s) {
    return CompensationTrajectory{initial_position_rad, 0.0, 0.0};
  }
  const double omega = 2.0 * kPi * config.excitation_frequency_hz;
  const double phase = omega * (time_s - config.settle_time_s);
  return CompensationTrajectory{
      initial_position_rad + config.position_amplitude_rad * std::sin(phase),
      config.position_amplitude_rad * omega * std::cos(phase),
      -config.position_amplitude_rad * omega * omega * std::sin(phase)};
}

double CompensationTestRunner::feedforwardTorque(
    const CompensationTestConfig& config, double desired_velocity_rad_s,
    double desired_acceleration_rad_s2) {
  if (!config.compensation_enabled) return 0.0;
  const double coulomb = desired_velocity_rad_s > 1e-9
                             ? config.coulomb_friction_nm
                             : desired_velocity_rad_s < -1e-9
                                   ? -config.coulomb_friction_nm
                                   : 0.0;
  return coulomb + config.viscous_damping_nms_rad * desired_velocity_rad_s +
         config.equivalent_inertia_kgm2 * desired_acceleration_rad_s2;
}

TrackingMetrics CompensationTestRunner::summarizeTracking(
    const std::vector<TrackingSample>& samples) {
  TrackingMetrics metrics;
  metrics.sample_count = samples.size();
  if (samples.empty()) return metrics;

  double position_squared_sum = 0.0;
  double position_abs_sum = 0.0;
  double velocity_squared_sum = 0.0;
  for (const auto& sample : samples) {
    const double position_error = sample.target_position_rad - sample.position_rad;
    const double velocity_error = sample.target_velocity_rad_s - sample.velocity_rad_s;
    position_squared_sum += position_error * position_error;
    position_abs_sum += std::abs(position_error);
    velocity_squared_sum += velocity_error * velocity_error;
    metrics.position_error_max_abs_rad =
        std::max(metrics.position_error_max_abs_rad, std::abs(position_error));
    metrics.velocity_error_max_abs_rad_s =
        std::max(metrics.velocity_error_max_abs_rad_s, std::abs(velocity_error));
  }
  const double count = static_cast<double>(samples.size());
  metrics.position_error_rms_rad = std::sqrt(position_squared_sum / count);
  metrics.position_error_mean_abs_rad = position_abs_sum / count;
  metrics.velocity_error_rms_rad_s = std::sqrt(velocity_squared_sum / count);
  return metrics;
}

CompensationTestRunner::CompensationTestRunner(CompensationTestConfig config,
    std::unique_ptr<jointsysid::IMotor> motor)
    : config_(std::move(config)), motor_(std::move(motor)) {}

int CompensationTestRunner::run() {
  if (config_.dry_run) {
    std::cout << "dry-run: no CAN interface will be opened\n"
              << "  backend=" << (config_.backend.empty() ? "auto" : config_.backend)
              << " channel=" << config_.channel
              << " interface=" << config_.interface_name
              << " node=" << static_cast<int>(config_.node)
              << " command_id=0x" << std::hex << config_.command_id
              << " feedback_id=0x" << config_.feedback_id << std::dec << "\n"
              << "  model f=" << config_.coulomb_friction_nm
              << " b=" << config_.viscous_damping_nms_rad
              << " I=" << config_.equivalent_inertia_kgm2 << "\n"
              << "  compensation=" << (config_.compensation_enabled ? "on" : "off")
              << " amplitude=" << config_.position_amplitude_rad
              << " frequency=" << config_.excitation_frequency_hz
              << " kp=" << config_.kp << " kd=" << config_.kd
              << " feedback_continuity="
              << (config_.feedback_continuity_enabled ? "on" : "off") << '\n';
    return 0;
  }

  if (std::filesystem::exists(config_.output_dir) && !config_.overwrite) {
    std::cerr << "output directory already exists: " << config_.output_dir
              << "; pass --overwrite to reuse it\n";
    return 1;
  }
  std::filesystem::create_directories(config_.output_dir);
  const auto csv_path = config_.output_dir / "compensation_measurements.csv";
  const auto metadata_path = config_.output_dir / "metadata.json";
  std::ofstream csv(csv_path);
  if (!csv) {
    std::cerr << "failed to open output file: " << csv_path << '\n';
    return 1;
  }
  csv << "timestamp_s,feedback_received_timestamp_s,feedback_age_ms,position_rad,"
         "velocity_rad_s,target_position_rad,target_velocity_rad_s,target_acceleration_rad_s2,"
         "feedforward_torque_nm,estimated_total_torque_nm,torque_nm,position_error_rad,"
         "velocity_error_rad_s,motor_temperature_c,mos_temperature_c,actual_state,error_code,"
         "error_rank,online,valid,phase,sample_observed_timestamp_s\n";
  csv << std::setprecision(17);

  if (!writeMetadata(config_, metadata_path, 0.0, "starting", "", 0)) {
    std::cerr << "failed to write metadata\n";
    return 1;
  }

  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);
#ifdef _WIN32
  std::signal(SIGBREAK, handleSignal);
#endif
  stop_requested = 0;
  const auto feedback_timeout = std::max(
      1ms, std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::duration<double>(config_.feedback_timeout_s)));
  jointsysid::MotorConnection connection;
  connection.backend = config_.backend;
  connection.channel = config_.channel;
  connection.interface_name = config_.interface_name;
  connection.bitrate = config_.bitrate;
  connection.node = config_.node;
  connection.command_id = config_.command_id;
  connection.feedback_id = config_.feedback_id;
  connection.feedback_timeout = feedback_timeout;
  connection.transmit_period = std::chrono::milliseconds(config_.transmit_period_ms);
  connection.feedback_continuity_enabled = config_.feedback_continuity_enabled;
  auto bus = motor_ ? std::move(motor_) : jointsysid::makeJmcuMotor(connection);
  if (!bus->connect()) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "CAN open failed", 0);
    std::cerr << "CAN open failed: " << bus->lastError() << '\n';
    return 1;
  }

  double initial_position = 0.0;
  bool enabled = false;
  bool shutdown_done = false;
  bool metadata_ok = true;
  auto safeShutdown = [&](const std::string& status, const std::string& reason) {
    if (shutdown_done) return;
    shutdown_done = true;
    motor_control::MotorCommand safe_command{};
    safe_command.position_rad = initial_position;
    safe_command.kp = config_.kp;
    safe_command.kd = config_.kd;
    if (enabled) {
      if (status == "completed") for (int index = 0; index < 5; ++index) {
        bus->sendMitCommand(safe_command);
        std::this_thread::sleep_for(10ms);
      }
      bus->disable();
    }
    bus->close();
    csv.flush();
    const auto discontinuous_feedback =
        bus->statistics().discontinuous_feedback;
    metadata_ok = writeMetadata(config_, metadata_path, initial_position, status, reason,
                  discontinuous_feedback);
  };

  std::cout << "waiting for valid feedback from node " << static_cast<int>(config_.node)
            << " on " << config_.interface_name << "...\n";
  const auto startup_deadline = std::chrono::steady_clock::now() +
                                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(config_.startup_timeout_s));
  std::optional<motor_control::MotorState> state;
  while (!stop_requested && std::chrono::steady_clock::now() < startup_deadline) {
    state = bus->readState();
    if (state && state->valid && state->online && state->error_code == 0 && state->error_rank == 0)
      break;
    std::this_thread::sleep_for(5ms);
  }
  if (stop_requested) {
    safeShutdown("aborted", "stop requested while waiting for feedback");
    return 1;
  }
  if (!state || !state->valid || !state->online) {
    safeShutdown("aborted", "feedback startup timeout");
    std::cerr << "feedback startup timeout\n";
    return 1;
  }
  if (state->error_code != 0 || state->error_rank != 0) {
    safeShutdown("aborted", "motor fault before enable");
    std::cerr << "motor fault before enable\n";
    return 1;
  }
  initial_position = state->position_rad;
  const auto initial_trajectory = trajectory(config_, 0.0, initial_position);
  motor_control::MotorCommand initial_command{};
  initial_command.position_rad = initial_trajectory.position_rad;
  initial_command.velocity_rad_s = 0.0;
  initial_command.kp = config_.kp;
  initial_command.kd = config_.kd;
  if (!bus->sendMitCommand(initial_command) || !bus->enable()) {
    safeShutdown("aborted", "enable command failed");
    std::cerr << "enable command failed: " << bus->lastError() << '\n';
    return 1;
  }
  enabled = true;

  std::cout << "running compensation test; compensation="
            << (config_.compensation_enabled ? "on" : "off")
            << ", press Ctrl+C for safe stop\n";
  const auto period = std::chrono::duration<double>(1.0 / config_.sample_rate_hz);
  const auto start = std::chrono::steady_clock::now();
  auto next_sample = start;
  const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(
                                      config_.settle_time_s + config_.duration_s));
  std::string stop_reason = "completed";
  bool completed = true;
  std::uint64_t sample_index = 0;
  std::vector<TrackingSample> tracking_samples;
  tracking_samples.reserve(static_cast<std::size_t>(config_.duration_s * config_.sample_rate_hz));

  while (!stop_requested && std::chrono::steady_clock::now() < end) {
    const auto now = std::chrono::steady_clock::now();
    const double timestamp_s = static_cast<double>(sample_index) / config_.sample_rate_hz;
    state = bus->readState();
    const auto reference = trajectory(config_, timestamp_s, initial_position);
    const double position_error = reference.position_rad - (state ? state->position_rad : 0.0);
    const double velocity_error = reference.velocity_rad_s - (state ? state->velocity_rad_s : 0.0);
    const double feedforward = feedforwardTorque(
        config_, reference.velocity_rad_s, reference.acceleration_rad_s2);
    const double estimated_total = feedforward + config_.kp * position_error +
                                   config_.kd * velocity_error;
    motor_control::MotorCommand command{};
    command.position_rad = reference.position_rad;
    command.velocity_rad_s = reference.velocity_rad_s;
    command.torque_nm = feedforward;
    command.kp = config_.kp;
    command.kd = config_.kd;

    const auto health = bus->health();
    if (!health.running || !health.transport_open || health.statistics.transport_errors != 0) {
      completed = false;
      stop_reason = "CAN bus health failure";
    } else if (!state || !state->valid || !state->online) {
      completed = false;
      stop_reason = "feedback invalid or timed out";
    } else if (state->error_code != 0 || state->error_rank != 0) {
      completed = false;
      stop_reason = "motor reported a fault";
    } else if ((state->motor_temperature_c && *state->motor_temperature_c > config_.max_temperature_c) ||
               (state->mos_temperature_c && *state->mos_temperature_c > config_.max_temperature_c)) {
      completed = false;
      stop_reason = "temperature safety limit exceeded";
    } else if (std::abs(state->position_rad - initial_position) > config_.max_position_delta_rad) {
      completed = false;
      stop_reason = "position safety limit exceeded";
    } else if (std::abs(state->velocity_rad_s) > config_.max_velocity_rad_s) {
      completed = false;
      stop_reason = "velocity safety limit exceeded";
    } else if (std::abs(estimated_total) > config_.max_torque_nm ||
               std::abs(state->torque_nm) > config_.max_torque_nm) {
      completed = false;
      stop_reason = "torque safety limit exceeded";
    }
    if (!completed) break;
    if (!bus->sendMitCommand(command)) {
      completed = false;
      stop_reason = "command transmission failed";
      break;
    }

    const double feedback_timestamp_s =
        std::chrono::duration<double>(state->received_at - start).count();
    const double feedback_age_ms =
        std::chrono::duration<double, std::milli>(now - state->received_at).count();
    const auto motor_temperature = state->motor_temperature_c
                                       ? std::to_string(*state->motor_temperature_c)
                                       : "";
    const auto mos_temperature = state->mos_temperature_c
                                    ? std::to_string(*state->mos_temperature_c)
                                    : "";
    csv << timestamp_s << ',' << feedback_timestamp_s << ',' << feedback_age_ms << ','
        << state->position_rad << ',' << state->velocity_rad_s << ','
        << reference.position_rad << ',' << reference.velocity_rad_s << ','
        << reference.acceleration_rad_s2 << ',' << feedforward << ',' << estimated_total << ','
        << state->torque_nm << ',' << position_error << ',' << velocity_error << ','
        << motor_temperature << ',' << mos_temperature << ','
        << static_cast<int>(state->actual_state) << ',' << static_cast<int>(state->error_code)
        << ',' << static_cast<int>(state->error_rank) << ',' << state->online << ','
        << state->valid << ',' << (timestamp_s < config_.settle_time_s ? "hold" : "trajectory")
        << ',' << std::chrono::duration<double>(now - start).count() << '\n';
    if (timestamp_s >= config_.settle_time_s) {
      tracking_samples.push_back(TrackingSample{
          reference.position_rad, state->position_rad,
          reference.velocity_rad_s, state->velocity_rad_s});
    }

    if (!csv) {
      completed = false;
      stop_reason = "data recording failed";
      break;
    }
    ++sample_index;
    next_sample += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    std::this_thread::sleep_until(next_sample);
  }
  if (stop_requested) {
    completed = false;
    stop_reason = "stop requested";
  }
  csv.flush();
  if (!csv) {
    completed = false;
    stop_reason = "data recording failed";
  }
  safeShutdown(completed ? "completed" : "aborted", stop_reason);
  const auto discontinuous_feedback =
      bus->statistics().discontinuous_feedback;
  std::cout << "rejected discontinuous feedback frames: "
            << discontinuous_feedback << '\n';
  const auto metrics = summarizeTracking(tracking_samples);
  std::cout << std::fixed << std::setprecision(6)
            << "tracking summary: samples=" << metrics.sample_count << '\n'
            << "  position error RMS: " << metrics.position_error_rms_rad << " rad\n"
            << "  position error mean abs: " << metrics.position_error_mean_abs_rad << " rad\n"
            << "  position error max abs: " << metrics.position_error_max_abs_rad << " rad\n"
            << "  velocity error RMS: " << metrics.velocity_error_rms_rad_s << " rad/s\n"
            << "  velocity error max abs: " << metrics.velocity_error_max_abs_rad_s << " rad/s\n";
  if (!metadata_ok) {
    std::cerr << "failed to write final metadata\n";
    return 1;
  }
  if (completed) {
    std::cout << "completed; compensation data: " << csv_path << '\n';
    return 0;
  }
  std::cerr << "compensation test stopped safely: " << stop_reason << '\n';
  return 1;
}

}  // namespace raitdog_parameter_identification
