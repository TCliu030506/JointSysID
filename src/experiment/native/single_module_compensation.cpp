#include "can_timing_log.hpp"
#include <limits>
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
    if (root["settle_time_s"]) {
      error = "settle_time_s is no longer supported for compensation; remove it from the configuration";
      return false;
    }
    if (root["position_amplitude_rad"] || root["kp"] || root["kd"]) {
      error = "position trajectory settings are no longer supported; configure torque_amplitude_nm";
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
        !readDouble("duration_s", config.duration_s) ||
        !readDouble("torque_amplitude_nm", config.torque_amplitude_nm) ||
        !readDouble("excitation_frequency_hz", config.excitation_frequency_hz) ||
        !readDouble("acceleration_filter_s", config.acceleration_filter_s) ||
        !readDouble("coulomb_friction_nm", config.coulomb_friction_nm) ||
        !readDouble("viscous_damping_nms_rad", config.viscous_damping_nms_rad) ||
        !readDouble("equivalent_inertia_kgm2", config.equivalent_inertia_kgm2) ||
        !readBool("compensation_enabled", config.compensation_enabled) ||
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
         << ",\n  \"duration_s\": " << config.duration_s
         << ",\n  \"torque_amplitude_nm\": " << config.torque_amplitude_nm
         << ",\n  \"frequency_hz\": " << config.excitation_frequency_hz
         << ",\n  \"acceleration_filter_s\": " << config.acceleration_filter_s
         << ",\n  \"coulomb_friction_nm\": " << config.coulomb_friction_nm
         << ",\n  \"viscous_damping_nms_rad\": " << config.viscous_damping_nms_rad
         << ",\n  \"equivalent_inertia_kgm2\": " << config.equivalent_inertia_kgm2
         << ",\n  \"compensation_enabled\": "
         << (config.compensation_enabled ? "true" : "false")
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

Torque reference:
  --sample-rate HZ             Command/logging rate (default: 500)
  --duration SEC               Motion duration (default: 10)
  --amplitude NM               Desired output torque sine amplitude (default: 0.2)
  --frequency HZ               Torque sine frequency (default: 0.1)
  --acceleration-filter SEC    Feedback acceleration filter time constant

Configuration:
  --config FILE                YAML configuration file; CLI values override YAML

Identified model:
  --friction NM                Coulomb friction f
  --damping NM_S_PER_RAD       Viscous damping b
  --inertia KGM2               Equivalent inertia I
  --no-compensation            Send the reference torque without compensation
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
  else if (!std::isfinite(config.duration_s) || config.duration_s <= 0.0)
    error = "duration must be finite and positive";
  else if (!(config.torque_amplitude_nm > 0.0) || !(config.excitation_frequency_hz > 0.0) ||
           !std::isfinite(config.torque_amplitude_nm) || !std::isfinite(config.excitation_frequency_hz))
    error = "amplitude and frequency must be positive";
  else if (!(config.acceleration_filter_s > 0.0) || !std::isfinite(config.acceleration_filter_s))
    error = "acceleration filter must be finite and positive";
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
    } else if (option == "--duration") {
      if (!parseNumber(value, config.duration_s)) { error = "invalid duration"; return false; }
    } else if (option == "--amplitude") {
      if (!parseNumber(value, config.torque_amplitude_nm)) { error = "invalid amplitude"; return false; }
    } else if (option == "--frequency") {
      if (!parseNumber(value, config.excitation_frequency_hz)) { error = "invalid frequency"; return false; }
    } else if (option == "--acceleration-filter") {
      if (!parseNumber(value, config.acceleration_filter_s)) { error = "invalid acceleration-filter"; return false; }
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

double CompensationTestRunner::targetTorque(const CompensationTestConfig& config, double time_s) {
  return config.torque_amplitude_nm * std::sin(2.0 * kPi * config.excitation_frequency_hz * time_s);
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

CompensationTestRunner::CompensationTestRunner(CompensationTestConfig config,
    std::unique_ptr<jointsysid::IMotor> motor, std::unique_ptr<TorqueSensor> sensor)
    : config_(std::move(config)), motor_(std::move(motor)), sensor_(std::move(sensor)) {}

int CompensationTestRunner::run() {
  std::string validation_error;
  if (!validate(config_, validation_error)) {
    std::cerr << "invalid compensation configuration: " << validation_error << '\n';
    return 1;
  }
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
              << " torque_amplitude_nm=" << config_.torque_amplitude_nm
              << " frequency=" << config_.excitation_frequency_hz
              << " acceleration_filter_s=" << config_.acceleration_filter_s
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
         "velocity_rad_s,estimated_acceleration_rad_s2,reference_torque_nm,"
         "compensation_torque_nm,command_torque_nm,torque_nm,sensor_torque_nm,"
         "motor_temperature_c,mos_temperature_c,actual_state,error_code,"
         "error_rank,online,valid,phase,sample_observed_timestamp_s,command_submit_begin_s,command_submit_end_s,sensor_read_begin_s,sensor_read_end_s\n";
  csv << std::setprecision(17);
  csv.flush();
  if (!csv) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "data recording failed", 0);
    return 1;
  }

  const auto planned_samples = std::ceil(config_.duration_s * config_.sample_rate_hz);
  if (!std::isfinite(planned_samples) || planned_samples > 1000000) {
    std::cerr << "run exceeds the one-million-sample recording capacity\n";
    return 1;
  }
  SampleBuffer<24, 18> samples(static_cast<std::size_t>(planned_samples) + 2);
  ExperimentPacer pacer;
  if (!pacer.ready()) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "high-resolution timer unavailable", 0);
    return 1;
  }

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
  CanTimingLog can_timing;
  auto trace_origin = ExperimentClock::now();
  if (connection.backend == "kvaser") {
    const double expected_events = std::ceil(config_.duration_s * 1000.0 /
        config_.transmit_period_ms * 1.0 * 3.5);
    if (expected_events > 4000000) {
      std::cerr << "run exceeds CAN timing buffer capacity\n";
      return 1;
    }
    if (!can_timing.open(config_.output_dir / "compensation_measurements.can.csv",
                         static_cast<std::size_t>(expected_events) + 10000)) {
      std::cerr << "failed to open CAN timing log\n";
      return 1;
    }
    connection.timing_sink = [&](const motor_control::CanTimingEvent& event) noexcept {
      can_timing.append(event);
    };
  }
  auto bus = motor_ ? std::move(motor_) : jointsysid::makeJmcuMotor(connection);
  if (!bus->connect()) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "CAN open failed", 0);
    can_timing.save(trace_origin);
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
    if (enabled) {
      if (status == "completed") for (int index = 0; index < 5; ++index) {
        bus->sendMitCommand(safe_command);
        std::this_thread::sleep_for(10ms);
      }
    }
    bus->disable();
    bus->close();
    const auto discontinuous_feedback =
        bus->statistics().discontinuous_feedback;
    const bool can_saved = can_timing.save(trace_origin);
    const bool saved = samples.save(csv, "trajectory");
    metadata_ok = writeMetadata(config_, metadata_path, initial_position,
                  saved && can_saved ? status : "aborted",
                  !saved ? "data recording failed" : !can_saved ? "CAN timing log incomplete" : reason,
                  discontinuous_feedback) && saved && can_saved;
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
  motor_control::MotorCommand initial_command{};
  initial_command.position_rad = initial_position;
  if (!bus->sendMitCommand(initial_command) || !bus->enable()) {
    safeShutdown("aborted", "enable command failed");
    std::cerr << "enable command failed: " << bus->lastError() << '\n';
    return 1;
  }
  enabled = true;

  std::cout << "running compensation test; compensation="
            << (config_.compensation_enabled ? "on" : "off")
            << ", press Ctrl+C for safe stop\n";
  const auto period = std::chrono::ceil<ExperimentClock::duration>(
      std::chrono::duration<double>(1.0 / config_.sample_rate_hz));
  const auto start = ExperimentClock::now();
  trace_origin = start;
  auto next_sample = start;
  auto last_submit = start;
  const auto command_timeout = jointsysid::commandTimeout(connection.transmit_period);
  const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(config_.duration_s));
  std::string stop_reason = "completed";
  bool completed = true;
  std::uint64_t sample_index = 0;
  double previous_velocity = state->velocity_rad_s;
  auto previous_feedback_time = state->received_at;
  double acceleration = 0.0;

  while (!stop_requested && std::chrono::steady_clock::now() < end) {
    const auto now = std::chrono::steady_clock::now();
    const double timestamp_s = elapsedSeconds(now, start);
    state = bus->readState();
    const auto state_observed = ExperimentClock::now();
    const auto health = bus->health();
    if (!health.running || !health.transport_open || health.statistics.transport_errors != 0) {
      completed = false;
      stop_reason = "CAN bus health failure";
    } else if (!state || !state->valid || !state->online ||
               ExperimentClock::now() - state->received_at > feedback_timeout) {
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
    } else if (std::abs(state->torque_nm) > config_.max_torque_nm) {
      completed = false;
      stop_reason = "torque safety limit exceeded";
    }
    if (!completed) break;
    if (state->received_at > previous_feedback_time) {
      const double dt = std::chrono::duration<double>(state->received_at - previous_feedback_time).count();
      const double derivative = (state->velocity_rad_s - previous_velocity) / dt;
      const double alpha = dt / (config_.acceleration_filter_s + dt);
      acceleration += alpha * (derivative - acceleration);
      previous_feedback_time = state->received_at;
      previous_velocity = state->velocity_rad_s;
    }
    const double reference = targetTorque(config_, timestamp_s);
    const double compensation = feedforwardTorque(config_, state->velocity_rad_s, acceleration);
    const double estimated_total = reference + compensation;
    if (!std::isfinite(estimated_total) || std::abs(estimated_total) > config_.max_torque_nm) {
      completed = false;
      stop_reason = "target torque safety limit exceeded";
      break;
    }
    motor_control::MotorCommand command{};
    command.position_rad = initial_position;
    command.torque_nm = estimated_total;
    const auto submit_begin = ExperimentClock::now();
    if (submit_begin - last_submit >= command_timeout) {
      completed = false;
      stop_reason = "command submission deadline missed";
      break;
    }
    if (!bus->sendMitCommand(command)) {
      completed = false;
      stop_reason = "command submission failed";
      break;
    }
    const auto submit_end = ExperimentClock::now();
    last_submit = submit_begin;

    const double missing = std::numeric_limits<double>::quiet_NaN();
    const auto sensor_begin = ExperimentClock::now();
    const auto sensor_torque = sensor_ ? sensor_->readTorqueNm() : std::nullopt;
    const auto sensor_end = ExperimentClock::now();
    if (!samples.append({
        timestamp_s, elapsedSeconds(state->received_at, start),
        1000 * elapsedSeconds(state_observed, state->received_at), state->position_rad,
        state->velocity_rad_s, acceleration, reference, compensation, estimated_total, state->torque_nm,
        sensor_torque.value_or(missing), state->motor_temperature_c.value_or(missing),
        state->mos_temperature_c.value_or(missing), double(state->actual_state), double(state->error_code),
        double(state->error_rank), double(state->online), double(state->valid), missing, timestamp_s,
        elapsedSeconds(submit_begin, start), elapsedSeconds(submit_end, start),
        sensor_ ? elapsedSeconds(sensor_begin, start) : missing,
        sensor_ ? elapsedSeconds(sensor_end, start) : missing})) {
      completed = false;
      stop_reason = "sample buffer exhausted";
      break;
    }
    ++sample_index;
    if (!pacer.waitNext(next_sample, period)) {
      completed = false;
      stop_reason = "high-resolution timer failed";
      break;
    }
  }
  if (stop_requested) {
    completed = false;
    stop_reason = "stop requested";
  }
  safeShutdown(completed ? "completed" : "aborted", stop_reason);
  const auto discontinuous_feedback =
      bus->statistics().discontinuous_feedback;
  std::cout << "rejected discontinuous feedback frames: "
            << discontinuous_feedback << '\n';
  std::cout << "recorded samples: " << sample_index << '\n';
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
