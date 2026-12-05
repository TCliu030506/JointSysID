#include "single_module_identification.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>


#include <motor_control/motor_bus.hpp>
#include "motor.hpp"
#include <yaml-cpp/yaml.h>

namespace {

using namespace std::chrono_literals;
using raitdog_parameter_identification::SingleModuleConfig;
constexpr double kPi = 3.14159265358979323846;

volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int) { stop_requested = 1; }

bool pathExists(const std::string &path) {
  return std::filesystem::exists(std::filesystem::u8path(path));
}

bool createDirectories(const std::string &path, std::string &error) {
  if (path.empty()) {
    error = "output directory must not be empty";
    return false;
  }
  std::error_code ec;
  const auto target = std::filesystem::u8path(path);
  std::filesystem::create_directories(target, ec);
  if (ec || !std::filesystem::is_directory(target)) {
    error = "failed to create output directory: " + path + ": " + ec.message();
    return false;
  }
  return true;
}

std::string joinPath(const std::string &directory, const char *filename) {
  if (directory.empty() || directory.back() == '/') return directory + filename;
  return directory + "/" + filename;
}

template <typename T>
bool parseNumber(const std::string &text, T &value) {
  try {
    std::size_t consumed = 0;
    if constexpr (std::is_integral_v<T>) {
      const auto parsed = std::stoll(text, &consumed, 0);
      if (consumed != text.size() ||
          parsed < static_cast<long long>(std::numeric_limits<T>::min()) ||
          parsed > static_cast<long long>(std::numeric_limits<T>::max())) {
        return false;
      }
      value = static_cast<T>(parsed);
    } else {
      const auto parsed = std::stod(text, &consumed);
      if (consumed != text.size() || !std::isfinite(parsed)) return false;
      value = static_cast<T>(parsed);
    }
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

bool requireValue(int &index, int argc, char **argv, std::string &value,
                  std::string &error) {
  if (index + 1 >= argc) {
    error = std::string("missing value for ") + argv[index];
    return false;
  }
  value = argv[++index];
  return true;
}

bool loadYamlConfig(const std::string &path, SingleModuleConfig &config,
                    std::string &error) {
  try {
    std::ifstream config_stream(std::filesystem::u8path(path));
    if (!config_stream) { error = "cannot open config: " + path; return false; }
    const YAML::Node root = YAML::Load(config_stream);
    if (!root.IsMap()) {
      error = "config file must contain a YAML mapping";
      return false;
    }

    const auto readDouble = [&](const char *key, double &target) {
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
    const auto readInt = [&](const char *key, long long &target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsScalar() || !parseNumber(node.Scalar(), target)) {
        error = std::string("invalid integer config key: ") + key;
        return false;
      }
      return true;
    };
    const auto readDoubleSequence = [&](const char *key, std::vector<double> &target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsSequence()) {
        error = std::string("config key must be a sequence: ") + key;
        return false;
      }
      std::vector<double> values;
      for (const auto &entry : node) {
        if (!entry.IsScalar()) {
          error = std::string("invalid numeric config sequence entry: ") + key;
          return false;
        }
        double value = 0.0;
        if (!parseNumber(entry.Scalar(), value)) {
          error = std::string("invalid numeric config sequence entry: ") + key;
          return false;
        }
        values.push_back(value);
      }
      target = std::move(values);
      return true;
    };
    const auto readUint = [&](const char *key, std::uint32_t &target) {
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
    const auto readBool = [&](const char *key, bool &target) {
      const auto node = root[key];
      if (!node) return true;
      try {
        target = node.as<bool>();
      } catch (const YAML::Exception &) {
        error = std::string("invalid boolean config key: ") + key;
        return false;
      }
      return true;
    };
    const auto readString = [&](const char *key, std::string &target) {
      const auto node = root[key];
      if (!node) return true;
      if (!node.IsScalar()) {
        error = std::string("config key must be scalar: ") + key;
        return false;
      }
      target = node.Scalar();
      return true;
    };

    long long channel = config.channel;
    long long period = config.transmit_period_ms;
    long long bitrate = config.bitrate;
    long long node = config.node;
    std::string output_dir = config.output_dir;
    if (!readString("torque_source", config.torque_source) ||
        !readString("axis_side", config.axis_side) ||
        !readString("load_description", config.load_description) ||
        !readString("backend", config.backend) || !readInt("channel", channel) ||
        !readString("interface", config.interface_name) ||
        !readInt("bitrate", bitrate) || !readInt("transmit_period_ms", period) || !readInt("node", node) ||
        !readUint("command_id", config.command_id) ||
        !readUint("feedback_id", config.feedback_id) ||
        !readDouble("sample_rate_hz", config.sample_rate_hz) ||
        !readDouble("settle_time_s", config.settle_time_s) ||
        !readDouble("duration_s", config.excitation_duration_s) ||
        !readDoubleSequence("excitation_frequencies_hz", config.excitation_frequencies_hz) ||
        !readDoubleSequence("excitation_amplitudes_nm", config.excitation_amplitudes_nm) ||
        !readDouble("hold_kp", config.hold_kp) ||
        !readDouble("hold_kd", config.hold_kd) ||
        !readDouble("excitation_kp", config.excitation_kp) ||
        !readDouble("excitation_kd", config.excitation_kd) ||
        !readDouble("max_position_delta_rad", config.max_position_delta_rad) ||
        !readDouble("max_velocity_rad_s", config.max_velocity_rad_s) ||
        !readDouble("max_torque_nm", config.max_torque_nm) ||
        !readDouble("max_temperature_c", config.max_temperature_c) ||
        !readDouble("startup_timeout_s", config.startup_timeout_s) ||
        !readDouble("feedback_timeout_s", config.feedback_timeout_s) ||
        !readBool("feedback_continuity_enabled", config.feedback_continuity_enabled) ||
        !readString("output_dir", output_dir)) {
      return false;
    }
    if (bitrate < std::numeric_limits<int>::min() || bitrate > std::numeric_limits<int>::max()) {
      error = "invalid integer config key: bitrate";
      return false;
    }
    if (node < 1 || node > 255) {
      error = "config node must be between 1 and 255";
      return false;
    }
    if (channel < 0 || channel > std::numeric_limits<int>::max()) {
      error = "invalid channel";
      return false;
    }
    if (period < 1 || period > std::numeric_limits<int>::max()) {
      error = "invalid transmit_period_ms";
      return false;
    }
    config.transmit_period_ms = static_cast<int>(period);
    config.channel = static_cast<int>(channel);
    config.bitrate = static_cast<int>(bitrate);
    config.node = static_cast<std::uint8_t>(node);
    config.output_dir = output_dir;
    return true;
  } catch (const YAML::Exception &exception) {
    error = "failed to load config " + path + ": " + exception.what();
    return false;
  }
}

bool isFaulted(const motor_control::MotorState &state) {
  return state.error_code != 0 || state.error_rank != 0;
}

bool overTemperature(const motor_control::MotorState &state, double limit_c) {
  return (state.motor_temperature_c && *state.motor_temperature_c > limit_c) ||
         (state.mos_temperature_c && *state.mos_temperature_c > limit_c);
}

void writeJsonString(std::ostream &stream, const std::string &value) {
  stream << '"';
  for (const char character : value) {
    if (character == '"' || character == '\\') stream << '\\';
    stream << character;
  }
  stream << '"';
}

void writeDoubleVector(std::ostream &stream, const std::vector<double> &values) {
  stream << '[';
  for (std::size_t index = 0; index < values.size(); ++index) {
    if (index != 0) stream << ',';
    stream << values[index];
  }
  stream << ']';
}

bool writeMetadata(const SingleModuleConfig &config,
                   const std::string &path, double initial_position,
                   const std::string &status, const std::string &reason,
                   std::uint64_t discontinuous_feedback) {
  std::ofstream stream(std::filesystem::u8path(path));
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
         << ",\n  \"initial_position_rad\": " << initial_position
         << ",\n  \"transmit_period_ms\": " << config.transmit_period_ms
         << ",\n  \"sample_rate_hz\": " << config.sample_rate_hz
         << ",\n  \"settle_time_s\": " << config.settle_time_s
         << ",\n  \"excitation_duration_s\": " << config.excitation_duration_s
         << ",\n  \"excitation_frequencies_hz\": ";
  writeDoubleVector(stream, config.excitation_frequencies_hz);
  stream << ",\n  \"excitation_amplitudes_nm\": ";
  writeDoubleVector(stream, config.excitation_amplitudes_nm);
  stream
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

std::string SingleModuleIdentificationRunner::usage() {
  return R"USAGE(Usage:
  single_module_identification [options]

CAN:
  --interface NAME             SocketCAN interface (default: can0)
  --node N                     Motor node (default: 2)
  --command-id ID              Command CAN ID, decimal or 0x-prefixed (default: 0x002)
  --feedback-id ID             Feedback CAN ID (default: 0x006)
  --bitrate BPS                CAN bitrate metadata (default: 1000000)

Excitation:
  --sample-rate HZ             CSV sampling rate, must be >= 100 Hz (default: 500)
  --settle-time SEC            Position-hold time before excitation (default: 1)
  --duration SEC               Multisine excitation duration (default: 10)
  --frequencies HZ,...         Excitation frequencies (default: 0.5)
  --amplitudes NM,...          Excitation amplitudes (default: 0.2)
  --hold-kp VALUE               Hold proportional gain (default: 2)
  --hold-kd VALUE               Hold derivative gain (default: 0.1)
  --excitation-kp VALUE         Excitation proportional gain (default: 0)
  --excitation-kd VALUE         Excitation derivative gain (default: 0)

Safety:
  --max-position-delta RAD      Position range around the initial angle (default: 0.75)
  --max-velocity RAD_PER_SEC    Absolute velocity limit (default: 8)
  --max-torque NM                Absolute command/feedback torque limit (default: 1)
  --max-temperature C            Motor/MOS temperature limit (default: 80)
  --startup-timeout SEC          Time to wait for valid feedback (default: 3)
  --feedback-timeout SEC         Maximum feedback age (default: 0.05)
  --feedback-continuity           Enable feedback position continuity check (default)
  --no-feedback-continuity        Disable feedback position continuity check

Configuration:
  --config FILE                YAML configuration file; command-line values override YAML

Output:
  --output DIR                  Output directory (default: raitdog_single_module_run)
  --overwrite                   Permit reuse of an existing output directory
  --dry-run                     Validate and print configuration without opening CAN
  --help                        Show this help
)USAGE";
}

bool SingleModuleIdentificationRunner::validate(const SingleModuleConfig &config,
                                                std::string &error) {
  if (config.transmit_period_ms < 1) error = "transmit_period_ms must be positive";
  else if (config.channel < 0) error = "channel must be non-negative";
  else if (!config.backend.empty() && config.backend != "socketcan" && config.backend != "kvaser") error = "unknown backend";
  else if (config.interface_name.empty()) error = "interface must not be empty";
  else if (config.bitrate != 1'000'000) error = "SocketCAN currently requires bitrate 1000000";
  else if (config.node == 0) error = "node must be non-zero";
  else if (config.command_id == 0 || config.feedback_id == 0) error = "CAN IDs must be non-zero";
  else if (config.command_id > 0x7ff || config.feedback_id > 0x7ff)
    error = "SocketCAN motor IDs must be standard 11-bit IDs";
  else if (config.command_id == config.feedback_id)
    error = "command-id and feedback-id must differ";
  else if (!std::isfinite(config.sample_rate_hz) || config.sample_rate_hz < 100.0)
    error = "sample-rate must be finite and at least 100 Hz to satisfy the 20 ms command watchdog";
  else if (!std::isfinite(config.settle_time_s) || !std::isfinite(config.excitation_duration_s) ||
           config.settle_time_s < 0.0 || config.excitation_duration_s <= 0.0)
    error = "settle-time must be non-negative and duration must be positive";
  else if (config.excitation_frequencies_hz.empty() || config.excitation_amplitudes_nm.empty())
    error = "excitation frequencies and amplitudes must be non-empty";
  else if (config.excitation_frequencies_hz.size() != config.excitation_amplitudes_nm.size())
    error = "excitation frequencies and amplitudes must have equal lengths";
  else {
    for (std::size_t index = 0; index < config.excitation_frequencies_hz.size(); ++index) {
      const double frequency_hz = config.excitation_frequencies_hz[index];
      const double amplitude_nm = config.excitation_amplitudes_nm[index];
      if (!std::isfinite(frequency_hz) || !(frequency_hz > 0.0)) {
        error = "excitation frequencies must be finite and positive";
        return false;
      }
      if (!std::isfinite(amplitude_nm) || !(amplitude_nm > 0.0)) {
        error = "excitation amplitudes must be finite and positive";
        return false;
      }
      if (frequency_hz >= config.sample_rate_hz / 2.0) {
        error = "excitation frequencies must be below the Nyquist frequency";
        return false;
      }
    }
    if (config.hold_kp >= 0.0 && config.hold_kd >= 0.0 && config.excitation_kp >= 0.0 &&
        config.excitation_kd >= 0.0 && config.max_position_delta_rad > 0.0 &&
        config.max_velocity_rad_s > 0.0 && config.max_torque_nm > 0.0 &&
        config.max_temperature_c > 0.0 && config.startup_timeout_s > 0.0 &&
        config.feedback_timeout_s > 0.0 && !config.output_dir.empty()) {
      return true;
    }
    if (config.hold_kp < 0.0 || config.hold_kd < 0.0 || config.excitation_kp < 0.0 || config.excitation_kd < 0.0)
      error = "control gains must be non-negative";
    else if (!(config.max_position_delta_rad > 0.0) || !(config.max_velocity_rad_s > 0.0) ||
             !(config.max_torque_nm > 0.0) || !(config.max_temperature_c > 0.0))
      error = "safety limits must be positive";
    else if (!(config.startup_timeout_s > 0.0) || !(config.feedback_timeout_s > 0.0))
      error = "timeouts must be positive";
    else error = "output directory must not be empty";
  }
  return false;
}

bool SingleModuleIdentificationRunner::parseArguments(int argc, char **argv,
                                                       SingleModuleConfig &config,
                                                       std::string &error) {
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) != "--config") continue;
    if (index + 1 >= argc) {
      error = "missing value for --config";
      return false;
    }
    if (!loadYamlConfig(argv[index + 1], config, error)) return false;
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
    else if (option == "--output") config.output_dir = value;
    else if (option == "--node") {
      int parsed = 0;
      if (!parseNumber(value, parsed) || parsed < 1 || parsed > 255) { error = "invalid node"; return false; }
      config.node = static_cast<std::uint8_t>(parsed);
    } else if (option == "--bitrate") {
      if (!parseNumber(value, config.bitrate)) { error = "invalid bitrate"; return false; }
    } else if (option == "--command-id") {
      long long parsed = 0;
      if (!parseNumber(value, parsed) || parsed <= 0 || parsed > 0x7ff) { error = "invalid command-id"; return false; }
      config.command_id = static_cast<std::uint32_t>(parsed);
    } else if (option == "--feedback-id") {
      long long parsed = 0;
      if (!parseNumber(value, parsed) || parsed <= 0 || parsed > 0x7ff) { error = "invalid feedback-id"; return false; }
      config.feedback_id = static_cast<std::uint32_t>(parsed);
    } else if (option == "--sample-rate") {
      if (!parseNumber(value, config.sample_rate_hz)) { error = "invalid sample-rate"; return false; }
    } else if (option == "--settle-time") {
      if (!parseNumber(value, config.settle_time_s)) { error = "invalid settle-time"; return false; }
    } else if (option == "--duration") {
      if (!parseNumber(value, config.excitation_duration_s)) { error = "invalid duration"; return false; }
    } else if (option == "--frequencies") {
      std::vector<double> parsed;
      std::size_t start = 0;
      while (start <= value.size()) {
        const std::size_t end = value.find(',', start);
        double frequency = 0.0;
        if (!parseNumber(value.substr(start, end - start), frequency)) {
          error = "invalid frequencies";
          return false;
        }
        parsed.push_back(frequency);
        if (end == std::string::npos) break;
        start = end + 1;
      }
      config.excitation_frequencies_hz = std::move(parsed);
    } else if (option == "--amplitudes") {
      std::vector<double> parsed;
      std::size_t start = 0;
      while (start <= value.size()) {
        const std::size_t end = value.find(',', start);
        double amplitude = 0.0;
        if (!parseNumber(value.substr(start, end - start), amplitude)) {
          error = "invalid amplitudes";
          return false;
        }
        parsed.push_back(amplitude);
        if (end == std::string::npos) break;
        start = end + 1;
      }
      config.excitation_amplitudes_nm = std::move(parsed);
    } else if (option == "--hold-kp") {
      if (!parseNumber(value, config.hold_kp)) { error = "invalid hold-kp"; return false; }
    } else if (option == "--hold-kd") {
      if (!parseNumber(value, config.hold_kd)) { error = "invalid hold-kd"; return false; }
    } else if (option == "--excitation-kp") {
      if (!parseNumber(value, config.excitation_kp)) { error = "invalid excitation-kp"; return false; }
    } else if (option == "--excitation-kd") {
      if (!parseNumber(value, config.excitation_kd)) { error = "invalid excitation-kd"; return false; }
    } else if (option == "--max-position-delta") {
      if (!parseNumber(value, config.max_position_delta_rad)) { error = "invalid max-position-delta"; return false; }
    } else if (option == "--max-velocity") {
      if (!parseNumber(value, config.max_velocity_rad_s)) { error = "invalid max-velocity"; return false; }
    } else if (option == "--max-torque") {
      if (!parseNumber(value, config.max_torque_nm)) { error = "invalid max-torque"; return false; }
    } else if (option == "--max-temperature") {
      if (!parseNumber(value, config.max_temperature_c)) { error = "invalid max-temperature"; return false; }
    } else if (option == "--startup-timeout") {
      if (!parseNumber(value, config.startup_timeout_s)) { error = "invalid startup-timeout"; return false; }
    } else if (option == "--feedback-timeout") {
      if (!parseNumber(value, config.feedback_timeout_s)) { error = "invalid feedback-timeout"; return false; }
    } else {
      error = "unknown option: " + option;
      return false;
    }
  }
  return validate(config, error);
}

double SingleModuleIdentificationRunner::multisineTorque(const SingleModuleConfig &config,
                                                          double time_s) {
  double torque = 0.0;
  for (std::size_t index = 0; index < config.excitation_frequencies_hz.size(); ++index) {
    torque += config.excitation_amplitudes_nm[index] *
              std::sin(2.0 * kPi * config.excitation_frequencies_hz[index] * time_s);
  }
  return torque;
}

double SingleModuleIdentificationRunner::excitationTorque(const SingleModuleConfig &config,
                                                          double time_s) {
  if (time_s < config.settle_time_s) return 0.0;
  return multisineTorque(config, time_s - config.settle_time_s);
}

SingleModuleIdentificationRunner::SingleModuleIdentificationRunner(SingleModuleConfig config,
    std::unique_ptr<jointsysid::IMotor> motor)
    : config_(std::move(config)), motor_(std::move(motor)) {}

int SingleModuleIdentificationRunner::run() {
  if (config_.dry_run) {
    std::cout << "dry-run: no CAN interface will be opened\n"
              << "  backend=" << (config_.backend.empty() ? "auto" : config_.backend)
              << " channel=" << config_.channel
              << " interface=" << config_.interface_name << " node=" << static_cast<int>(config_.node)
              << " command_id=0x" << std::hex << config_.command_id
              << " feedback_id=0x" << config_.feedback_id << std::dec << "\n"
              << "  sample_rate_hz=" << config_.sample_rate_hz
              << " settle_time_s=" << config_.settle_time_s
              << " duration_s=" << config_.excitation_duration_s
              << " excitation_frequencies_hz=";
    writeDoubleVector(std::cout, config_.excitation_frequencies_hz);
    std::cout << " excitation_amplitudes_nm=";
    writeDoubleVector(std::cout, config_.excitation_amplitudes_nm);
    std::cout
              << " feedback_continuity="
              << (config_.feedback_continuity_enabled ? "on" : "off") << '\n';
    return 0;
  }

  if (pathExists(config_.output_dir) && !config_.overwrite) {
    std::cerr << "output directory already exists: " << config_.output_dir
              << "; pass --overwrite to reuse it\n";
    return 1;
  }
  std::string directory_error;
  if (!createDirectories(config_.output_dir, directory_error)) {
    std::cerr << directory_error << '\n';
    return 1;
  }
  const auto csv_path = joinPath(config_.output_dir, "raw_measurements.csv");
  const auto metadata_path = joinPath(config_.output_dir, "metadata.json");
  std::ofstream csv(std::filesystem::u8path(csv_path));
  if (!csv) {
    std::cerr << "failed to open output file: " << csv_path << '\n';
    return 1;
  }
  csv << "timestamp_s,feedback_received_timestamp_s,feedback_age_ms,position_rad,"
         "velocity_rad_s,torque_nm,command_torque_nm,motor_temperature_c,"
         "mos_temperature_c,actual_state,error_code,error_rank,online,valid,phase,sample_observed_timestamp_s\n";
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
  bool safe_shutdown_done = false;
  bool metadata_ok = true;
  auto safeShutdown = [&](const std::string &status, const std::string &reason) {
    if (safe_shutdown_done) return;
    safe_shutdown_done = true;
    motor_control::MotorCommand safe_command{};
    safe_command.position_rad = initial_position;
    safe_command.kp = config_.hold_kp;
    safe_command.kd = config_.hold_kd;
    if (enabled) {
      if (status == "completed") for (int index = 0; index < 5; ++index) {
        bus->sendMitCommand(safe_command);
        std::this_thread::sleep_for(10ms);
      }
      bus->disable();
    }
    bus->close();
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
    if (state && state->valid && state->online) break;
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
  if (isFaulted(*state)) {
    safeShutdown("aborted", "motor reported a fault before enable");
    std::cerr << "motor fault before enable: error=" << static_cast<int>(state->error_code)
              << " rank=" << static_cast<int>(state->error_rank) << '\n';
    return 1;
  }
  initial_position = state->position_rad;
  motor_control::MotorCommand initial_command{};
  initial_command.position_rad = initial_position;
  initial_command.kp = config_.hold_kp;
  initial_command.kd = config_.hold_kd;
  if (!bus->sendMitCommand(initial_command) || !bus->enable()) {
    safeShutdown("aborted", "enable command failed");
    std::cerr << "enable command failed: " << bus->lastError() << '\n';
    return 1;
  }
  enabled = true;

  const auto period = std::chrono::duration<double>(1.0 / config_.sample_rate_hz);
  const auto start = std::chrono::steady_clock::now();
  auto next_sample = start;
  const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(
                                      config_.settle_time_s + config_.excitation_duration_s));
  std::string stop_reason = "completed";
  bool completed = true;
  std::uint64_t sample_index = 0;
  std::cout << "running single-module excitation; press Ctrl+C for safe stop\n";
  while (!stop_requested && std::chrono::steady_clock::now() < end) {
    const auto now = std::chrono::steady_clock::now();
    const double timestamp_s = static_cast<double>(sample_index) / config_.sample_rate_hz;
    state = bus->readState();
    const double command_torque = excitationTorque(config_, timestamp_s);
    motor_control::MotorCommand command{};
    command.position_rad = initial_position;
    command.torque_nm = command_torque;
    command.kp = timestamp_s < config_.settle_time_s ? config_.hold_kp : config_.excitation_kp;
    command.kd = timestamp_s < config_.settle_time_s ? config_.hold_kd : config_.excitation_kd;

    const auto health = bus->health();
    if (!health.running || !health.transport_open || health.statistics.transport_errors != 0) {
      completed = false;
      stop_reason = "CAN bus health failure";
    } else if (!state || !state->valid || !state->online) {
      completed = false;
      stop_reason = "feedback invalid or timed out";
    } else if (isFaulted(*state)) {
      completed = false;
      stop_reason = "motor reported a fault";
    } else if (overTemperature(*state, config_.max_temperature_c)) {
      completed = false;
      stop_reason = "temperature safety limit exceeded";
    } else if (std::abs(state->position_rad - initial_position) > config_.max_position_delta_rad) {
      completed = false;
      stop_reason = "position safety limit exceeded";
    } else if (std::abs(state->velocity_rad_s) > config_.max_velocity_rad_s) {
      completed = false;
      stop_reason = "velocity safety limit exceeded";
    } else if (std::abs(command_torque) > config_.max_torque_nm ||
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
        << state->position_rad << ',' << state->velocity_rad_s << ',' << state->torque_nm << ','
        << command_torque << ',' << motor_temperature << ',' << mos_temperature << ','
        << static_cast<int>(state->actual_state) << ','
        << static_cast<int>(state->error_code) << ',' << static_cast<int>(state->error_rank)
        << ',' << state->online << ',' << state->valid << ','
        << (timestamp_s < config_.settle_time_s ? "hold" : "excitation")
        << ',' << std::chrono::duration<double>(now - start).count() << '\n';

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
  if (!metadata_ok) {
    std::cerr << "failed to write final metadata\n";
    return 1;
  }
  if (completed) {
    std::cout << "completed; raw data: " << csv_path << '\n';
    return 0;
  }
  std::cerr << "identification stopped safely: " << stop_reason << '\n';
  return 1;
}

}  // namespace raitdog_parameter_identification
