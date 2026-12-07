#include "can_timing_log.hpp"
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
    if (root["settle_time_s"]) {
      error = "settle_time_s is no longer supported for identification; remove it from the configuration";
      return false;
    }
    if (root["hold_kp"] || root["hold_kd"]) {
      error = "hold_kp and hold_kd are no longer supported; tested motor gains must remain zero";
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
    long long drag_node = config.drag_node;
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
        !readDouble("duration_s", config.excitation_duration_s) ||
        !readDoubleSequence("excitation_frequencies_hz", config.excitation_frequencies_hz) ||
        !readDoubleSequence("excitation_amplitudes_nm", config.excitation_amplitudes_nm) ||
        !readBool("drag_enabled", config.drag_enabled) ||
        !readInt("drag_node", drag_node) ||
        !readUint("drag_command_id", config.drag_command_id) ||
        !readUint("drag_feedback_id", config.drag_feedback_id) ||
        !readDoubleSequence("drag_frequencies_hz", config.drag_frequencies_hz) ||
        !readDoubleSequence("drag_amplitudes_rad_s", config.drag_amplitudes_rad_s) ||
        !readDouble("drag_kd", config.drag_kd) ||
        !readDouble("drag_ki", config.drag_ki) ||
        !readDouble("drag_error_derivative_gain", config.drag_error_derivative_gain) ||
        !readDouble("drag_load_feedforward_gain", config.drag_load_feedforward_gain) ||
        !readDouble("drag_derivative_filter_s", config.drag_derivative_filter_s) ||
        !readDouble("drag_integral_limit_nm", config.drag_integral_limit_nm) ||
        !readDouble("drag_max_torque_nm", config.drag_max_torque_nm) ||
        !readDouble("drag_max_velocity_rad_s", config.drag_max_velocity_rad_s) ||
        !readDouble("drag_max_temperature_c", config.drag_max_temperature_c) ||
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
    if (drag_node < 1 || drag_node > 255) { error = "invalid drag_node"; return false; }
    config.drag_node = static_cast<std::uint8_t>(drag_node);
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
         << ",\n  \"excitation_duration_s\": " << config.excitation_duration_s
         << ",\n  \"excitation_frequencies_hz\": ";
  writeDoubleVector(stream, config.excitation_frequencies_hz);
  stream << ",\n  \"excitation_amplitudes_nm\": ";
  writeDoubleVector(stream, config.excitation_amplitudes_nm);
  stream << ",\n  \"drag_enabled\": " << (config.drag_enabled ? "true" : "false")
         << ",\n  \"drag_node\": " << static_cast<int>(config.drag_node)
         << ",\n  \"drag_command_id\": " << config.drag_command_id
         << ",\n  \"drag_feedback_id\": " << config.drag_feedback_id
         << ",\n  \"drag_load_feedforward_gain\": " << config.drag_load_feedforward_gain;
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
  --duration SEC               Multisine excitation duration (default: 10)
  --frequencies HZ             Tested-motor sine frequency (default: 0.5)
  --amplitudes NM              Tested-motor sine amplitude (default: 0.2)
  --excitation-kp VALUE        Tested-motor proportional gain; must be 0
  --excitation-kd VALUE        Tested-motor velocity gain; must be 0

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
  else if (!std::isfinite(config.excitation_duration_s) || config.excitation_duration_s <= 0.0)
    error = "duration must be finite and positive";
  else if (config.excitation_frequencies_hz.empty() || config.excitation_amplitudes_nm.empty())
    error = "excitation frequencies and amplitudes must be non-empty";
  else if (config.excitation_frequencies_hz.size() != config.excitation_amplitudes_nm.size())
    error = "excitation frequencies and amplitudes must have equal lengths";
  else if (config.excitation_frequencies_hz.size() != 1)
    error = "tested motor requires exactly one sine torque frequency and amplitude";
  else if (config.excitation_kp != 0.0 || config.excitation_kd != 0.0)
    error = "tested motor excitation kp and kd must both be zero";
  else if (!std::isfinite(config.drag_load_feedforward_gain) ||
           (!config.drag_enabled && config.drag_load_feedforward_gain != 0.0))
    error = "drag_load_feedforward_gain must be finite and requires drag_enabled when nonzero";
  else if (config.drag_enabled && (config.drag_node == 0 || config.node == config.drag_node || config.command_id == config.drag_command_id ||
           config.feedback_id == config.drag_feedback_id || config.command_id == config.drag_feedback_id ||
           config.feedback_id == config.drag_command_id || config.drag_command_id == config.drag_feedback_id ||
           config.drag_command_id == 0 || config.drag_command_id > 0x7ff || config.drag_feedback_id == 0 ||
           config.drag_feedback_id > 0x7ff))
    error = "both motors require distinct nodes and CAN IDs";
  else if (config.drag_enabled && (config.drag_frequencies_hz.empty() ||
           config.drag_frequencies_hz.size() != config.drag_amplitudes_rad_s.size()))
    error = "drag velocity frequencies and amplitudes must be non-empty and have equal lengths";
  else {
    if (config.drag_enabled) {
      for (std::size_t i = 0; i < config.drag_frequencies_hz.size(); ++i) {
        if (!std::isfinite(config.drag_frequencies_hz[i]) || config.drag_frequencies_hz[i] <= 0 ||
            config.drag_frequencies_hz[i] >= config.sample_rate_hz / 2 ||
            !std::isfinite(config.drag_amplitudes_rad_s[i]) || config.drag_amplitudes_rad_s[i] <= 0) {
          error = "drag velocity frequencies and amplitudes must be finite and positive, frequencies below Nyquist";
          return false;
        }
      }
      if (!(std::isfinite(config.drag_kd) && config.drag_kd > 0 &&
            std::isfinite(config.drag_ki) && config.drag_ki >= 0 &&
            std::isfinite(config.drag_error_derivative_gain) && config.drag_error_derivative_gain >= 0 &&
            std::isfinite(config.drag_derivative_filter_s) && config.drag_derivative_filter_s > 0 &&
            std::isfinite(config.drag_integral_limit_nm) && config.drag_integral_limit_nm > 0 &&
            std::isfinite(config.drag_max_torque_nm) && config.drag_max_torque_nm > 0 &&
            std::isfinite(config.drag_max_velocity_rad_s) && config.drag_max_velocity_rad_s > 0 &&
            std::isfinite(config.drag_max_temperature_c) && config.drag_max_temperature_c > 0)) {
        error = "configure finite drag control gains and positive safety limits";
        return false;
      }
    }
    for (std::size_t index = 0; index < config.excitation_frequencies_hz.size(); ++index) {
      const double frequency_hz = config.excitation_frequencies_hz[index];
      const double amplitude_nm = config.excitation_amplitudes_nm[index];
      if (!std::isfinite(frequency_hz) || !(frequency_hz > 0.0)) {
        error = "excitation frequencies must be finite and positive";
        return false;
      }
      if (!std::isfinite(amplitude_nm) || amplitude_nm < 0.0) {
        error = "excitation amplitudes must be finite and non-negative";
        return false;
      }
      if (config.drag_enabled &&
          std::abs(config.drag_load_feedforward_gain) * amplitude_nm > config.drag_max_torque_nm) {
        error = "peak drag load feedforward exceeds drag_max_torque_nm";
        return false;
      }
      if (frequency_hz >= config.sample_rate_hz / 2.0) {
        error = "excitation frequencies must be below the Nyquist frequency";
        return false;
      }
    }
    if (config.excitation_kp >= 0.0 && config.excitation_kd >= 0.0 && config.max_position_delta_rad > 0.0 &&
        config.max_velocity_rad_s > 0.0 && config.max_torque_nm > 0.0 &&
        config.max_temperature_c > 0.0 && config.startup_timeout_s > 0.0 &&
        config.feedback_timeout_s > 0.0 && !config.output_dir.empty()) {
      return true;
    }
    if (config.excitation_kp < 0.0 || config.excitation_kd < 0.0)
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

SingleModuleIdentificationRunner::SingleModuleIdentificationRunner(SingleModuleConfig config,
    std::unique_ptr<jointsysid::IMotor> motor, std::unique_ptr<TorqueSensor> sensor,
    std::unique_ptr<jointsysid::IMotor> drag_motor)
    : config_(std::move(config)), motor_(std::move(motor)), sensor_(std::move(sensor)),
      drag_motor_(std::move(drag_motor)) {}

int SingleModuleIdentificationRunner::run() {
  std::string validation_error;
  if (!validate(config_, validation_error)) {
    std::cerr << "invalid identification configuration: " << validation_error << '\n';
    return 1;
  }
  if (config_.dry_run) {
    std::cout << "dry-run: no CAN interface will be opened\n"
              << "  backend=" << (config_.backend.empty() ? "auto" : config_.backend)
              << " channel=" << config_.channel
              << " interface=" << config_.interface_name << " node=" << static_cast<int>(config_.node)
              << " command_id=0x" << std::hex << config_.command_id
              << " feedback_id=0x" << config_.feedback_id << std::dec << "\n"
              << "  sample_rate_hz=" << config_.sample_rate_hz
              << " duration_s=" << config_.excitation_duration_s
              << " excitation_frequencies_hz=";
    writeDoubleVector(std::cout, config_.excitation_frequencies_hz);
    std::cout << " excitation_amplitudes_nm=";
    writeDoubleVector(std::cout, config_.excitation_amplitudes_nm);
    std::cout
              << " feedback_continuity="
              << (config_.feedback_continuity_enabled ? "on" : "off") << '\n';
    if (config_.drag_enabled) {
      std::cout << "  drag_node=" << static_cast<int>(config_.drag_node)
                << " command_id=0x" << std::hex << config_.drag_command_id
                << " feedback_id=0x" << config_.drag_feedback_id << std::dec
                << " kd=" << config_.drag_kd << " ki=" << config_.drag_ki
                << " derivative_gain=" << config_.drag_error_derivative_gain
                << " load_feedforward_gain=" << config_.drag_load_feedforward_gain
                << " derivative_filter_s=" << config_.drag_derivative_filter_s
                << " integral_limit_nm=" << config_.drag_integral_limit_nm
                << " max_torque_nm=" << config_.drag_max_torque_nm
                << " max_velocity_rad_s=" << config_.drag_max_velocity_rad_s
                << " max_temperature_c=" << config_.drag_max_temperature_c
                << " frequencies_hz=";
      writeDoubleVector(std::cout, config_.drag_frequencies_hz);
      std::cout << " amplitudes_rad_s=";
      writeDoubleVector(std::cout, config_.drag_amplitudes_rad_s);
      std::cout << '\n';
    }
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
         "mos_temperature_c,actual_state,error_code,error_rank,online,valid,phase,sample_observed_timestamp_s,"
         "target_position_rad,target_velocity_rad_s,kp,kd,mit_target_torque_nm,sensor_torque_nm,"
         "drag_position_rad,drag_velocity_rad_s,drag_feedback_torque_nm,drag_target_velocity_rad_s,"
         "drag_speed_error_rad_s,drag_integral_torque_nm,drag_derivative_torque_nm,drag_feedforward_torque_nm,drag_mit_target_torque_nm,command_submit_begin_s,command_submit_end_s,drag_command_submit_begin_s,drag_command_submit_end_s,drag_feedback_received_timestamp_s,sensor_read_begin_s,sensor_read_end_s,drag_load_feedforward_nm\n";
  csv << std::setprecision(17);
  csv.flush();
  if (!csv) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "data recording failed", 0);
    return 1;
  }

  const auto planned_samples = std::ceil(config_.excitation_duration_s * config_.sample_rate_hz);
  if (!std::isfinite(planned_samples) || planned_samples > 1000000) {
    std::cerr << "run exceeds the one-million-sample recording capacity\n";
    return 1;
  }
  SampleBuffer<39, 14> samples(static_cast<std::size_t>(planned_samples) + 2);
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
    const double expected_events = std::ceil(config_.excitation_duration_s * 1000.0 /
        config_.transmit_period_ms * (config_.drag_enabled ? 2.0 : 1.0) * 3.5);
    if (expected_events > 4000000) {
      std::cerr << "run exceeds CAN timing buffer capacity\n";
      return 1;
    }
    if (!can_timing.open(std::filesystem::u8path(joinPath(config_.output_dir, "raw_measurements.can.csv")),
                         static_cast<std::size_t>(expected_events) + 10000)) {
      std::cerr << "failed to open CAN timing log\n";
      return 1;
    }
    connection.timing_sink = [&](const motor_control::CanTimingEvent& event) noexcept {
      can_timing.append(event);
    };
  }
  std::unique_ptr<jointsysid::IMotor> bus;
  std::unique_ptr<jointsysid::IMotor> drag;
  if (config_.drag_enabled && !motor_ && !drag_motor_) {
    auto drag_connection = connection;
    drag_connection.node = config_.drag_node;
    drag_connection.command_id = config_.drag_command_id;
    drag_connection.feedback_id = config_.drag_feedback_id;
    auto pair = jointsysid::makeJmcuMotorPair(connection, drag_connection);
    bus = std::move(pair.first);
    drag = std::move(pair.second);
  } else {
    bus = motor_ ? std::move(motor_) : jointsysid::makeJmcuMotor(connection);
    drag = std::move(drag_motor_);
  }
  if (!bus->connect()) {
    writeMetadata(config_, metadata_path, 0.0, "aborted", "CAN open failed", 0);
    can_timing.save(trace_origin);
    std::cerr << "CAN open failed: " << bus->lastError() << '\n';
    return 1;
  }
  if (config_.drag_enabled && (!drag || !drag->connect())) {
    bus->disable();
    bus->close();
    writeMetadata(config_, metadata_path, 0.0, "aborted", "drag motor connect failed", 0);
    can_timing.save(trace_origin);
    std::cerr << "drag motor connect failed\n";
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
    if (drag) drag->disable();
    if (enabled) {
      if (status == "completed") for (int index = 0; index < 5; ++index) {
        bus->sendMitCommand(safe_command);
        std::this_thread::sleep_for(10ms);
      }
    }
    bus->disable();
    if (drag) drag->close();
    bus->close();
    const auto discontinuous_feedback =
        bus->statistics().discontinuous_feedback;
    const bool can_saved = can_timing.save(trace_origin);
    const bool saved = samples.save(csv, "excitation");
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
  std::optional<motor_control::MotorState> drag_state;
  while (!stop_requested && std::chrono::steady_clock::now() < startup_deadline) {
    state = bus->readState();
    if (drag) drag_state = drag->readState();
    if (state && state->valid && state->online &&
        (!drag || (drag_state && drag_state->valid && drag_state->online))) break;
    std::this_thread::sleep_for(5ms);
  }
  if (stop_requested) {
    safeShutdown("aborted", "stop requested while waiting for feedback");
    return 1;
  }
  if (!state || !state->valid || !state->online ||
      (drag && (!drag_state || !drag_state->valid || !drag_state->online))) {
    safeShutdown("aborted", "feedback startup timeout");
    std::cerr << "feedback startup timeout\n";
    return 1;
  }
  if (isFaulted(*state) || (drag && isFaulted(*drag_state))) {
    safeShutdown("aborted", "motor reported a fault before enable");
    std::cerr << "motor fault before enable: error=" << static_cast<int>(state->error_code)
              << " rank=" << static_cast<int>(state->error_rank) << '\n';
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
  if (drag) {
    motor_control::MotorCommand drag_initial{};
    drag_initial.kd = config_.drag_kd;
    if (!drag->sendMitCommand(drag_initial) || !drag->enable()) {
      safeShutdown("aborted", "drag enable command failed");
      std::cerr << "drag enable command failed\n";
      return 1;
    }
  }

  const auto period = std::chrono::ceil<ExperimentClock::duration>(
      std::chrono::duration<double>(1.0 / config_.sample_rate_hz));
  const auto start = ExperimentClock::now();
  trace_origin = start;
  auto next_sample = start;
  auto last_submit = start;
  auto last_drag_submit = start;
  const auto command_timeout = jointsysid::commandTimeout(connection.transmit_period);
  const auto end = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(config_.excitation_duration_s));
  std::string stop_reason = "completed";
  bool completed = true;
  double drag_integral = 0.0;
  double drag_derivative = 0.0;
  double previous_error = 0.0;
  bool have_previous_error = false;
  auto previous_sample = start;
  std::cout << "running single-module excitation; press Ctrl+C for safe stop\n";
  while (!stop_requested && std::chrono::steady_clock::now() < end) {
    const auto now = std::chrono::steady_clock::now();
    const double timestamp_s = elapsedSeconds(now, start);
    state = bus->readState();
    const auto state_observed = ExperimentClock::now();
    if (drag) drag_state = drag->readState();
    const double command_torque = multisineTorque(config_, timestamp_s);
    motor_control::MotorCommand command{};
    command.position_rad = initial_position;
    command.torque_nm = command_torque;
    command.kp = config_.excitation_kp;
    command.kd = config_.excitation_kd;

    const auto health = bus->health();
    if (!health.running || !health.transport_open || health.statistics.transport_errors != 0) {
      completed = false;
      stop_reason = "CAN bus health failure";
    } else if (!state || !state->valid || !state->online ||
               ExperimentClock::now() - state->received_at > feedback_timeout) {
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
    } else if (drag && (!drag_state || !drag_state->valid || !drag_state->online ||
                        ExperimentClock::now() - drag_state->received_at > feedback_timeout ||
                        !drag->health().running || !drag->health().transport_open ||
                        drag->health().statistics.transport_errors != 0)) {
      completed = false;
      stop_reason = "drag motor feedback or bus failure";
    } else if (drag && (isFaulted(*drag_state) || overTemperature(*drag_state, config_.drag_max_temperature_c) ||
                        std::abs(drag_state->velocity_rad_s) > config_.drag_max_velocity_rad_s ||
                        std::abs(drag_state->torque_nm) > config_.drag_max_torque_nm)) {
      completed = false;
      stop_reason = "drag motor fault or safety limit exceeded";
    }
    if (!completed) break;
    motor_control::MotorCommand drag_command{};
    double drag_error = 0.0;
    double derivative_torque = 0.0;
    const double drag_load_feedforward = config_.drag_load_feedforward_gain * command_torque;
    double drag_total = 0.0;
    const double missing = std::numeric_limits<double>::quiet_NaN();
    double drag_begin_s = missing, drag_end_s = missing;
    if (drag) {
      for (std::size_t i = 0; i < config_.drag_frequencies_hz.size(); ++i)
        drag_command.velocity_rad_s += config_.drag_amplitudes_rad_s[i] *
            std::sin(2.0 * kPi * config_.drag_frequencies_hz[i] * timestamp_s);
      drag_error = drag_command.velocity_rad_s - drag_state->velocity_rad_s;
      const double dt = std::chrono::duration<double>(now - previous_sample).count();
      if (have_previous_error && dt > 0.0) {
        drag_integral = std::clamp(drag_integral + config_.drag_ki * drag_error * dt,
                                   -config_.drag_integral_limit_nm, config_.drag_integral_limit_nm);
        const double raw_derivative = (drag_error - previous_error) / dt;
        const double alpha = dt / (config_.drag_derivative_filter_s + dt);
        drag_derivative += alpha * (raw_derivative - drag_derivative);
      }
      previous_sample = now;
      previous_error = drag_error;
      have_previous_error = true;
      derivative_torque = config_.drag_error_derivative_gain * drag_derivative;
      drag_command.kd = config_.drag_kd;
      drag_command.torque_nm = drag_integral + derivative_torque + drag_load_feedforward;
      drag_total = drag_command.torque_nm + drag_command.kd * drag_error;
      if (!std::isfinite(drag_total) || std::abs(drag_total) > config_.drag_max_torque_nm ||
          (config_.drag_load_feedforward_gain != 0.0 &&
           std::abs(drag_command.torque_nm) > config_.drag_max_torque_nm) ||
          std::abs(drag_command.velocity_rad_s) > config_.drag_max_velocity_rad_s) {
        completed = false;
        stop_reason = "drag target torque or velocity safety limit exceeded";
        break;
      }
      const auto drag_begin = ExperimentClock::now();
      if (drag_begin - last_drag_submit >= command_timeout) {
        completed = false;
        stop_reason = "drag command submission deadline missed";
        break;
      }
      if (!drag->sendMitCommand(drag_command)) {
        completed = false;
        stop_reason = "drag command submission failed";
        break;
      }
      drag_begin_s = elapsedSeconds(drag_begin, start);
      drag_end_s = elapsedSeconds(ExperimentClock::now(), start);
      last_drag_submit = drag_begin;
    }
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

    const auto sensor_begin = ExperimentClock::now();
    const auto sensor_torque = sensor_ ? sensor_->readTorqueNm() : std::nullopt;
    const auto sensor_end = ExperimentClock::now();
    const double mit_torque = command.torque_nm + command.kp * (command.position_rad - state->position_rad)
                            + command.kd * (command.velocity_rad_s - state->velocity_rad_s);
    if (!samples.append({
        timestamp_s, elapsedSeconds(state->received_at, start),
        1000 * elapsedSeconds(state_observed, state->received_at), state->position_rad,
        state->velocity_rad_s, state->torque_nm, command_torque,
        state->motor_temperature_c.value_or(missing), state->mos_temperature_c.value_or(missing),
        double(state->actual_state), double(state->error_code), double(state->error_rank),
        double(state->online), double(state->valid), missing, timestamp_s,
        command.position_rad, command.velocity_rad_s, command.kp, command.kd,
        mit_torque, sensor_torque.value_or(missing),
        drag ? drag_state->position_rad : missing, drag ? drag_state->velocity_rad_s : missing,
        drag ? drag_state->torque_nm : missing, drag ? drag_command.velocity_rad_s : missing,
        drag ? drag_error : missing, drag ? drag_integral : missing, drag ? derivative_torque : missing,
        drag ? drag_command.torque_nm : missing, drag ? drag_total : missing,
        elapsedSeconds(submit_begin, start), elapsedSeconds(submit_end, start), drag_begin_s, drag_end_s,
        drag ? elapsedSeconds(drag_state->received_at, start) : missing,
        sensor_ ? elapsedSeconds(sensor_begin, start) : missing,
        sensor_ ? elapsedSeconds(sensor_end, start) : missing,
        drag ? drag_load_feedforward : missing})) {
      completed = false;
      stop_reason = "sample buffer exhausted";
      break;
    }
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
