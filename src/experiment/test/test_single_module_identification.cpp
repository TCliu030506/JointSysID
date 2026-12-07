#include "single_module_identification.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

TEST(SingleModuleIdentification, ParsesArguments) {
  using raitdog_parameter_identification::SingleModuleConfig;
  using raitdog_parameter_identification::SingleModuleIdentificationRunner;

  char program[] = "single_module_identification";
  char dry_run[] = "--dry-run";
  char node[] = "--node";
  char node_value[] = "7";
  char command_id[] = "--command-id";
  char command_value[] = "0x107";
  char amplitudes[] = "--amplitudes";
  char amplitudes_value[] = "0.35";
  char no_continuity[] = "--no-feedback-continuity";
  char *argv[] = {program, dry_run, node, node_value, command_id, command_value,
                  amplitudes, amplitudes_value, no_continuity};
  SingleModuleConfig config;
  std::string error;
  EXPECT_TRUE(SingleModuleIdentificationRunner::parseArguments(9, argv, config, error));
  EXPECT_TRUE(config.dry_run);
  EXPECT_EQ(config.node, 7);
  EXPECT_EQ(config.command_id, 0x107);
  EXPECT_EQ(config.excitation_amplitudes_nm, (std::vector<double>{0.35}));
  EXPECT_FALSE(config.feedback_continuity_enabled);
}

TEST(SingleModuleIdentification, CommandLineOverridesYamlScalarsAndExcitationArray) {
  using raitdog_parameter_identification::SingleModuleConfig;
  using raitdog_parameter_identification::SingleModuleIdentificationRunner;

  const std::filesystem::path config_path =
      std::filesystem::temp_directory_path() / "raitdog_single_module_identification_test.yaml";
  {
    std::ofstream config_file(config_path);
    ASSERT_TRUE(config_file);
    config_file << "node: 2\n"
                << "command_id: 0x002\n"
                << "feedback_id: 0x006\n"
                << "duration_s: 12.0\n"
                << "excitation_frequencies_hz: [0.5]\n"
                << "excitation_amplitudes_nm: [0.45]\n"
                << "feedback_continuity_enabled: false\n"
                << "axis_side: output\n"
                << "load_description: test_load\n";
  }

  char program[] = "single_module_identification";
  char config[] = "--config";
  std::string config_value = config_path.string();
  char node[] = "--node";
  char node_value[] = "7";
  char duration[] = "--duration";
  char duration_value[] = "25.0";
  char amplitudes[] = "--amplitudes";
  char amplitudes_value[] = "0.5";
  char continuity[] = "--feedback-continuity";
  char *argv[] = {program, config, config_value.data(), node, node_value, duration,
                  duration_value, amplitudes, amplitudes_value, continuity};
  SingleModuleConfig parsed;
  std::string error;

  EXPECT_TRUE(SingleModuleIdentificationRunner::parseArguments(10, argv, parsed, error))
      << error;
  EXPECT_EQ(parsed.node, 7);
  EXPECT_EQ(parsed.command_id, 0x002);
  EXPECT_EQ(parsed.feedback_id, 0x006);
  EXPECT_NEAR(parsed.excitation_duration_s, 25.0, 1e-12);
  EXPECT_EQ(parsed.excitation_frequencies_hz, (std::vector<double>{0.5}));
  EXPECT_EQ(parsed.excitation_amplitudes_nm, (std::vector<double>{0.5}));
  EXPECT_TRUE(parsed.feedback_continuity_enabled);
  EXPECT_EQ(parsed.axis_side, "output");
  EXPECT_EQ(parsed.load_description, "test_load");

  std::filesystem::remove(config_path);
}

TEST(SingleModuleIdentification, RejectsOversizedYamlBitrateBeforeNarrowing) {
  using raitdog_parameter_identification::SingleModuleConfig;
  using raitdog_parameter_identification::SingleModuleIdentificationRunner;

  const std::filesystem::path config_path =
      std::filesystem::temp_directory_path() / "raitdog_single_module_oversized_bitrate.yaml";
  {
    std::ofstream config_file(config_path);
    ASSERT_TRUE(config_file);
    config_file << "bitrate: 2147483648\n";
  }

  char program[] = "single_module_identification";
  char config[] = "--config";
  std::string config_value = config_path.string();
  char *argv[] = {program, config, config_value.data()};
  SingleModuleConfig parsed;
  std::string error;

  EXPECT_FALSE(SingleModuleIdentificationRunner::parseArguments(3, argv, parsed, error));
  EXPECT_NE(error.find("invalid integer config key: bitrate"), std::string::npos);

  std::filesystem::remove(config_path);
}

TEST(SingleModuleIdentification, RejectsObsoleteSettleTimeConfig) {
  using namespace raitdog_parameter_identification;
  const auto path = std::filesystem::temp_directory_path() / "jointsysid_obsolete_settle.yaml";
  { std::ofstream file(path); file << "settle_time_s: 1.0\n"; }
  char program[] = "single_module_identification";
  char option[] = "--config";
  std::string filename = path.string();
  char *argv[] = {program, option, filename.data()};
  SingleModuleConfig config;
  std::string error;
  EXPECT_FALSE(SingleModuleIdentificationRunner::parseArguments(3, argv, config, error));
  EXPECT_NE(error.find("settle_time_s is no longer supported"), std::string::npos);
  std::filesystem::remove(path);
}

TEST(SingleModuleIdentification, RejectsInvalidSafetyParameters) {
  using raitdog_parameter_identification::SingleModuleConfig;
  using raitdog_parameter_identification::SingleModuleIdentificationRunner;

  SingleModuleConfig config;
  std::string error;
  config.sample_rate_hz = 0.0;
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
  EXPECT_NE(error.find("sample-rate"), std::string::npos);
}

TEST(SingleModuleIdentification, SumsMultisineTorqueComponents) {
  using raitdog_parameter_identification::SingleModuleConfig;
  using raitdog_parameter_identification::SingleModuleIdentificationRunner;

  SingleModuleConfig config;
  config.excitation_frequencies_hz = {0.5, 1.0};
  config.excitation_amplitudes_nm = {0.4, 0.2};
  EXPECT_NEAR(SingleModuleIdentificationRunner::multisineTorque(config, 0.5), 0.4, 1e-12);
  EXPECT_NEAR(SingleModuleIdentificationRunner::multisineTorque(config, 0.25),
              0.482842712474619, 1e-12);
}

TEST(SingleModuleIdentification, RejectsNonzeroTestedMotorGainsAndMultiFrequencyTorque) {
  using namespace raitdog_parameter_identification;
  SingleModuleConfig config;
  std::string error;
  config.excitation_kd = 0.1;
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
  config.excitation_kd = 0.0;
  config.excitation_frequencies_hz = {0.1, 0.2};
  config.excitation_amplitudes_nm = {1.0, 1.0};
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
}

TEST(SingleModuleIdentification, AllowsZeroTorqueBaselineAndRejectsNegativeAmplitude) {
  using namespace raitdog_parameter_identification;
  SingleModuleConfig config;
  std::string error;
  config.excitation_amplitudes_nm = {0.0};
  ASSERT_TRUE(SingleModuleIdentificationRunner::validate(config, error)) << error;
  EXPECT_DOUBLE_EQ(SingleModuleIdentificationRunner::multisineTorque(config, 0.75), 0.0);
  config.excitation_amplitudes_nm = {-0.1};
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
}

TEST(SingleModuleIdentification, RejectsUnsafeLoadFeedforwardSettings) {
  using namespace raitdog_parameter_identification;
  SingleModuleConfig config;
  std::string error;
  config.drag_load_feedforward_gain = -0.1;
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
  EXPECT_NE(error.find("requires drag_enabled"), std::string::npos);

  config.drag_enabled = true;
  config.drag_frequencies_hz = {0.5};
  config.drag_amplitudes_rad_s = {0.25};
  config.drag_kd = 16;
  config.drag_integral_limit_nm = 0.3;
  config.drag_max_torque_nm = 1.0;
  config.drag_max_velocity_rad_s = 2.0;
  config.drag_max_temperature_c = 80.0;
  EXPECT_TRUE(SingleModuleIdentificationRunner::validate(config, error)) << error;

  config.drag_load_feedforward_gain = 10.0;
  EXPECT_FALSE(SingleModuleIdentificationRunner::validate(config, error));
  EXPECT_NE(error.find("exceeds drag_max_torque_nm"), std::string::npos);
}
