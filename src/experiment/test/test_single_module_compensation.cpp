#include "single_module_compensation.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

using raitdog_parameter_identification::CompensationTestConfig;
using raitdog_parameter_identification::CompensationTestRunner;

TEST(SingleModuleCompensation, GeneratesSinusoidalTorqueReferenceImmediately) {
  CompensationTestConfig config;
  config.torque_amplitude_nm = 0.2;
  config.excitation_frequency_hz = 0.5;
  EXPECT_NEAR(CompensationTestRunner::targetTorque(config, 0.0), 0.0, 1e-12);
  EXPECT_NEAR(CompensationTestRunner::targetTorque(config, 0.5), 0.2, 1e-12);
}

TEST(SingleModuleCompensation, ComputesModelFeedforwardTorque) {
  CompensationTestConfig config;
  config.coulomb_friction_nm = 3.0;
  config.viscous_damping_nms_rad = 2.0;
  config.equivalent_inertia_kgm2 = 0.5;

  EXPECT_DOUBLE_EQ(
      CompensationTestRunner::feedforwardTorque(config, -2.0, 4.0),
      -3.0 + 2.0 * (-2.0) + 0.5 * 4.0);
  EXPECT_DOUBLE_EQ(CompensationTestRunner::feedforwardTorque(config, 0.0, 4.0), 2.0);
}

TEST(SingleModuleCompensation, DisablesFeedforwardWithoutCompensation) {
  CompensationTestConfig config;
  config.compensation_enabled = false;
  config.coulomb_friction_nm = 3.0;
  config.viscous_damping_nms_rad = 2.0;
  config.equivalent_inertia_kgm2 = 0.5;

  EXPECT_DOUBLE_EQ(CompensationTestRunner::feedforwardTorque(config, 2.0, 4.0), 0.0);
}

TEST(SingleModuleCompensation, RejectsInvalidModelParameters) {
  CompensationTestConfig config;
  config.equivalent_inertia_kgm2 = -0.1;
  std::string error;
  EXPECT_FALSE(CompensationTestRunner::validate(config, error));
  EXPECT_NE(error.find("inertia"), std::string::npos);
}

TEST(SingleModuleCompensation, RejectsObsoleteHoldConfiguration) {
  const auto path = std::filesystem::temp_directory_path() / "jointsysid_old_compensation_hold.yaml";
  { std::ofstream stream(path); stream << "settle_time_s: 2.0\n"; }
  char program[] = "compensation";
  char option[] = "--config";
  std::string filename = path.string();
  char* argv[] = {program, option, filename.data()};
  CompensationTestConfig config;
  std::string error;
  EXPECT_FALSE(CompensationTestRunner::parseArguments(3, argv, config, error));
  EXPECT_NE(error.find("settle_time_s is no longer supported"), std::string::npos);
  std::filesystem::remove(path);
}

TEST(SingleModuleCompensation, LoadsYamlAndAllowsCommandLineOverride) {
  const auto path = std::filesystem::temp_directory_path() /
                    "raitdog_compensation_config_test.yaml";
  {
    std::ofstream stream(path);
    stream << "node: 1\n"
           << "command_id: 1\n"
           << "feedback_id: 5\n"
           << "coulomb_friction_nm: 3.17\n"
           << "viscous_damping_nms_rad: 2.34\n"
           << "equivalent_inertia_kgm2: 0.122\n"
           << "torque_amplitude_nm: 0.4\n"
           << "feedback_continuity_enabled: false\n"
           << "compensation_enabled: true\n";
  }

  char program[] = "single_module_compensation_test";
  char config[] = "--config";
  std::string config_path = path.string();
  char kp[] = "--amplitude";
  char kp_value[] = "0.5";
  char continuity[] = "--feedback-continuity";
  char* argv[] = {program, config, config_path.data(), kp, kp_value, continuity};
  CompensationTestConfig parsed;
  std::string error;

  EXPECT_TRUE(CompensationTestRunner::parseArguments(6, argv, parsed, error)) << error;
  EXPECT_EQ(parsed.node, 1);
  EXPECT_EQ(parsed.command_id, 1U);
  EXPECT_EQ(parsed.feedback_id, 5U);
  EXPECT_NEAR(parsed.coulomb_friction_nm, 3.17, 1e-12);
  EXPECT_NEAR(parsed.viscous_damping_nms_rad, 2.34, 1e-12);
  EXPECT_NEAR(parsed.equivalent_inertia_kgm2, 0.122, 1e-12);
  EXPECT_NEAR(parsed.torque_amplitude_nm, 0.5, 1e-12);
  EXPECT_TRUE(parsed.feedback_continuity_enabled);

  std::filesystem::remove(path);
}

TEST(SingleModuleCompensation, CommandLineEnablesCompensation) {
  raitdog_parameter_identification::CompensationTestConfig config;
  config.compensation_enabled = false;
  std::string error;
  char name[] = "test";
  char option[] = "--enable-compensation";
  char* argv[] = {name, option};
  ASSERT_TRUE(raitdog_parameter_identification::CompensationTestRunner::parseArguments(
      2, argv, config, error)) << error;
  EXPECT_TRUE(config.compensation_enabled);
}
