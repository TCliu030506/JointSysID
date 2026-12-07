#include <gtest/gtest.h>
#include <filesystem>
#include <cmath>
#include <fstream>
#include <sstream>
#include <csignal>
#include <memory>
#include <string>
#include <thread>
#include "motor.hpp"
#include "single_module_identification.hpp"
#include "single_module_compensation.hpp"

namespace {
struct Calls {
  int connects{0};
  int commands{0};
  int disables{0};
  int closes{0};
  int fail_command_at{0};
  int interrupt_at{0};
  bool report_fault{false};
  bool fail_enable{false};
  int stall_at_command{0};
  double velocity{0.0};
  std::vector<motor_control::MotorCommand> sent_commands;
};

class FailingFeedbackMotor : public jointsysid::IMotor {
 public:
  explicit FailingFeedbackMotor(std::shared_ptr<Calls> calls, bool fail = true)
      : calls_(std::move(calls)), fail_(fail) {}
  bool connect() override { ++calls_->connects; return true; }
  bool enable() override { return !calls_->fail_enable; }
  bool sendMitCommand(const motor_control::MotorCommand& command) override {
    ++calls_->commands;
    calls_->sent_commands.push_back(command);
    if (calls_->commands == calls_->stall_at_command) std::this_thread::sleep_for(std::chrono::milliseconds(26));
    if (calls_->commands == calls_->interrupt_at) std::raise(SIGINT);
    return calls_->commands != calls_->fail_command_at;
  }
  std::optional<motor_control::MotorState> readState() const override {
    motor_control::MotorState state;
    state.valid = reads_++ == 0 || !fail_;
    state.online = state.valid;
    state.velocity_rad_s = calls_->velocity;
    if (calls_->report_fault && reads_ > 1) state.error_code = 1;
    state.received_at = std::chrono::steady_clock::now();
    return state;
  }
  bool disable() override { ++calls_->disables; return true; }
  void close() noexcept override { ++calls_->closes; }
  motor_control::MotorBusHealth health() const noexcept override {
    motor_control::MotorBusHealth health;
    health.running = true;
    health.transport_open = true;
    return health;
  }
  motor_control::MotorBusStatistics statistics() const noexcept override { return {}; }
  std::string lastError() const override { return {}; }

 private:
  std::shared_ptr<Calls> calls_;
  mutable int reads_{0};
  bool fail_;
};

class ExampleTorqueSensor : public raitdog_parameter_identification::TorqueSensor {
 public:
  std::optional<double> readTorqueNm() noexcept override { return 0.42; }
};
}

TEST(ExperimentMotor, RecordsSensorAndMitCommand) {
  auto calls = std::make_shared<Calls>();
  calls->velocity = 0.2;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_sensor_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.01;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false),
      std::make_unique<ExampleTorqueSensor>());
  ASSERT_EQ(runner.run(), 0);
  std::ifstream csv(directory / "raw_measurements.csv");
  std::string header, row;
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, header)));
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, row)));
  EXPECT_NE(header.find("mit_target_torque_nm,sensor_torque_nm"), std::string::npos);
  std::vector<std::string> fields;
  std::istringstream values(row);
  for (std::string field; std::getline(values, field, ',');) fields.push_back(field);
  ASSERT_GE(fields.size(), 38u);
  EXPECT_NEAR(std::stod(fields[21]), 0.42, 1e-12);
  EXPECT_EQ(fields[14], "excitation");
  EXPECT_EQ(fields[0], fields[15]);
  EXPECT_LE(std::stod(fields[15]), std::stod(fields[31]));
  EXPECT_LE(std::stod(fields[31]), std::stod(fields[32]));
  EXPECT_NEAR(std::stod(fields[20]), std::stod(fields[6]) - config.excitation_kd * calls->velocity, 1e-12);
  bool nonzero_excitation = false;
  while (std::getline(csv, row)) {
    std::istringstream next(row);
    fields.clear();
    for (std::string field; std::getline(next, field, ',');) fields.push_back(field);
    ASSERT_GE(fields.size(), 38u);
    EXPECT_EQ(fields[14], "excitation");
    if (std::abs(std::stod(fields[6])) > 1e-9) nonzero_excitation = true;
  }
  EXPECT_TRUE(nonzero_excitation);
  csv.close();
  std::filesystem::remove_all(directory);
}

class DualMotorLoadFeedforward : public testing::TestWithParam<double> {};

TEST_P(DualMotorLoadFeedforward, RecordsAndAppliesSelectedGain) {
  auto tested_calls = std::make_shared<Calls>();
  auto drag_calls = std::make_shared<Calls>();
  drag_calls->velocity = 0.1;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_dual_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.03;
  config.drag_enabled = true;
  config.drag_frequencies_hz = {0.5, 1.0};
  config.drag_amplitudes_rad_s = {0.2, 0.1};
  config.drag_kd = 1.0;
  config.drag_ki = 0.1;
  config.drag_error_derivative_gain = 0.01;
  config.drag_load_feedforward_gain = GetParam();
  config.drag_integral_limit_nm = 0.5;
  config.drag_max_torque_nm = 2.0;
  config.drag_max_velocity_rad_s = 2.0;
  config.drag_max_temperature_c = 80;
  std::string error;
  ASSERT_TRUE(raitdog_parameter_identification::SingleModuleIdentificationRunner::validate(config, error)) << error;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(tested_calls, false),
      std::make_unique<ExampleTorqueSensor>(), std::make_unique<FailingFeedbackMotor>(drag_calls, false));
  ASSERT_EQ(runner.run(), 0);
  EXPECT_EQ(tested_calls->disables, 1);
  EXPECT_EQ(drag_calls->disables, 1);
  std::ifstream csv(directory / "raw_measurements.csv");
  std::string header, row;
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, header)));
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, row)));
  std::vector<std::string> fields;
  std::istringstream values(row);
  for (std::string field; std::getline(values, field, ',');) fields.push_back(field);
  ASSERT_EQ(fields.size(), 39u);
  EXPECT_NEAR(std::stod(fields[25]), 0.2 * std::sin(3.141592653589793 * std::stod(fields[0])) +
                                    0.1 * std::sin(2 * 3.141592653589793 * std::stod(fields[0])), 1e-12);
  EXPECT_NEAR(std::stod(fields[26]), std::stod(fields[25]) - 0.1, 1e-12);
  EXPECT_NEAR(std::stod(fields[30]), std::stod(fields[26]) + GetParam() * std::stod(fields[6]), 1e-12);
  const double first_error = std::stod(fields[26]);
  const double first_observed = std::stod(fields[15]);
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, row)));
  fields.clear();
  std::istringstream next(row);
  for (std::string field; std::getline(next, field, ',');) fields.push_back(field);
  ASSERT_EQ(fields.size(), 39u);
  const double t = std::stod(fields[0]);
  const double dt = std::stod(fields[15]) - first_observed;
  const double expected_velocity = 0.2 * std::sin(2 * 3.141592653589793 * 0.5 * t) +
                                   0.1 * std::sin(2 * 3.141592653589793 * t);
  const double error_now = expected_velocity - 0.1;
  const double expected_i = 0.1 * error_now * dt;
  const double expected_d = 0.01 * (error_now - first_error) / (0.02 + dt);
  EXPECT_NEAR(std::stod(fields[25]), expected_velocity, 1e-12);
  EXPECT_NEAR(std::stod(fields[27]), expected_i, 1e-10);
  EXPECT_NEAR(std::stod(fields[28]), expected_d, 1e-10);
  const double expected_load = GetParam() * std::stod(fields[6]);
  const double expected_feedforward = expected_i + expected_d + expected_load;
  EXPECT_NEAR(std::stod(fields[38]), expected_load, 1e-10);
  EXPECT_NEAR(std::stod(fields[29]), expected_feedforward, 1e-10);
  EXPECT_NEAR(std::stod(fields[30]), error_now + expected_feedforward, 1e-10);
  ASSERT_GE(drag_calls->sent_commands.size(), 3u);
  EXPECT_NEAR(drag_calls->sent_commands[2].torque_nm, expected_feedforward, 1e-10);
  csv.close();
  std::filesystem::remove_all(directory);
}

INSTANTIATE_TEST_SUITE_P(OffAndOn, DualMotorLoadFeedforward, testing::Values(0.0, -0.25));

TEST(ExperimentMotor, DragCommandFailureStopsBothMotors) {
  auto tested_calls = std::make_shared<Calls>();
  auto drag_calls = std::make_shared<Calls>();
  drag_calls->fail_command_at = 2;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_dual_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.03;
  config.drag_enabled = true;
  config.drag_frequencies_hz = {0.5};
  config.drag_amplitudes_rad_s = {0.2};
  config.drag_kd = 1;
  config.drag_integral_limit_nm = 0.5;
  config.drag_max_torque_nm = 2;
  config.drag_max_velocity_rad_s = 2;
  config.drag_max_temperature_c = 80;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(tested_calls, false), nullptr,
      std::make_unique<FailingFeedbackMotor>(drag_calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(tested_calls->disables, 1);
  EXPECT_EQ(drag_calls->disables, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, FeedbackFailureStopsCommandsAndDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_feedback_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.1;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->connects, 1);
  EXPECT_EQ(calls->commands, 1);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, DryRunDoesNotConnect) {
  auto calls = std::make_shared<Calls>();
  raitdog_parameter_identification::SingleModuleConfig config;
  config.dry_run = true;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls));
  EXPECT_EQ(runner.run(), 0);
  EXPECT_EQ(calls->connects, 0);
}

TEST(ExperimentMotor, CompensationFeedbackFailureDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_compensation_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::CompensationTestConfig config;
  config.output_dir = directory;
  config.duration_s = 0.1;
  raitdog_parameter_identification::CompensationTestRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->connects, 1);
  EXPECT_EQ(calls->commands, 1);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, CompensationRecordsReferenceFeedbackAndSensor) {
  auto calls = std::make_shared<Calls>();
  calls->velocity = 0.1;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_compensation_sensor_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::CompensationTestConfig config;
  config.output_dir = directory;
  config.duration_s = 0.01;
  config.coulomb_friction_nm = 0.3;
  config.viscous_damping_nms_rad = 0.2;
  config.equivalent_inertia_kgm2 = 0.0;
  config.compensation_enabled = true;
  raitdog_parameter_identification::CompensationTestRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false),
      std::make_unique<ExampleTorqueSensor>());
  ASSERT_EQ(runner.run(), 0);
  std::ifstream csv(directory / "compensation_measurements.csv");
  std::string header, row;
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, header)));
  ASSERT_TRUE(static_cast<bool>(std::getline(csv, row)));
  std::istringstream values(row);
  std::vector<std::string> fields;
  for (std::string field; std::getline(values, field, ',');) fields.push_back(field);
  ASSERT_EQ(fields.size(), 24u);
  EXPECT_EQ(fields[0], fields[19]);
  EXPECT_LE(std::stod(fields[19]), std::stod(fields[20]));
  EXPECT_LE(std::stod(fields[20]), std::stod(fields[21]));
  EXPECT_NEAR(std::stod(fields[6]), config.torque_amplitude_nm *
      std::sin(2 * 3.141592653589793 * config.excitation_frequency_hz * std::stod(fields[0])), 1e-12);
  EXPECT_NEAR(std::stod(fields[7]), 0.32, 1e-12);
  EXPECT_NEAR(std::stod(fields[8]), std::stod(fields[6]) + 0.32, 1e-12);
  EXPECT_NEAR(std::stod(fields[10]), 0.42, 1e-12);
  EXPECT_EQ(fields[18], "trajectory");
  ASSERT_GE(calls->sent_commands.size(), 2u);
  EXPECT_DOUBLE_EQ(calls->sent_commands[1].kp, 0.0);
  EXPECT_DOUBLE_EQ(calls->sent_commands[1].kd, 0.0);
  EXPECT_NEAR(calls->sent_commands[1].torque_nm, std::stod(fields[8]), 1e-12);
  csv.close();
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, SuccessfulAcquisitionWritesDataAndDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_success_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.01;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_EQ(runner.run(), 0);
  EXPECT_TRUE(std::filesystem::exists(directory / "raw_measurements.csv"));
  EXPECT_TRUE(std::filesystem::exists(directory / "metadata.json"));
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, CommandFailureStopsAndDisables) {
  auto calls = std::make_shared<Calls>();
  calls->fail_command_at = 2;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_command_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.1;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->commands, 2);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, EnableFailureStillRequestsDisableAndCloses) {
  auto calls = std::make_shared<Calls>();
  calls->fail_enable = true;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_enable_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, InterruptStopsAndDisables) {
  auto calls = std::make_shared<Calls>();
  calls->interrupt_at = 2;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_interrupt_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.1;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->commands, 2);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, FaultFeedbackStopsAndDisables) {
  auto calls = std::make_shared<Calls>();
  calls->report_fault = true;
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_fault_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.excitation_duration_s = 0.1;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->commands, 1);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::filesystem::remove_all(directory);
}

#ifndef _WIN32
TEST(ExperimentMotor, RecordingHeaderFailureDoesNotConnect) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_full_device_test";
  std::filesystem::remove_all(directory);
  std::filesystem::create_directory(directory);
  std::filesystem::create_symlink("/dev/full", directory / "raw_measurements.csv");
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.overwrite = true;
  config.excitation_duration_s = 0.01;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->connects, 0);
  EXPECT_EQ(calls->commands, 0);
  std::filesystem::remove_all(directory);
}
#endif

TEST(ExperimentMotor, DryRunCompensationDoesNotConnect) {
  auto calls = std::make_shared<Calls>();
  raitdog_parameter_identification::CompensationTestConfig config;
  config.dry_run = true;
  raitdog_parameter_identification::CompensationTestRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls));
  EXPECT_EQ(runner.run(), 0);
  EXPECT_EQ(calls->connects, 0);
}

TEST(ExperimentMotor, OutputCreationFailureDoesNotConnect) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_existing_output_test";
  std::filesystem::remove_all(directory);
  std::filesystem::create_directory(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->connects, 0);
  std::filesystem::remove_all(directory);
}

TEST(ExperimentMotor, CompensationDoesNotSubmitAnotherCommandAfterWatchdogGap) {
  auto calls = std::make_shared<Calls>();
  calls->stall_at_command = 2;
  const auto directory = std::filesystem::temp_directory_path() / "jointsysid_watchdog_gap_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::CompensationTestConfig config;
  config.output_dir = directory;
  config.duration_s = 0.10;
  raitdog_parameter_identification::CompensationTestRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->commands, 2);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
  std::ifstream metadata(directory / "metadata.json");
  std::ostringstream result;
  result << metadata.rdbuf();
  EXPECT_NE(result.str().find("command submission deadline missed"), std::string::npos);
  metadata.close();
  std::filesystem::remove_all(directory);
}
