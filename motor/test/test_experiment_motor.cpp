#include <gtest/gtest.h>
#include <filesystem>
#include <csignal>
#include <memory>
#include <string>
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
};

class FailingFeedbackMotor : public jointsysid::IMotor {
 public:
  explicit FailingFeedbackMotor(std::shared_ptr<Calls> calls, bool fail = true)
      : calls_(std::move(calls)), fail_(fail) {}
  bool connect() override { ++calls_->connects; return true; }
  bool enable() override { return !calls_->fail_enable; }
  bool sendMitCommand(const motor_control::MotorCommand&) override {
    ++calls_->commands;
    if (calls_->commands == calls_->interrupt_at) std::raise(SIGINT);
    return calls_->commands != calls_->fail_command_at;
  }
  std::optional<motor_control::MotorState> readState() const override {
    motor_control::MotorState state;
    state.valid = reads_++ == 0 || !fail_;
    state.online = state.valid;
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
}

TEST(ExperimentMotor, FeedbackFailureStopsCommandsAndDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_feedback_failure_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.settle_time_s = 0.0;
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
  config.plot_enabled = false;
  config.settle_time_s = 0.0;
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

TEST(ExperimentMotor, SuccessfulAcquisitionWritesDataAndDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_success_test";
  std::filesystem::remove_all(directory);
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.settle_time_s = 0.0;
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
  config.settle_time_s = 0.0;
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
  config.settle_time_s = 0.0;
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
  config.settle_time_s = 0.0;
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
TEST(ExperimentMotor, RecordingFailureAbortsAndDisables) {
  auto calls = std::make_shared<Calls>();
  auto directory = std::filesystem::temp_directory_path() / "jointsysid_full_device_test";
  std::filesystem::remove_all(directory);
  std::filesystem::create_directory(directory);
  std::filesystem::create_symlink("/dev/full", directory / "raw_measurements.csv");
  raitdog_parameter_identification::SingleModuleConfig config;
  config.output_dir = directory.string();
  config.overwrite = true;
  config.settle_time_s = 0.0;
  config.excitation_duration_s = 0.01;
  raitdog_parameter_identification::SingleModuleIdentificationRunner runner(
      config, std::make_unique<FailingFeedbackMotor>(calls, false));
  EXPECT_NE(runner.run(), 0);
  EXPECT_EQ(calls->disables, 1);
  EXPECT_EQ(calls->closes, 1);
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
