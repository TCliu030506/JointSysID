#include <gtest/gtest.h>
#include "motor.hpp"

TEST(JmcuMotor, ContinuityFlagDoesNotDisableFeedbackWatchdog) {
  jointsysid::MotorConnection config;
  config.feedback_continuity_enabled = false;
  auto motor = jointsysid::makeMotorConfig(config);
  EXPECT_FALSE(motor.feedback_continuity_enabled);
  EXPECT_TRUE(motor.disable_on_feedback_timeout);
}

TEST(JmcuMotor, TransmitPeriodIsConfigurable) {
  jointsysid::MotorConnection config;
  config.transmit_period = std::chrono::milliseconds(5);
  auto can = jointsysid::makeCanConfig(config);
  EXPECT_EQ(can.transmit_period, std::chrono::milliseconds(5));
  auto motor = jointsysid::makeMotorConfig(config);
  EXPECT_GE(motor.command_timeout, std::chrono::milliseconds(20));
  config.transmit_period = std::chrono::milliseconds(20);
  motor = jointsysid::makeMotorConfig(config);
  EXPECT_GE(motor.command_timeout, std::chrono::milliseconds(40));
}
