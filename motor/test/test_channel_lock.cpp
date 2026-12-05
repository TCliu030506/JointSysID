#include <gtest/gtest.h>
#include "../channel_lock.hpp"

TEST(ChannelLock, SameChannelIsExclusiveAndCanBeReopened) {
  jointsysid::ChannelLock first;
  jointsysid::ChannelLock second;
  std::string error;
  ASSERT_TRUE(first.acquire("test", "channel", error)) << error;
  EXPECT_FALSE(second.acquire("test", "channel", error));
  first.release();
  EXPECT_TRUE(second.acquire("test", "channel", error)) << error;
}
