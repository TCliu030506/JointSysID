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

TEST(ChannelLock, DifferentChannelsCanBeAcquiredTogether) {
  jointsysid::ChannelLock first;
  jointsysid::ChannelLock second;
  std::string error;
  ASSERT_TRUE(first.acquire("test", "one", error)) << error;
  ASSERT_TRUE(second.acquire("test", "two", error)) << error;
}

TEST(ChannelLock, ReleasedLockCanBeReacquired) {
  jointsysid::ChannelLock lock;
  std::string error;
  ASSERT_TRUE(lock.acquire("test", "release", error)) << error;
  lock.release();
  EXPECT_TRUE(lock.acquire("test", "release", error)) << error;
}
