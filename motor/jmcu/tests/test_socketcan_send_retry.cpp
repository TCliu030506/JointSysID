#include "socketcan_send_retry.hpp"

#include <cerrno>
#include <cstddef>
#include <iostream>

namespace {

int failures = 0;

void expect(bool condition, const char * message)
{
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    ++failures;
  }
}

void testTransientEnobufsIsRetried()
{
  int attempts = 0;
  const auto result = motor_control::detail::writeWithRetry(
    [&](const void *, std::size_t size) -> ssize_t {
      ++attempts;
      if (attempts < 3) {
        errno = ENOBUFS;
        return -1;
      }
      return static_cast<ssize_t>(size);
    },
    nullptr, 16U);

  expect(result == 16, "ENOBUFS must be retried until the write succeeds");
  expect(attempts == 3, "a transient ENOBUFS must require three attempts here");
}

void testPersistentEnobufsIsBounded()
{
  int attempts = 0;
  const auto result = motor_control::detail::writeWithRetry(
    [&](const void *, std::size_t) -> ssize_t {
      ++attempts;
      errno = ENOBUFS;
      return -1;
    },
    nullptr, 16U);

  expect(result == -1, "persistent ENOBUFS must still fail");
  expect(motor_control::detail::kMaxWriteRetries == 10,
    "SocketCAN send retry limit must be ten retries");
  expect(attempts == 11,
    "persistent ENOBUFS must make one initial attempt plus ten retries");
}

void testNonTransientErrorIsNotRetried()
{
  int attempts = 0;
  const auto result = motor_control::detail::writeWithRetry(
    [&](const void *, std::size_t) -> ssize_t {
      ++attempts;
      errno = EPIPE;
      return -1;
    },
    nullptr, 16U);

  expect(result == -1, "non-transient write errors must fail");
  expect(attempts == 1, "non-transient write errors must not be retried");
}

void testRetryCanBeConfigured()
{
  int disabled_attempts = 0;
  const auto disabled_result = motor_control::detail::writeWithRetry(
    [&](const void *, std::size_t) -> ssize_t {
      ++disabled_attempts;
      errno = ENOBUFS;
      return -1;
    }, nullptr, 16U, false, 10, std::chrono::milliseconds(1));
  expect(disabled_result == -1, "disabled retry must return the write error");
  expect(disabled_attempts == 1, "disabled retry must make one attempt");

  int limited_attempts = 0;
  const auto limited_result = motor_control::detail::writeWithRetry(
    [&](const void *, std::size_t) -> ssize_t {
      ++limited_attempts;
      errno = ENOBUFS;
      return -1;
    }, nullptr, 16U, true, 2, std::chrono::milliseconds(0));
  expect(limited_result == -1, "configured retry exhaustion must fail");
  expect(limited_attempts == 3,
    "configured retry count must control total write attempts");
}

}  // namespace

int main()
{
  testTransientEnobufsIsRetried();
  testPersistentEnobufsIsBounded();
  testNonTransientErrorIsNotRetried();
  testRetryCanBeConfigured();
  if (failures != 0) {
    std::cerr << failures << " SocketCAN send retry assertion(s) failed\n";
  }
  return failures == 0 ? 0 : 1;
}
