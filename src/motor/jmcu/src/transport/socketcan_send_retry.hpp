#pragma once

#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <utility>

#include <sys/types.h>

namespace motor_control::detail {

constexpr int kMaxWriteRetries = 10;
constexpr auto kWriteRetryDelay = std::chrono::milliseconds(1);

inline bool isRetryableWriteError(const int error) noexcept
{
  return error == EAGAIN || error == EWOULDBLOCK || error == ENOBUFS;
}

template<typename Writer>
ssize_t writeWithRetry(
  Writer && writer, const void * data, const std::size_t size,
  const bool enabled = true, const std::uint32_t max_retries = kMaxWriteRetries,
  const std::chrono::milliseconds retry_delay = kWriteRetryDelay)
{
  std::uint32_t retries = 0U;
  while (true) {
    const auto written = writer(data, size);
    if (written == static_cast<ssize_t>(size)) {
      return written;
    }
    if (written < 0 && errno == EINTR) {
      continue;
    }
    if (written < 0 && enabled && isRetryableWriteError(errno) && retries < max_retries) {
      ++retries;
      std::this_thread::sleep_for(retry_delay);
      continue;
    }
    return written;
  }
}

}  // namespace motor_control::detail
