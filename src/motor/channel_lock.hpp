#pragma once

#include <string>

namespace jointsysid {

class ChannelLock {
 public:
  // On Windows, acquire and release must run on the same thread.
  ChannelLock() = default;
  ChannelLock(const ChannelLock&) = delete;
  ChannelLock& operator=(const ChannelLock&) = delete;
  ~ChannelLock();
  bool acquire(const std::string& backend, const std::string& channel, std::string& error);
  void release() noexcept;

 private:
#ifdef _WIN32
  void* handle_{nullptr};
  std::string name_;
#else
  int fd_{-1};
#endif
};

}  // namespace jointsysid
