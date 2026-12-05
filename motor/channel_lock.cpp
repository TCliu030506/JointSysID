#include "channel_lock.hpp"

#include <cctype>
#include <filesystem>
#include <system_error>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace jointsysid {

ChannelLock::~ChannelLock() { release(); }

bool ChannelLock::acquire(const std::string& backend, const std::string& channel,
                          std::string& error) {
  release();
  std::string name = "jointsysid_" + backend + "_" + channel;
  for (char& character : name) {
    if (!std::isalnum(static_cast<unsigned char>(character))) character = '_';
  }
#ifdef _WIN32
  HANDLE handle = CreateSemaphoreA(nullptr, 1, 1, ("Local\\" + name).c_str());
  if (!handle) {
    error = "cannot create channel lock " + name + ": " + std::to_string(GetLastError());
    return false;
  }
  if (WaitForSingleObject(handle, 0) != WAIT_OBJECT_0) {
    error = "channel is locked: " + backend + "/" + channel;
    CloseHandle(handle);
    return false;
  }
  handle_ = handle;
#else
  const auto path = std::filesystem::temp_directory_path() / (name + ".lock");
  fd_ = ::open(path.c_str(), O_CREAT | O_RDWR, 0666);
  if (fd_ < 0) {
    error = "cannot open channel lock " + path.string() + ": " + std::strerror(errno);
    return false;
  }
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    error = "cannot lock channel " + backend + "/" + channel + ": " + std::strerror(errno);
    ::close(fd_);
    fd_ = -1;
    return false;
  }
#endif
  return true;
}

void ChannelLock::release() noexcept {
#ifdef _WIN32
  if (handle_) {
    ReleaseSemaphore(static_cast<HANDLE>(handle_), 1, nullptr);
    CloseHandle(static_cast<HANDLE>(handle_));
    handle_ = nullptr;
  }
#else
  if (fd_ >= 0) {
    ::flock(fd_, LOCK_UN);
    ::close(fd_);
    fd_ = -1;
  }
#endif
}

}  // namespace jointsysid
