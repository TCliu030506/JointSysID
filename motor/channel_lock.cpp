#include "channel_lock.hpp"

#include <cctype>
#include <filesystem>
#include <system_error>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#include <mutex>
#include <unordered_set>
#else
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace jointsysid {

#ifdef _WIN32
namespace {
std::mutex process_locks_mutex;
std::unordered_set<std::string> process_locks;
}
#endif

ChannelLock::~ChannelLock() { release(); }

bool ChannelLock::acquire(const std::string& backend, const std::string& channel,
                          std::string& error) {
  release();
  std::string name = "jointsysid_" + backend + "_" + channel;
  for (char& character : name) {
    if (!std::isalnum(static_cast<unsigned char>(character))) character = '_';
  }
#ifdef _WIN32
  std::lock_guard<std::mutex> guard(process_locks_mutex);
  if (process_locks.count(name) != 0) {
    error = "channel is already locked in this process: " + backend + "/" + channel;
    return false;
  }
  HANDLE handle = CreateMutexA(nullptr, FALSE, ("Local\\" + name).c_str());
  if (!handle) {
    error = "cannot create channel lock " + name + ": " + std::to_string(GetLastError());
    return false;
  }
  const DWORD result = WaitForSingleObject(handle, 0);
  if (result != WAIT_OBJECT_0 && result != WAIT_ABANDONED) {
    error = "cannot lock channel " + backend + "/" + channel;
    if (result == WAIT_FAILED) error += ": " + std::to_string(GetLastError());
    CloseHandle(handle);
    return false;
  }
  handle_ = handle;
  name_ = name;
  process_locks.insert(name);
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
    std::lock_guard<std::mutex> guard(process_locks_mutex);
    ReleaseMutex(static_cast<HANDLE>(handle_));
    CloseHandle(static_cast<HANDLE>(handle_));
    process_locks.erase(name_);
    handle_ = nullptr;
    name_.clear();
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
