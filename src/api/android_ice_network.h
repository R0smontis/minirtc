#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace minirtc {

// Published by the embedding app at attach, resume and before each connection.
// Only the current default network is eligible for pinning. Never rebind an
// established connection or redirect other apps, a VPN or an inactive SIM.
struct AndroidIceNetwork {
  uint64_t handle = 0;
  std::vector<std::string> addresses;

  bool Owns(const std::string& ip) const {
    for (const auto& address : addresses)
      if (address == ip) return handle != 0;
    return false;
  }
};

class AndroidIceNetworks {
 public:
  static AndroidIceNetwork Snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_;
  }

  static void Publish(AndroidIceNetwork value) {
    std::lock_guard<std::mutex> lock(mutex_);
    current_ = std::move(value);
  }

 private:
  inline static std::mutex mutex_;
  inline static AndroidIceNetwork current_;
};

}  // namespace minirtc
