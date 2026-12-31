#pragma once

#include <algorithm>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace minirtc {

// In-memory scheduling hints only. Do not retain a destination port, passwords
// or a prior peer's candidates. Every check must target this generation's SDP.
class IcePathHistory {
 public:
  struct Hint {
    std::string local;
    unsigned family = 0;
    int64_t verified_ms = 0;
  };

  static IcePathHistory& Instance() {
    static IcePathHistory history;
    return history;
  }

  static size_t Key(const std::string& peer, const std::string& servers,
                    std::vector<std::string> local, bool bypass, uint64_t network) {
    if (peer.empty() || local.empty()) return 0;
    std::sort(local.begin(), local.end());
    std::string scope = peer + '\n' + servers + '\n' + std::to_string(network) +
                        (bypass ? "/physical" : "/system");
    for (const auto& ip : local) scope += "\n" + ip;
    return std::hash<std::string>{}(scope);
  }

  Hint Lookup(size_t key, int64_t now) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = entries_.find(key);
    if (it == entries_.end()) return {};
    if (it->second.verified_ms > now || now - it->second.verified_ms >= 180000) {
      entries_.erase(it);
      return {};
    }
    return it->second;
  }

  void Remember(size_t key, const std::string& local, unsigned family, int64_t now) {
    if (!key || local.empty() || (family != 4 && family != 6)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (entries_.size() >= 128 && !entries_.count(key)) {
      entries_.erase(std::min_element(entries_.begin(), entries_.end(),
          [](const auto& a, const auto& b) {
            return a.second.verified_ms < b.second.verified_ms;
          }));
    }
    entries_[key] = {local, family, now};
  }

 private:
  std::mutex mutex_;
  std::map<size_t, Hint> entries_;
};

}  // namespace minirtc
