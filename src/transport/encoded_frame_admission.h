#pragma once

#include <cstdint>
#include <optional>

namespace minirtc {

// Dropping an already encoded delta invalidates the rest of its GOP.
// An IDR alone can have a high predicted drain time while the oldest packet
// has only just arrived. Keep pacing its dependants at the normal rate until
// the backlog persists or the existing packet-age limit is reached.
class EncodedFrameAdmission {
 public:
  bool Congested(int64_t now_ms, bool predicted_over, bool oldest_over,
                 int64_t sustain_ms) {
    if (!predicted_over) above_since_.reset();
    if (oldest_over) return true;
    if (!predicted_over) return false;
    if (!above_since_ || now_ms < *above_since_) above_since_ = now_ms;
    return now_ms - *above_since_ >= sustain_ms;
  }

 private:
  std::optional<int64_t> above_since_;
};

}  // namespace minirtc
