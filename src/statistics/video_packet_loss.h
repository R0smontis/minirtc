#pragma once

#include <bitset>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace minirtc {

// A connection reports one loss rate, but each display has its own RTP
// sequence space. Keep that space with its receiver, including when another
// display temporarily takes over. Only combine counts across streams.
class VideoPacketLoss {
 public:
  struct Stream {
    bool initialized = false;
    uint32_t ssrc = 0;
    uint16_t highest = 0;
    uint64_t period = 0;
    std::bitset<256> missing;  // Bit n means highest - n was missing.
  };

  void Observe(Stream& stream, uint32_t ssrc, uint16_t sequence) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!stream.initialized || stream.ssrc != ssrc) {
      stream = {true, ssrc, sequence, period_, {}};
      ++expected_;
      return;
    }
    if (stream.period != period_) {
      stream.period = period_;
      stream.missing.reset();
    }
    const auto forward = static_cast<uint16_t>(sequence - stream.highest);
    if (!forward) return;
    if (forward < 0x8000) {
      expected_ += forward;
      lost_ += forward - 1;
      // The common in-order case with no holes needs no bitmap update.
      if (forward != 1 || stream.missing.any()) {
        stream.missing <<= forward;
        if (forward > 1) {
          for (std::size_t i = 1; i < forward && i < stream.missing.size(); ++i)
            stream.missing.set(i);
        }
      }
      stream.highest = sequence;
      return;
    }
    // A late original can close a hole once, only on its own stream
    // and in the report where that gap was charged.
    const auto age = static_cast<uint16_t>(stream.highest - sequence);
    if (age < stream.missing.size() && stream.missing.test(age)) {
      stream.missing.reset(age);
      --lost_;
    }
  }

  float Sample() {
    std::lock_guard<std::mutex> lock(mutex_);
    const float rate =
        expected_ ? static_cast<float>(lost_) / static_cast<float>(expected_)
                  : 0.0f;
    ++period_;
    expected_ = lost_ = 0;
    return rate;
  }

 private:
  std::mutex mutex_;
  uint64_t period_ = 0;
  uint64_t expected_ = 0;
  uint64_t lost_ = 0;
};

}  // namespace minirtc
