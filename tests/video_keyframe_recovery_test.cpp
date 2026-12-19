// SPDX-License-Identifier: LGPL-3.0-only
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

#include "rtp_video_receiver.h"

using namespace minirtc;

int main() {
  std::mutex mutex;
  std::condition_variable available;
  std::vector<uint8_t> delivered;
  RtpVideoReceiver receiver(std::make_shared<SystemClock>());
  receiver.SetMediaConfig(1, 2, rtp::H265);
  receiver.SetVideoJitterBufferDisabled(true);
  std::atomic<int> fir_packets{0};
  receiver.SetSendDataFunc([&](const char* raw, size_t size) {
    const auto* p = reinterpret_cast<const uint8_t*>(raw);
    size_t off = 0;
    while (off + 4 <= size) {
      const uint8_t version = (p[off] >> 6) & 0x03;
      const uint8_t fmt = p[off] & 0x1F;
      const uint8_t pt = p[off + 1];
      const size_t len_bytes =
          (static_cast<size_t>((p[off + 2] << 8) | p[off + 3]) + 1u) * 4u;
      if (version != 2 || off + len_bytes > size) break;
      if (pt == 206 && fmt == 4) {
        fir_packets.fetch_add(1, std::memory_order_relaxed);
        break;
      }
      off += len_bytes;
    }
    return 0;
  });
  receiver.SetOnReceiveCompleteFrame([&](std::unique_ptr<ReceivedFrame> frame) {
    std::lock_guard lock(mutex);
    delivered.push_back(frame->Buffer()[frame->Size() - 1]);
    available.notify_one();
  });
  auto packet = [&](uint16_t sequence, uint16_t timestamp, uint8_t nal,
                    bool marker, uint8_t body) {
    const uint8_t bytes[] = {0x80, static_cast<uint8_t>((marker ? 0x80 : 0) | rtp::H265),
      static_cast<uint8_t>(sequence >> 8), static_cast<uint8_t>(sequence), 0, 0,
      static_cast<uint8_t>(timestamp >> 8), static_cast<uint8_t>(timestamp),
      0, 0, 0, 1, static_cast<uint8_t>(nal << 1), 1, body};
    RtpPacket parsed;
    if (!parsed.Build(bytes, sizeof(bytes))) return false;
    receiver.InsertRtpPacket(parsed);
    return true;
  };
  const auto frame = [&](uint16_t start, uint16_t ts, uint8_t type, uint8_t tag) {
    return packet(start, ts, 35, false, 0x50) && packet(start + 1, ts, type, true, tag);
  };
  // Lose 102/103 ahead of a complete IDR. Later lose 108/109 ahead of a
  // delta. Only the dependent delta should be skipped at the next IDR.
  if (!frame(100, 1500, 19, 1) || !frame(104, 4500, 19, 3) ||
      !frame(106, 6000, 1, 4) || !frame(110, 9000, 1, 6) ||
      !frame(112, 10500, 19, 7) || !frame(114, 12000, 1, 8)) return 1;
  receiver.Start();
  std::unique_lock lock(mutex);
  const bool reached = available.wait_for(lock, std::chrono::seconds(2), [&] {
    return !delivered.empty() && delivered.back() == 8;
  });
  const bool correct = reached && delivered == std::vector<uint8_t>{1, 3, 4, 7, 8};
  lock.unlock();
  receiver.Stop();
  if (!correct) {
    std::fprintf(stderr, "a lost parent blocked a complete IDR or a dependent delta escaped\n");
    return 1;
  }
  // No new RTP and no periodic pass: the existing delta can only advance
  // when the decoder releases capacity and notifies the receiver.
  bool has_capacity = false;
  bool refused = false;
  receiver.SetPeriod(std::chrono::hours(1));
  receiver.SetFrameAdmissionFunc([&](bool) {
    std::lock_guard guard(mutex);
    if (!has_capacity) {
      refused = true;
      available.notify_one();
    }
    return has_capacity;
  });
  if (!frame(116, 13500, 1, 9)) return 1;
  receiver.Start();
  lock.lock();
  const bool held = available.wait_for(lock, std::chrono::seconds(2), [&] { return refused; });
  has_capacity = true;
  lock.unlock();
  receiver.NotifyDecodeSlotAvailable();
  lock.lock();
  const bool resumed = available.wait_for(lock, std::chrono::seconds(2), [&] {
    return delivered.back() == 9;
  });
  lock.unlock();
  receiver.Stop();
  if (!held || !resumed || delivered != std::vector<uint8_t>{1, 3, 4, 7, 8, 9}) {
    std::fputs("decoder slot release failed to resume ordered delivery\n", stderr);
    return 1;
  }
  // Sustained decoder admission backpressure with a growing delta queue must
  // drop the stale backlog and request a fresh IDR instead of accumulating
  // up to kMaxFrameAssemblyMs (1500 ms) of latency.
  has_capacity = false;
  fir_packets.store(0, std::memory_order_relaxed);
  receiver.SetPeriod(std::chrono::milliseconds(10));
  receiver.SetRelayPath(false);
  receiver.SetMaxFrameRate(120);
  if (!frame(118, 15000, 1, 10) || !frame(120, 16500, 1, 11) ||
      !frame(122, 18000, 1, 12) || !frame(124, 19500, 1, 13))
    return 1;
  receiver.Start();
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(700);
  while (fir_packets.load(std::memory_order_relaxed) == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const bool backlog_requested_idr =
      fir_packets.load(std::memory_order_relaxed) > 0;
  if (!frame(126, 21000, 19, 14) || !frame(128, 22500, 1, 15)) return 1;
  {
    std::lock_guard guard(mutex);
    has_capacity = true;
  }
  receiver.NotifyDecodeSlotAvailable();
  lock.lock();
  const bool recovered = available.wait_for(lock, std::chrono::seconds(2), [&] {
    return !delivered.empty() && delivered.back() == 15;
  });
  const auto expected_after_recovery =
      std::vector<uint8_t>{1, 3, 4, 7, 8, 9, 14, 15};
  const bool backlog_correct =
      backlog_requested_idr && recovered && delivered == expected_after_recovery;
  lock.unlock();
  receiver.Stop();
  if (!backlog_correct) {
    std::fputs("admission-stalled delta backlog failed to drop and recover on IDR\n",
               stderr);
    return 1;
  }
  std::puts("video_keyframe_recovery_test: passed");
}
