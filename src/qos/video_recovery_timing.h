/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-04
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_RECOVERY_TIMING_H_
#define _VIDEO_RECOVERY_TIMING_H_

#include <algorithm>
#include <cstdint>
#include <cstdlib>

namespace minirtc {
namespace video_recovery {

constexpr int64_t kDecodeOutputTimeoutMs = 2000;

// `successful_nack_count` is the number of successful NACK transmissions for
// one missing packet.  Once an RTT sample exists, keep the early recovery
// attempts close together: a 1x/1x/2x schedule gives a lossy TURN path four
// transmission opportunities before the frame recovery deadline.  Capping at
// 2x RTT keeps the later duplicate-request rate bounded.
constexpr int NackRetryRttMultiplier(bool has_rtt_sample,
                                     int successful_nack_count) {
  if (successful_nack_count <= 0) {
    return 1;
  }
  if (has_rtt_sample) {
    return successful_nack_count <= 2 ? 1 : 2;
  }

  // Before a Karn-safe RTT sample exists, preserve the conservative bootstrap
  // behavior based on the 100 ms default RTT.
  const int backoff_shift = std::min(successful_nack_count, 3);
  return 1 << backoff_shift;
}

constexpr int64_t SoftFrameRecoveryDeadlineMs(int64_t rtt_ms) {
  return std::clamp<int64_t>(2 * rtt_ms + 30, 100, 500);
}

constexpr int64_t SoftFirConfirmationDelayMs(int64_t rtt_ms) {
  // A soft deadline is an early warning, not proof that recovery has failed.
  // Leave enough time for the next aggressive NACK/RTX exchange to complete
  // before requesting a large key frame.  Bound the delay so low-RTT paths do
  // not emit FIR for a packet that was already in flight, while high-RTT paths
  // still retain useful time before the hard deadline.
  return std::clamp<int64_t>(rtt_ms, 75, 150);
}

constexpr int64_t HardFrameRecoveryDeadlineMs(int64_t rtt_ms) {
  // The measured-RTT retry schedule sends at approximately 0x, 1x, 2x and 4x
  // RTT.  Reserve one more RTT plus processing margin for the final RTX to
  // return before abandoning the frame.  The previous 4x+80 deadline could
  // expire before that last recovery response arrived.
  return std::clamp<int64_t>(5 * rtt_ms + 80, 350, 1000);
}

// Hard floor on the keyframe-request (FIR) cadence, independent of the
// RTT-scaled retry interval and of which trigger path asked. Every
// successful FIR produces a full IDR (100-400 KB at 4K); on a congested
// path — exactly the condition that generates repeated soft/hard recovery
// escalations — unthrottled requests turn recovery traffic into a
// self-reinforcing keyframe flood. 550 ms bounds injection at ~1.8 IDR/s
// per stream while staying well inside one hard-deadline window even at
// the minimum 350 ms hard deadline plus one retry.
// MINIRTC_FIR_MIN_INTERVAL_MS overrides the floor (100..5000).
inline int64_t MinKeyFrameRequestIntervalMs() {
  static const int64_t floor_ms = [] {
    if (const char* v = std::getenv("MINIRTC_FIR_MIN_INTERVAL_MS")) {
      const long parsed = std::atol(v);
      if (parsed >= 100 && parsed <= 5000)
        return static_cast<int64_t>(parsed);
    }
    return int64_t{550};
  }();
  return floor_ms;
}

// Pure throttle decision, unit-testable without a receiver. Inputs:
//   now_ms                  current time
//   last_success_ms         time of the last SUCCESSFUL FIR send, 0 if none
//   next_scheduled_ms       the RTT-scaled/send-failure cooldown deadline
//   bypass                  the failed-keyframe early-retry bypass is requested
// Returns whether the request may be sent now. The failed-keyframe bypass is
// itself bounded at half the floor: it exists to recover quickly from a
// corrupted keyframe, not to exempt the stream from the storm throttle.
inline bool MaySendKeyFrameRequest(int64_t now_ms, int64_t last_success_ms,
                                   int64_t next_scheduled_ms, bool bypass) {
  const int64_t floor_ms = MinKeyFrameRequestIntervalMs();
  if (bypass && last_success_ms > 0 &&
      now_ms - last_success_ms >= floor_ms / 2) {
    return true;
  }
  const int64_t earliest =
      last_success_ms > 0
          ? std::max(next_scheduled_ms, last_success_ms + floor_ms)
          : next_scheduled_ms;
  return now_ms >= earliest;
}

// Whether the failed-keyframe bypass is even eligible timing-wise; the
// caller still applies its generation/floor freshness checks.
inline bool FailedKeyFrameBypassTimingOpen(int64_t now_ms,
                                           int64_t last_success_ms) {
  return last_success_ms > 0 &&
         now_ms - last_success_ms >= MinKeyFrameRequestIntervalMs() / 2;
}

}  // namespace video_recovery
}  // namespace minirtc

#endif
