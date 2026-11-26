/*
 * @Author: Farlink contributors
 * @Date: 2026-11-27
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 *
 * RTP-anchored adaptive video playout (jitter) buffer for the receive path.
 */

#ifndef _VIDEO_PLAYOUT_BUFFER_H_
#define _VIDEO_PLAYOUT_BUFFER_H_

#include <cstdint>
#include <deque>
#include <memory>

namespace minirtc {

class ReceivedFrame;

// Adaptive playout buffer for received video.
//
// Why this exists. The video receive path historically delivered every
// completed frame to the decoder the instant its last packet arrived. On a
// jittery WAN that couples the displayed cadence directly to the network's
// arrival noise: a frame whose packets were delayed is decoded late, the next
// frame that arrived early is decoded immediately after, and the consumer sees
// the jitter as frozen-and-bursting video rather than as smooth motion. The
// audio path already solves the identical problem with AudioJitterBuffer; this
// is the video analogue, adapted to video's three structural differences:
//
//   1. Frames are not on a fixed grid. Video frames carry a 90 kHz RTP
//      timestamp; the presentation interval is whatever the encoder produced
//      (nominally the capture interval, but not contractually constant). The
//      buffer therefore cannot advance a playout sequence number the way the
//      audio buffer does — it schedules each frame individually.
//
//   2. Frames have decode dependencies. A delta (P) frame is meaningless
//      without the chain it references. Unlike the audio buffer — which can
//      drop a head position freely because every frame is independently
//      decodable — this buffer NEVER silently discards a delta frame that a
//      later delta still needs. Latency recovery under backlog is achieved by
//      accelerating release (shrinking the effective target toward zero), and
//      delta frames are only discarded when a complete newer keyframe is
//      already queued behind them, because decoding ahead of the playout
//      instant is always safe whereas dropping a decode parent is not.
//
//   3. Latency budget is tighter and the cost model is different. Video decode
//      is the expensive step; the buffer re-times only the *delivery* of
//      already-complete frames so that decode latency overlaps the wait, and
//      the existing kMaxDecodeBacklog=2 admission control absorbs decode-time
//      jitter downstream.
//
// Scheduling model — the corrected RTP-anchored minimum-arrival formula.
//
// A naive playout buffer schedules frame f at completion_time(f) + target.
// That is wrong: it double-counts jitter. A frame that arrived LATE (large
// completion time) gets pushed even later, so jitter is amplified into the
// displayed cadence instead of absorbed. The correct model anchors on the
// arrival timeline and asks "when would this frame have been presented if the
// network had zero jitter?":
//
//   anchor: a (rtp_timestamp, local_ms) pair pinned at a frame's completion.
//   expected_arrival_ms(rtp) = anchor_local_ms + RtpDeltaMs(rtp, anchor_rtp)
//     — the local time this frame *should* have completed, had the stream
//     arrived with no jitter. RtpDeltaMs converts the 90 kHz RTP timestamp
//     difference to milliseconds with 32-bit wrap safety.
//   arrival_offset_ms = completion_local_ms - expected_arrival_ms(rtp)
//     — positive when this frame arrived late, negative when early.
//
// The anchor tracks the MINIMUM arrival envelope (the fastest the network can
// deliver): when a frame completes with a negative offset it beat the current
// anchor, so the anchor is pulled down immediately to re-baseline on the
// earliest observed arrival. Over a sliding window the anchor is nudged back
// up smoothly only to follow genuine clock drift or a step-up in RTT, never
// in response to a single jittered packet. On a static pause (the source
// stops producing frames, so the RTP clock stops advancing relative to local
// time) or a discontinuity, the anchor resets to the resuming frame.
//
// Each frame's playout instant is then:
//
//   playout_time_ms(rtp) = expected_arrival_ms(rtp) + target_delay_ms
//
// where target_delay_ms is derived from the smoothed RFC 3550 jitter estimate.
// A frame whose playout time has already passed when it completes is released
// immediately (it is already late; holding it longer only adds latency).
//
// Zero-jitter passthrough. When the smoothed jitter is negligible (< 2 ms) the
// target delay converges to exactly zero and frames release on completion with
// no added latency — the LAN path is measurably unaffected.
//
// Single-threaded contract, matching AudioJitterBuffer and the existing video
// receive threading: Insert(), Pump() and the accessors all run on the owning
// receiver's process thread. Time is injected as a plain millisecond argument
// so the buffer carries no wall-clock coupling and the tests are
// deterministic. The steady-state path performs no allocation: frames are
// owned by the caller's unique_ptr and moved straight through.
class VideoPlayoutBuffer {
 public:
  struct Config {
    // Multiplier applied to the smoothed one-way jitter estimate (ms) to
    // obtain the target delay. 1.5 covers the large majority of jittered
    // arrivals without over-buffering the clean tail.
    double jitter_k = 1.5;
    // Hard cap on the target delay. Interactive remote desktop cannot afford
    // unbounded buffering; beyond this the buffer prefers accelerated release
    // over additional latency.
    int max_target_ms = 120;
    // Below this smoothed jitter (ms) the target is exactly zero — the
    // zero-jitter passthrough that keeps the LAN path latency-neutral.
    double zero_jitter_threshold_ms = 2.0;
  };

  struct Stats {
    uint64_t inserted = 0;
    // Frames released because their playout deadline arrived on schedule.
    uint64_t released_on_time = 0;
    // Frames released immediately on insertion because they were already late.
    uint64_t released_late = 0;
    // Frames released early because backlog forced accelerated drain.
    uint64_t released_accelerated = 0;
    // Delta frames discarded because a complete newer keyframe was queued.
    uint64_t dropped_superseded_delta = 0;
    // Anchor re-baselinings on a faster observed arrival.
    uint64_t anchor_pull_downs = 0;
    // Anchor resets on static pause / discontinuity.
    uint64_t anchor_resets = 0;
  };

 public:
  VideoPlayoutBuffer();
  explicit VideoPlayoutBuffer(const Config& config);
  ~VideoPlayoutBuffer() = default;
  VideoPlayoutBuffer(const VideoPlayoutBuffer&) = delete;
  VideoPlayoutBuffer& operator=(const VideoPlayoutBuffer&) = delete;

  // Offer one completed frame. rtp_timestamp is the frame's 90 kHz RTP
  // timestamp; is_keyframe marks an independently decodable frame;
  // completion_local_ms is the local monotonic time the frame finished
  // assembling. now_ms is the injected current time in the same clock domain.
  //
  // The frame is either queued for scheduled release or — when already late —
  // returned immediately through the out-parameter-free path: the caller
  // invokes Pump() right after Insert(), which emits anything due. Ownership
  // of the frame is always taken.
  void Insert(uint32_t rtp_timestamp, bool is_keyframe,
              int64_t completion_local_ms,
              std::unique_ptr<ReceivedFrame> frame, int64_t now_ms);

  // Update the smoothed jitter estimate used to derive the target delay.
  // jitter_ms is the RFC 3550 interarrival jitter converted to milliseconds.
  // Called on the same thread; cheap.
  void SetSmoothedJitterMs(double jitter_ms);

  // Emit every frame whose playout instant has passed (plus whatever the
  // backlog-acceleration policy releases), in RTP order. on_frame receives
  // ownership of each released frame. Returns true if at least one frame was
  // emitted.
  template <typename F>
  bool Pump(int64_t now_ms, F&& on_frame) {
    bool emitted = false;
    for (;;) {
      QueuedFrame* head = HeadDue(now_ms);
      if (!head) break;
      ReleaseHead(now_ms, std::forward<F>(on_frame));
      emitted = true;
    }
    return emitted;
  }

  // Milliseconds from now_ms until the next scheduled playout instant, or -1
  // when the buffer is empty (no wakeup should be scheduled). The owning
  // thread uses this to time its next Process() wakeup so release happens
  // within ~1-2 ms of the deadline rather than at the fixed process period.
  int64_t MsUntilNextPlayout(int64_t now_ms) const;

  // Number of frames currently held. Test observability / stats.
  size_t BufferedCount() const { return queue_.size(); }

  // Current target delay derived from the smoothed jitter. Exposed for the
  // video_target_delay_ms network stat and for tests.
  int TargetDelayMs() const { return target_delay_ms_; }

  bool Active() const { return anchor_valid_; }

  const Stats& GetStats() const { return stats_; }

  void Reset();

 private:
  struct QueuedFrame {
    uint32_t rtp_timestamp = 0;
    bool is_keyframe = false;
    int64_t playout_time_ms = 0;
    std::unique_ptr<ReceivedFrame> frame;
  };

  // 90 kHz RTP clock.
  static constexpr int kRtpClockHz = 90000;
  // RTP-timestamp gap (ms) beyond which the stream is treated as statically
  // paused or discontinuous and the anchor resets on the next frame.
  static constexpr int kStaticPauseThresholdMs = 1000;
  // Sliding window over which the minimum arrival offset is tracked before
  // the anchor is allowed to drift back up.
  static constexpr int64_t kDriftWindowMs = 2000;
  // Maximum upward anchor nudge per update, so drift tracking is smooth and
  // never reacts to a single packet.
  static constexpr int64_t kMaxAnchorStepUpMs = 2;
  // Sustained positive offset beyond which the anchor is rebased outright
  // rather than nudged (a genuine RTT step-up, not jitter).
  static constexpr int64_t kRebaseThresholdMs = 200;
  // Backlog depth beyond which the head frame is released ahead of its
  // deadline. A shallow backlog of one or two frames is normal de-jittering;
  // deeper means the schedule is falling behind and latency dominates. See
  // HeadDue. 3 frames at 60 fps is ~50 ms of backed-up latency.
  static constexpr size_t kAccelerateBacklogDepth = 3;

  // Signed difference of two RTP timestamps (b - a) in milliseconds, correct
  // across 32-bit wrap. Positive when b is later than a.
  static int64_t RtpDeltaMs(uint32_t b, uint32_t a) {
    // uint32 subtraction wraps naturally; reinterpreting as int32 yields the
    // signed delta in the range [-2^31, 2^31), which is correct for any gap
    // under ~6.6 hours at 90 kHz.
    const int32_t delta_ticks = static_cast<int32_t>(b - a);
    return static_cast<int64_t>(delta_ticks) * 1000 / kRtpClockHz;
  }

  // The head frame if its playout instant has arrived (or it must be released
  // now under the acceleration policy), else nullptr.
  QueuedFrame* HeadDue(int64_t now_ms);

  template <typename F>
  void ReleaseHead(int64_t now_ms, F&& on_frame) {
    QueuedFrame head = std::move(queue_.front());
    queue_.pop_front();
    if (now_ms >= head.playout_time_ms) {
      ++stats_.released_on_time;
    }
    on_frame(std::move(head.frame));
    // After removing the head, discard any stale delta chain that a complete
    // newer keyframe renders undecodable-or-useless.
    DiscardSupersededDeltas();
  }

  // Drop leading delta frames that are only useful as decode parents for a
  // chain that a queued newer keyframe already obviates. Never drops the only
  // decodable path: a keyframe is never discarded here, and deltas are only
  // dropped when a complete newer keyframe sits behind them.
  void DiscardSupersededDeltas();

  // Recompute target_delay_ms_ from the current smoothed jitter.
  void UpdateTargetDelay();

  // Anchor maintenance on each insertion. completion_local_ms is the frame's
  // local completion time; rtp its RTP timestamp.
  void UpdateAnchor(uint32_t rtp, int64_t completion_local_ms);

  Config config_;
  Stats stats_;

  // Frames in RTP-timestamp order (the receive path completes them in order;
  // reordering is resolved upstream in the assembly layer).
  std::deque<QueuedFrame> queue_;

  // RTP-anchored minimum-arrival baseline.
  bool anchor_valid_ = false;
  uint32_t anchor_rtp_ = 0;
  int64_t anchor_local_ms_ = 0;
  // Sliding-window tracking for smooth upward drift.
  int64_t drift_window_start_ms_ = 0;
  int64_t drift_window_min_offset_ms_ = 0;
  bool drift_window_valid_ = false;

  // Smoothed interarrival jitter in milliseconds (input) and the derived
  // target delay.
  double smoothed_jitter_ms_ = 0;
  int target_delay_ms_ = 0;
};

}  // namespace minirtc

#endif
