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

#include <algorithm>
#include <array>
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
//   expected_arrival_ms(rtp) = anchor_local_ms + elapsed_rtp_ms
//     — the local completion time on a jitter-free path. The clock adds
//     adjacent RTP deltas before converting ticks to milliseconds, preserving
//     fractional frames and the timeline through 32-bit timestamp wraps.
//   arrival_offset_ms = completion_local_ms - expected_arrival_ms(rtp)
//     — positive when this frame arrived late, negative when early.
//
// The anchor tracks the MINIMUM arrival envelope (the fastest the network can
// deliver): when a frame completes with a negative offset it beat the current
// anchor, so the anchor is pulled down immediately to re-baseline on the
// earliest observed arrival. Over a sliding window the anchor is nudged back
// up smoothly only to follow genuine clock drift or a step-up in RTT, never
// in response to a single jittered packet. A long RTP gap between adjacent
// frames re-anchors on the resuming frame; anchor age alone does not.
//
// Each frame's playout instant is then:
//
//   playout_time_ms(rtp) = expected_arrival_ms(rtp) + target_delay_ms
//
// where target_delay_ms is derived from the jitter estimator. A frame whose
// playout time has already passed when it completes is released immediately
// (it is already late; holding it longer only adds latency).
//
// Jitter estimation — the wave-4D frame arrival-offset sliding window.
//
// The legacy path fed the RFC 3550 interarrival jitter EWMA (a packet-level
// statistic kept for receiver reports) into the target. Measured honestly in
// wan/D4_PLAYOUT_AB.md, that estimator has two failure modes: it decays so
// fast that a brief quiet window collapses the target to zero — re-exposing
// the very next burst — and it oscillates frame-to-frame because packet-level
// interarrival noise is only loosely coupled to the frame-level lateness the
// buffer actually has to absorb. The wave-4D sliding-window estimator
// therefore tracks the exact quantity the scheduler cares about: each
// completing frame's arrival_offset_ms, which UpdateAnchor already computes
// as a byproduct of anchor maintenance. Positive offsets (late frames) are
// pushed into a fixed-size ring covering the last window_ms; the observed
// jitter is the live p95 minus the minimum. A constant change in path delay
// contributes no spread. The target then applies asymmetric
// smoothing — fast attack (jitter spikes raise the target within a few
// frames) and slow decay (the target steps down by at most decay_step_ms
// per decay_interval_ms once jitter subsides).
//
// Estimator selection — measured, not speculative. The wave-4D end-to-end
// A/B on the real codec path (wan/D4_V2_WINDOW_AB.md) measured cadence
// PARITY between the two estimators at equal mean target, with the windowed
// estimator costing +3-6 ms more median latency — the honest price of its
// never-collapse stability. Parity is not a net win, so the DEFAULT remains
// the legacy EWMA and the window estimator is strictly opt-in:
// MINIRTC_PLAYOUT_ESTIMATOR=window selects it in the exact same binary, any
// other value (or unset) keeps the legacy default.
//
// Zero-jitter passthrough. When the observed jitter is negligible (< 2 ms) —
// in window mode, BOTH the windowed spread and the RFC 3550 EWMA — the target
// delay converges to exactly zero and frames release on completion with no
// added latency: the LAN path is measurably unaffected.
//
// Single-threaded contract, matching AudioJitterBuffer and the existing video
// receive threading: Insert(), Pump() and the accessors all run on the owning
// receiver's process thread. Time is injected as a plain millisecond argument
// so the buffer carries no wall-clock coupling and the tests are
// deterministic. The steady-state path performs no allocation: frames are
// owned by the caller's unique_ptr and moved straight through.
class VideoPlayoutBuffer {
 public:
  // Jitter estimator the target delay derives from. kWindow is the frame
  // arrival-offset sliding-window percentile estimator described at the top
  // of this file — immune to multi-packet pacing spread and the default for
  // interactive remote desktop. kEwma is the legacy RFC 3550 EWMA path,
  // selectable via MINIRTC_PLAYOUT_ESTIMATOR=ewma for A/B comparison.
  enum class Estimator { kWindow, kEwma };

  struct Config {
    Estimator estimator = Estimator::kWindow;
    bool absorb_recurring_gaps = true;
    // Amount of a recurring interruption which may remain visible instead
    // of delaying every input response by the full outage duration.
    int gap_slack_ms = 16;
    // Multiplier applied to the observed jitter estimate (ms) to obtain the
    // target delay. The window estimator's observed quantity — the frame
    // completion arrival offset — is inherently max-biased: a frame completes
    // when its LAST packet arrives, so the offset measures the maximum of the
    // per-packet jitter draws, not the per-packet jitter itself (measured in
    // the wave-4D harness: p95 of offsets runs ~2-3x the presentation jitter
    // the buffer actually needs to absorb). 0.5 corrects that statistical
    // inflation empirically: at +-20ms WAN jitter it converges to the same
    // ~14ms mean target the tuned EWMA arm held, with the same cadence
    // benefit, while never collapsing across quiet gaps. See
    // wan/D4_V2_WINDOW_AB.md for the measurement.
    double jitter_k = 0.5;
    // Hard cap on the target delay. Interactive remote desktop cannot afford
    // unbounded buffering; beyond this the buffer prefers accelerated release
    // over additional latency.
    int max_target_ms = 120;
    // Below this observed jitter (ms) the target is exactly zero — the
    // zero-jitter passthrough that keeps the LAN path latency-neutral. In
    // window mode BOTH the windowed spread and the RFC 3550 EWMA must sit below
    // it, so a single jittered frame can never silently defeat the LAN gate
    // nor can a quiet EWMA window defeat genuine frame-level jitter.
    double zero_jitter_threshold_ms = 2.0;
    // Sliding window over which frame arrival offsets are kept (ms).
    int window_ms = 2000;
    // Percentile of the windowed arrival offsets taken as the observed
    // jitter. 95 is the WebRTC-style upper tail; lower values cheapen the
    // estimate at the cost of tail coverage — measured in the wave-4D sweep.
    int window_percentile = 95;
    // Minimum frame samples inside the window before the percentile estimate
    // is trusted; below this the estimator is in warmup and reports zero
    // observed jitter.
    int min_samples = 8;
    // Fast attack: when the observed jitter jumps up, the target rises by at
    // most this fraction of the step per frame. Large jumps still converge
    // within a few frames (50% per frame: 2 frames to 75%, 4 to 94%), while
    // a single outlier can never slam the target to cap in one step.
    double attack_ratio = 0.5;
    // Absolute jump (ms) that bypasses gradual attack entirely: a spike this
    // large is a qualitative regime change (congestion onset), so the target
    // steps straight to the new desired value in one frame.
    int attack_jump_ms = 25;
    // Slow decay: once the observed jitter subsides the target steps down by
    // at most this many ms per decay interval, so a brief quiet gap NEVER
    // collapses the buffer — draining 30ms of protection takes seconds, not
    // one quiet frame.
    int decay_step_ms = 3;
    int decay_interval_ms = 200;
    // After this long with no frame completions the estimator state resets:
    // the window's samples describe a network state that no longer exists.
    int estimator_idle_reset_ms = 2000;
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

  // Offer one completed frame in assembly (RTP/decode) order. is_keyframe
  // marks an independently decodable frame. completion_local_ms and now_ms
  // are in the same local monotonic clock domain.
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

  // Runtime switch for the EXTRA recurring-gap reserve only. The base jitter
  // target (SetSmoothedJitterMs / UpdateTargetOnFrame) and the backlog
  // recovery policy are untouched. Disabling immediately drops the learned
  // reserve and pulls the reserve portion out of every queued deadline, so
  // held frames drain in decode order without waiting for a reconnect.
  // Enabling starts detection from a clean slate instead of trusting stale
  // outage samples from before the switch. The default follows
  // Config::absorb_recurring_gaps until this is called.
  // Called on the same thread as Insert/Pump.
  void SetGapCompensationEnabled(bool enabled);
  bool GapCompensationEnabled() const {
    return gap_compensation_override_ < 0
               ? config_.absorb_recurring_gaps
               : gap_compensation_override_ != 0;
  }

  // Tighten or relax the upper bound on target playout delay at runtime
  // (e.g. tight cap on direct P2P/LAN vs full headroom on TURN relay).
  // Called on the same thread as Insert/Pump.
  void SetMaxTargetDelayMs(int max_target_ms);
  int MaxTargetDelayMs() const { return config_.max_target_ms; }
  // Frame-rate-scaled upper bound for interactive direct P2P/LAN paths:
  // one frame interval clamped to [6, 16] ms (16 ms at <=60 fps, 8 ms at
  // 120 fps, 6 ms at 144 fps) so high-fps links never buffer multiple frames
  // while retaining single-frame protection on noisy direct Wi-Fi.
  static int DirectPathMaxTargetMs(int max_frame_rate);

  // Soft pressure skips conversion, not decoding. Never hide a keyframe or
  // the final picture, and keep providing output during sustained overload.
  static bool SkipLatePresentation(int fps, int64_t queued_ms, bool keyframe,
                                   bool next_complete, bool previous_skipped) {
    return next_complete && !keyframe && !previous_skipped &&
           queued_ms > 2 * DirectPathMaxTargetMs(fps);
  }

  // Last resort only: after a broken chain, wait for an independent picture.
  // Unclassified routes and TURN retain their original repair budget.
  static int AdmissionBudgetMs(int fps, bool direct, bool starting = false,
                               bool draining = false) {
    // This bounds the age of already assembled pictures under decode pressure.
    // No prefill: available pictures continue to go straight to the decoder.
    if (starting && direct && fps >= 90) return 160;
    // A decoder still advancing through references can catch up sooner
    // than an IDR round trip. Never extend a stalled decoder's deadline.
    if (draining && direct && fps >= 90) return 96;
    return direct ? std::max(64, 6 * DirectPathMaxTargetMs(fps)) : 200;
  }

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
  int TargetDelayMs() const {
    return std::max(target_delay_ms_, gap_reserve_.delay_ms);
  }

  bool Active() const { return anchor_valid_; }

  const Stats& GetStats() const { return stats_; }

  void Reset();
  // Discard leading delta frames up to the first queued keyframe (used when a
  // downstream backlog purge broke the delta reference chain).
  size_t DiscardLeadingDeltas();

 private:
  struct QueuedFrame {
    bool is_keyframe = false;
    int64_t playout_time_ms = 0;
    // Base jitter target still represented by this queued deadline. It is
    // captured per frame because the estimator may change before a runtime
    // cap is tightened.
    int base_target_ms = 0;
    // Portion of playout_time_ms contributed by the extra recurring-gap
    // reserve at insertion. Disabling compensation subtracts exactly this
    // many milliseconds so the base jitter deadline is preserved.
    int gap_extra_ms = 0;
    std::unique_ptr<ReceivedFrame> frame;
  };

  // 90 kHz RTP clock.
  static constexpr int kRtpClockHz = 90000;
  // A gap longer than one second starts a new playout timeline.
  static constexpr int kStaticPauseThresholdTicks = kRtpClockHz;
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

  int64_t RtpElapsedMs() const {
    return rtp_elapsed_ticks_ / (kRtpClockHz / 1000);
  }

  // A recurring pause in delivery while the sender keeps capturing requires
  // enough queued video to cover the missing time. A single pause or a
  // source that stopped producing frames must not increase steady latency.
  void ObserveDeliveryInterval(int32_t source_ticks, int64_t completion_ms);
  // Wipe the learned recurring-gap reserve and its detection history. With
  // adjust_queued, also pull the per-frame reserve contribution out of held
  // deadlines (used when compensating is disabled or the timeline resets);
  // without it, only the bookkeeping is cleared (used when re-enabling from a
  // disabled state, where no queued deadline can carry the reserve).
  void ResetGapReserve(bool adjust_queued);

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

  // Estimator input/output, evaluated once per inserted frame after the
  // anchor update: positive arrival offsets are pushed into the sliding
  // window and the target delay is recomputed from the percentile.
  void UpdateTargetOnFrame(int64_t now_ms, int64_t arrival_offset_ms);
  // EWMA-mode target recomputation (legacy path, driven by
  // SetSmoothedJitterMs).
  void UpdateTargetEwma();
  // Window-mode target recomputation from the current window contents:
  // prunes expired samples, computes the p95 arrival offset, applies the
  // zero-jitter gate and the asymmetric attack/decay smoothing.
  void UpdateTargetWindow(int64_t now_ms);
  // p95 (nearest-rank) of the positive arrival offsets currently inside the
  // sliding window, in milliseconds. -1 when the window holds fewer than
  // config_.min_samples unexpired samples (warmup: estimator silent).
  int WindowP95Ms(int64_t now_ms);
  // Drop every window sample; target smoothing restarts. Used on idle reset
  // and Reset().
  void ResetEstimator();

  // Anchor maintenance on each insertion. completion_local_ms is the frame's
  // local completion time; rtp its RTP timestamp. Returns the frame-level
  // arrival offset (completion minus jitter-free expected arrival) in ms:
  // positive when the network delivered this frame later than the fast
  // envelope, 0 when the frame set or re-based the envelope itself.
  int64_t UpdateAnchor(uint32_t rtp, int64_t completion_local_ms);

  Config config_;
  Stats stats_;

  // Frames in RTP-timestamp order (the receive path completes them in order;
  // reordering is resolved upstream in the assembly layer).
  std::deque<QueuedFrame> queue_;

  // RTP-anchored minimum-arrival baseline.
  bool anchor_valid_ = false;
  int64_t rtp_elapsed_ticks_ = 0;
  uint32_t last_rtp_ = 0;
  int64_t anchor_local_ms_ = 0;
  struct {
    int64_t last_completion_ms = -1;
    int64_t last_gap_ms = -1;
    int last_excess_ms = 0;
    int goal_ms = 0;
    int delay_ms = 0;
  } gap_reserve_;
  // -1 follows Config::absorb_recurring_gaps; 0/1 are the runtime switch.
  // Owned by the process thread like the rest of the buffer.
  int gap_compensation_override_ = -1;
  // Sliding-window tracking for smooth upward drift.
  int64_t drift_window_start_ms_ = 0;
  int64_t drift_window_min_offset_ms_ = 0;
  bool drift_window_valid_ = false;

  // Smoothed interarrival jitter in milliseconds (input). In EWMA mode it is
  // the estimator itself; in window mode it only participates in the
  // zero-jitter passthrough gate, so a genuinely quiet network in both
  // measures is what earns target zero.
  double smoothed_jitter_ms_ = 0;
  int target_delay_ms_ = 0;

  // Frame arrival-offset sliding-window estimator state. Fixed-size ring of
  // (completion time, positive arrival offset) samples — no heap allocation,
  // ever. kWindowCapacity covers a 2000 ms window at up to 64 fps with
  // margin; at higher frame rates the oldest samples are overwritten, which
  // is exactly the desired sliding behaviour.
  static constexpr size_t kWindowCapacity = 128;
  struct ArrivalSample {
    int64_t time_ms = 0;
    int32_t offset_ms = 0;
  };
  std::array<ArrivalSample, kWindowCapacity> window_samples_{};
  size_t window_head_ = 0;   // next write position
  size_t window_count_ = 0;  // valid entries, <= kWindowCapacity
  // Last frame completion time, for idle detection: a pause longer than
  // config_.estimator_idle_reset_ms invalidates the window because the
  // network state it describes no longer exists.
  int64_t last_frame_ms_ = -1;
  // Last time the slow-decay step was applied, so decay is rate-limited
  // rather than per-frame.
  int64_t last_decay_ms_ = -1;
  // Minimum live offset: a steady path delay must not count as jitter.
  int32_t window_min_offset_ms_ = 0;
  // Fast-attack horizon: the last few frames' positive arrival offsets in a
  // tiny fixed ring. The percentile is the steady-state floor but inherently
  // slow to rise when the window is full of clean samples; this horizon is
  // what lets a genuine burst raise the target within two or three frames.
  // recent_max_offset_ms_ is the horizon maximum, but only when at least two
  // horizon frames were significantly late — an isolated outlier never
  // corroborates and therefore never inflates the target.
  static constexpr size_t kRecentHorizonFrames = 6;
  std::array<int32_t, kRecentHorizonFrames> recent_offsets_{};
  size_t recent_offsets_pos_ = 0;
  size_t recent_offsets_count_ = 0;
  int recent_max_offset_ms_ = 0;
};

}  // namespace minirtc

#endif
