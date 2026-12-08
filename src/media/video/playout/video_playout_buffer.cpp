/*
 * @Author: Farlink contributors
 * @Date: 2026-11-27
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 */

#include "video_playout_buffer.h"

#include "received_frame.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace minirtc {

namespace {

// Same-binary A/B switch for the jitter estimator. Interactive remote desktop
// defaults to the frame arrival-offset sliding-window percentile estimator
// (kWindow); MINIRTC_PLAYOUT_ESTIMATOR=ewma restores the legacy RFC 3550 EWMA
// path for A/B comparison. Explicitly-constructed Configs bypass this.
VideoPlayoutBuffer::Estimator EstimatorFromEnv() {
  const char* v = std::getenv("MINIRTC_PLAYOUT_ESTIMATOR");
  if (v && std::strcmp(v, "ewma") == 0) {
    return VideoPlayoutBuffer::Estimator::kEwma;
  }
  return VideoPlayoutBuffer::Estimator::kWindow;
}

}  // namespace

VideoPlayoutBuffer::VideoPlayoutBuffer()
    : VideoPlayoutBuffer([] {
        Config c;
        c.estimator = EstimatorFromEnv();
        if (const char* v = std::getenv("MINIRTC_GAP_RESERVE")) {
          c.absorb_recurring_gaps = std::strcmp(v, "0") != 0;
        }
        if (const char* v = std::getenv("MINIRTC_GAP_SLACK_MS")) {
          char* end = nullptr;
          const long parsed = std::strtol(v, &end, 10);
          if (end != v && *end == '\0' && parsed >= 0 && parsed <= 32)
            c.gap_slack_ms = static_cast<int>(parsed);
        }
        if (const char* v = std::getenv("MINIRTC_PLAYOUT_MAX_TARGET_MS")) {
          char* end = nullptr;
          const long parsed = std::strtol(v, &end, 10);
          if (end != v && *end == '\0' && parsed >= 0 && parsed <= 250)
            c.max_target_ms = static_cast<int>(parsed);
        }
        // Tuning overrides for same-binary harness sweeps.
        if (const char* v = std::getenv("MINIRTC_PLAYOUT_WINDOW_K")) {
          c.jitter_k = std::atof(v);
        }
        if (const char* v = std::getenv("MINIRTC_PLAYOUT_WINDOW_PERCENTILE")) {
          c.window_percentile = std::atoi(v);
        }
        return c;
      }()) {}

VideoPlayoutBuffer::VideoPlayoutBuffer(const Config& config)
    : config_(config) {}

void VideoPlayoutBuffer::Reset() {
  queue_.clear();
  anchor_valid_ = false;
  rtp_elapsed_ticks_ = 0;
  last_rtp_ = 0;
  anchor_local_ms_ = 0;
  gap_reserve_ = {};
  drift_window_start_ms_ = 0;
  drift_window_min_offset_ms_ = 0;
  drift_window_valid_ = false;
  smoothed_jitter_ms_ = 0;
  target_delay_ms_ = 0;
  ResetEstimator();
}

void VideoPlayoutBuffer::ResetEstimator() {
  window_head_ = 0;
  window_count_ = 0;
  window_min_offset_ms_ = 0;
  last_frame_ms_ = -1;
  last_decay_ms_ = -1;
  recent_offsets_.fill(0);
  recent_offsets_pos_ = 0;
  recent_offsets_count_ = 0;
  recent_max_offset_ms_ = 0;
}

void VideoPlayoutBuffer::SetSmoothedJitterMs(double jitter_ms) {
  if (jitter_ms < 0) jitter_ms = 0;
  if (jitter_ms == smoothed_jitter_ms_) return;
  smoothed_jitter_ms_ = jitter_ms;
  // In window mode the target is frame-driven (UpdateTargetWindow), but the
  // EWMA still participates in the zero-jitter passthrough gate, which is
  // re-evaluated on the next inserted frame. In EWMA mode the input IS the
  // estimate, so recompute immediately.
  if (config_.estimator == Estimator::kEwma) {
    UpdateTargetEwma();
  }
}

void VideoPlayoutBuffer::SetGapCompensationEnabled(bool enabled) {
  if (enabled) {
    if (GapCompensationEnabled()) return;  // already enabled, keep learning
    gap_compensation_override_ = 1;
    // Detection starts from scratch: outages observed while the reserve was
    // off describe a policy the user just re-enabled, not current evidence.
    ResetGapReserve(false);
    return;
  }

  gap_compensation_override_ = 0;
  // Pull the reserve portion out of held deadlines so queued frames are not
  // stranded until a deadline computed under the old policy. The base jitter
  // component remains, and Pump still drains strictly in decode order because
  // it only ever examines the head. Idempotent when already disabled.
  ResetGapReserve(true);
}

int VideoPlayoutBuffer::DirectPathMaxTargetMs(int max_frame_rate) {
  if (max_frame_rate <= 0) {
    return 16;
  }
  return std::clamp(1000 / max_frame_rate, 6, 16);
}

void VideoPlayoutBuffer::SetMaxTargetDelayMs(int max_target_ms) {
  const int clamped = std::clamp(max_target_ms, 0, 250);
  const int old_max_target_ms = config_.max_target_ms;
  if (clamped == old_max_target_ms) return;

  config_.max_target_ms = clamped;
  if (target_delay_ms_ > clamped) {
    target_delay_ms_ = clamped;
  }

  // Deadlines already in the queue include the target at insertion time. On
  // a tighter cap, remove each frame's historical base-target contribution;
  // using the current global target would retime frames inserted before an
  // estimator change incorrectly. Gap reserve is similarly removed only from
  // the portion recorded on each frame. Relaxing the cap never restores a
  // deadline that was already pulled in.
  const int reserve_reduction =
      gap_reserve_.delay_ms > clamped ? gap_reserve_.delay_ms - clamped : 0;
  if (clamped < old_max_target_ms || reserve_reduction > 0) {
    int64_t previous_deadline = 0;
    bool have_previous = false;
    for (auto& entry : queue_) {
      const int base_reduction =
          std::max(0, entry.base_target_ms - clamped);
      if (base_reduction > 0) {
        entry.playout_time_ms -= base_reduction;
        entry.base_target_ms -= base_reduction;
      }
      if (reserve_reduction > 0) {
        const int delta = std::min(entry.gap_extra_ms, reserve_reduction);
        if (delta > 0) {
          entry.playout_time_ms -= delta;
          entry.gap_extra_ms -= delta;
        }
      }
      // Target/anchor changes can make deadlines non-monotonic. A tightened
      // cap must never let a later decode frame overtake its predecessor.
      if (have_previous && entry.playout_time_ms < previous_deadline) {
        entry.playout_time_ms = previous_deadline;
      }
      previous_deadline = entry.playout_time_ms;
      have_previous = true;
    }
  }
  if (reserve_reduction > 0) {
    gap_reserve_.delay_ms = clamped;
  }
}

void VideoPlayoutBuffer::ResetGapReserve(bool adjust_queued) {
  if (adjust_queued) {
    for (auto& entry : queue_) {
      if (entry.gap_extra_ms > 0) {
        entry.playout_time_ms -= entry.gap_extra_ms;
        entry.gap_extra_ms = 0;
      }
    }
  } else {
    for (auto& entry : queue_) entry.gap_extra_ms = 0;
  }
  gap_reserve_ = {};
  // -1 means the next inserted frame seeds the detection timeline instead of
  // treating the gap since the previous sample as an outage.
  gap_reserve_.last_completion_ms = -1;
}

void VideoPlayoutBuffer::UpdateTargetEwma() {
  // Legacy wave-4 D4 behaviour, kept verbatim for the A/B control arm:
  // negligible jitter means no added delay at all, so the LAN path stays
  // latency-neutral.
  if (smoothed_jitter_ms_ < config_.zero_jitter_threshold_ms) {
    target_delay_ms_ = 0;
    return;
  }
  // The EWMA predates the asymmetric estimator work; the legacy multiplier
  // was 1.5. Config::jitter_k defaults to the window estimator's 1.15, so
  // the legacy arm pins its own constant here rather than inheriting a knob
  // tuned for a different input quantity.
  const double scaled = 1.5 * smoothed_jitter_ms_;
  target_delay_ms_ =
      std::min(config_.max_target_ms, static_cast<int>(scaled + 0.5));
}

int VideoPlayoutBuffer::WindowP95Ms(int64_t now_ms) {
  // Collect the unexpired samples into a fixed stack array. 128 int32s is
  // 512 bytes; nth_element over at most 128 ints costs well under a
  // microsecond, and none of it ever touches the heap.
  std::array<int32_t, kWindowCapacity> values;
  size_t live = 0;
  int32_t min_offset = std::numeric_limits<int32_t>::max();
  for (size_t i = 0; i < window_count_; ++i) {
    const ArrivalSample& s = window_samples_[i];
    if (now_ms - s.time_ms <= config_.window_ms) {
      values[live++] = s.offset_ms;
      min_offset = std::min(min_offset, s.offset_ms);
    }
  }
  window_min_offset_ms_ = live ? min_offset : 0;
  if (static_cast<int>(live) < config_.min_samples) {
    return -1;  // warmup: not enough evidence to trust a percentile
  }
  // Nearest-rank percentile: the smallest value at least P% of samples are
  // <=, with P the configured window percentile (95 by default).
  const int p = std::max(1, std::min(100, config_.window_percentile));
  const size_t rank =
      (static_cast<size_t>(p) * live + 99) / 100 - 1;  // ceil - 1, 0-indexed
  std::nth_element(values.begin(), values.begin() + rank,
                   values.begin() + live);
  return static_cast<int>(values[rank]);
}

void VideoPlayoutBuffer::UpdateTargetOnFrame(int64_t now_ms,
                                             int64_t arrival_offset_ms) {
  if (config_.estimator != Estimator::kWindow) {
    return;  // EWMA mode is driven by SetSmoothedJitterMs instead
  }

  // Idle reset: a pause longer than the configured horizon means the
  // window's samples describe a network state that no longer exists (the
  // anchor itself resets on the same condition via the static-pause path).
  if (last_frame_ms_ >= 0 &&
      now_ms - last_frame_ms_ > config_.estimator_idle_reset_ms) {
    ResetEstimator();
    target_delay_ms_ = 0;
  }
  last_frame_ms_ = now_ms;

  // Push the frame-level arrival offset. Positive means late; the anchor
  // re-baselines on early frames so offsets are never negative here (the
  // rare zero is fine — it carries the information that this frame was not
  // delayed at all). Clamped at int32 range trivially: offsets beyond a
  // second are static pauses that never reach this path.
  const int32_t clamped_offset = static_cast<int32_t>(
      std::max<int64_t>(0, std::min<int64_t>(arrival_offset_ms, 100000)));
  ArrivalSample s;
  s.time_ms = now_ms;
  s.offset_ms = clamped_offset;
  window_samples_[window_head_] = s;
  window_head_ = (window_head_ + 1) % kWindowCapacity;
  if (window_count_ < kWindowCapacity) {
    ++window_count_;
  }

  // Fast-attack signal maintenance. The percentile is the steady-state
  // floor but inherently slow to rise when the window is full of clean
  // samples — a burst must exceed 5% of live samples before p95 moves at
  // all. The attack signal therefore comes from a short 6-frame horizon
  // ring: the maximum positive offset across the horizon, but only when at
  // least two frames in the horizon were significantly late. One isolated
  // outlier — a single pathologically delayed frame in an otherwise clean
  // stream — never corroborates, so it can never inflate the target; a
  // genuine burst corroborates within its second late frame, so protection
  // attacks in two or three frames rather than after a percentile turnover.
  constexpr int32_t kSignificantOffsetMs = 8;
  recent_offsets_[recent_offsets_pos_] = clamped_offset;
  recent_offsets_pos_ = (recent_offsets_pos_ + 1) % kRecentHorizonFrames;
  if (recent_offsets_count_ < kRecentHorizonFrames) {
    ++recent_offsets_count_;
  }
  int32_t horizon_max = 0;
  int late_count = 0;
  for (size_t i = 0; i < recent_offsets_count_; ++i) {
    const int32_t o = recent_offsets_[i];
    if (o > horizon_max) horizon_max = o;
    if (o >= kSignificantOffsetMs) ++late_count;
  }
  recent_max_offset_ms_ = late_count >= 2 ? horizon_max : 0;
  UpdateTargetWindow(now_ms);
}

void VideoPlayoutBuffer::UpdateTargetWindow(int64_t now_ms) {
  const int p95 = WindowP95Ms(now_ms);

  // Zero-jitter passthrough, the LAN regression gate. Both independent
  // measures must agree the network is quiet: the windowed percentile (the
  // frame-level truth) and the RFC 3550 EWMA (the packet-level truth). When
  // the window is in warmup there is no evidence of jitter at all, so the
  // passthrough holds — exactly the right behaviour for a cold-start LAN
  // session.
  const bool ewma_quiet =
      smoothed_jitter_ms_ < config_.zero_jitter_threshold_ms;
  const bool window_quiet = p95 >= 0 &&
      p95 - window_min_offset_ms_ < config_.zero_jitter_threshold_ms;
  if ((p95 < 0 && ewma_quiet) || (window_quiet && ewma_quiet)) {
    target_delay_ms_ = 0;
    last_decay_ms_ = now_ms;
    return;
  }

  // Derive the desired target. Two signals combine:
  //
  //   * the windowed p95 — the steady-state late-tail the buffer must
  //     absorb. Trustworthy but inherently slow to rise: with a window full
  //     of clean samples a burst must exceed 5% of live samples before the
  //     percentile moves at all.
  //   * the recent-frame maximum — the fast attack signal. A burst of heavy
  //     jitter must protect the stream within a few frames, not after a
  //     hundred milliseconds of percentile turnover, so the worst lateness
  //     of the last few frames feeds the desired target immediately. Because
  //     it is a maximum it is outlier-sensitive, which is exactly why it
  //     only ever RAISES the target transiently: the slow decay and the p95
  //     floor pull it back down if the burst does not sustain.
  //
  // During warmup (p95 < 0) there is no trustworthy percentile evidence and
  // the estimator stays silent — no panic buffering of a session's first
  // frames on insufficient evidence.
  int desired = 0;
  if (p95 >= 0) {
    const int spread_ms = std::max(p95, recent_max_offset_ms_) -
                          window_min_offset_ms_;
    desired = std::min(config_.max_target_ms,
                       static_cast<int>(config_.jitter_k * spread_ms + 0.5));
    // Minimum useful protection: a target below 6 ms (~1/3 of a 60 fps frame)
    // cannot smooth presentation cadence yet costs its full value in added
    // latency on every frame, and on high-resolution hardware-encoded direct
    // LAN/tunnel paths normal capture+encode+transport spread alone reaches
    // 7-10 ms (desired 4-5 ms). Snap sub-threshold targets to zero while
    // keeping WAN/Wi-Fi protection (>= 12 ms spread) untouched.
    constexpr int kMinUsefulTargetMs = 6;
    if (desired < kMinUsefulTargetMs) {
      desired = 0;
    }
  }

  constexpr int kMinUsefulTargetMs = 6;
  if (desired > target_delay_ms_) {
    // Fast attack: jitter is rising, protection must arrive within a few
    // frames. A jump beyond attack_jump_ms is a qualitative regime change
    // (congestion onset) and steps immediately; smaller rises converge
    // geometrically at attack_ratio per frame.
    const int gap = desired - target_delay_ms_;
    if (gap >= config_.attack_jump_ms) {
      target_delay_ms_ = desired;
    } else {
      const int step =
          std::max(1, static_cast<int>(gap * config_.attack_ratio));
      target_delay_ms_ += step;
    }
    // Rising protection resets the decay clock so the slow decay can never
    // undo an attack inside the same interval.
    last_decay_ms_ = now_ms;
  } else if (desired < target_delay_ms_) {
    if (desired == 0 && target_delay_ms_ < kMinUsefulTargetMs) {
      // Already inside the sub-threshold deadzone (e.g. a single-frame attack
      // nudge that subsided on the next frame): snap straight to zero instead
      // of parking for a full decay interval.
      target_delay_ms_ = 0;
      last_decay_ms_ = now_ms;
    } else {
      // Slow decay: at most decay_step_ms per decay_interval_ms, so a brief
      // quiet gap — a paused drag, a calm hundred milliseconds — NEVER
      // collapses the buffer the way the fast-decaying EWMA did.
      if (last_decay_ms_ < 0) {
        last_decay_ms_ = now_ms;
      }
      if (now_ms - last_decay_ms_ >= config_.decay_interval_ms) {
        const int64_t intervals =
            (now_ms - last_decay_ms_) / config_.decay_interval_ms;
        const int step =
            static_cast<int>(std::min<int64_t>(intervals, 8)) *
            config_.decay_step_ms;
        target_delay_ms_ = std::max(desired, target_delay_ms_ - step);
        if (desired == 0 && target_delay_ms_ < kMinUsefulTargetMs) {
          target_delay_ms_ = 0;
        }
        last_decay_ms_ = now_ms;
      }
    }
  }
}

void VideoPlayoutBuffer::Insert(uint32_t rtp_timestamp, bool is_keyframe,
                                int64_t completion_local_ms,
                                std::unique_ptr<ReceivedFrame> frame,
                                int64_t now_ms) {
  ++stats_.inserted;
  const int64_t arrival_offset_ms =
      UpdateAnchor(rtp_timestamp, completion_local_ms);
  // Feed the frame-level arrival offset into the sliding-window estimator.
  // In window mode this is what drives target_delay_ms_; the playout time
  // below then picks up the freshly-updated target, so a rising-jitter frame
  // immediately protects the frames landing behind it. (EWMA mode ignores
  // this path entirely — its target is driven by SetSmoothedJitterMs.)
  UpdateTargetOnFrame(now_ms, arrival_offset_ms);

  // The playout instant is the jitter-free expected arrival plus the target
  // delay. Because the anchor tracks the minimum (fastest) arrival envelope,
  // a frame that the network delayed still has an expected_arrival anchored
  // to the fast envelope — so its playout time is NOT pushed back by the
  // jitter, which is exactly the de-jittering behaviour required.
  const int64_t expected_arrival_ms = anchor_local_ms_ + RtpElapsedMs();
  const int target_delay_ms = TargetDelayMs();
  const int64_t playout_time_ms = expected_arrival_ms + target_delay_ms;

  QueuedFrame entry;
  entry.is_keyframe = is_keyframe;
  entry.playout_time_ms = playout_time_ms;
  entry.base_target_ms = target_delay_ms_;
  // The switch controls only the reserve ABOVE the base jitter target. Store
  // exactly how much of this deadline came from that extra so disabling can
  // remove it without touching the jitter-derived hold.
  entry.gap_extra_ms = std::max(0, gap_reserve_.delay_ms - target_delay_ms_);
  entry.frame = std::move(frame);

  // Assembly already delivers frames in decode order. A lower jitter target
  // or a shifted anchor can give a newer frame an earlier deadline; it must
  // still wait for its queued decode parents rather than overtaking them.
  queue_.push_back(std::move(entry));

  // Re-evaluate superseded deltas on every insert: when a newer keyframe lands
  // behind leading deltas they become useless regardless of whether anything
  // has been released yet, and dropping them promptly keeps the backlog (and
  // its latency) from being inflated by frames that will never be shown.
  DiscardSupersededDeltas();
}

void VideoPlayoutBuffer::ObserveDeliveryInterval(int32_t source_ticks,
                                                 int64_t completion_ms) {
  auto& reserve = gap_reserve_;
  if (reserve.last_completion_ms < 0) {
    // Fresh detection (or a runtime re-enable/reset): seed the timeline
    // without treating the previous sample's age as a delivery outage.
    reserve.last_completion_ms = completion_ms;
    return;
  }
  if (completion_ms <= reserve.last_completion_ms) return;
  constexpr int kTicksPerMs = kRtpClockHz / 1000;
  const int source_ms = (source_ticks + kTicksPerMs / 2) / kTicksPerMs;
  const int64_t excess_ms = completion_ms - reserve.last_completion_ms - source_ms;
  reserve.last_completion_ms = completion_ms;
  constexpr int kHoldMs = 1500;
  if (reserve.last_gap_ms >= 0 && completion_ms - reserve.last_gap_ms > kHoldMs) {
    reserve.goal_ms = 0;
    reserve.last_gap_ms = -1;
  }
  // Only count separate interruptions in an active (at least 24 fps) stream.
  // Several late frames released by a single repair count as one event.
  if (source_ms > 0 && source_ms <= 42 && excess_ms >= 48 &&
      (reserve.last_gap_ms < 0 || completion_ms - reserve.last_gap_ms >= 160)) {
    const int observed = static_cast<int>(std::clamp<int64_t>(
        excess_ms + 4 - config_.gap_slack_ms, 0, config_.max_target_ms));
    if (reserve.last_gap_ms >= 0) {
      // Let a large outlier age out even if smaller outages keep recurring.
      reserve.goal_ms = std::max(reserve.last_excess_ms, observed);
    }
    reserve.last_excess_ms = observed;
    reserve.last_gap_ms = completion_ms;
  }
  // Shift deadlines by a fraction of a frame to build or drain the reserve
  // without producing a new pause or dumping queued frames in a burst.
  const int step = std::clamp(source_ms / 4, 1, 4);
  reserve.delay_ms += std::clamp(reserve.goal_ms - reserve.delay_ms, -step, step);
}

int64_t VideoPlayoutBuffer::UpdateAnchor(uint32_t rtp,
                                         int64_t completion_local_ms) {
  if (!anchor_valid_) {
    rtp_elapsed_ticks_ = 0;
    last_rtp_ = rtp;
    anchor_local_ms_ = completion_local_ms;
    gap_reserve_.last_completion_ms = completion_local_ms;
    anchor_valid_ = true;
    drift_window_valid_ = false;
    return 0;
  }

  // Compare adjacent frames, not the age of the minimum-arrival anchor.
  // Continuous motion must not rebase to an arbitrary arrival every second.
  const int32_t delta_ticks = static_cast<int32_t>(rtp - last_rtp_);
  last_rtp_ = rtp;
  if (delta_ticks < 0 || delta_ticks > kStaticPauseThresholdTicks) {
    rtp_elapsed_ticks_ = 0;
    anchor_local_ms_ = completion_local_ms;
    // A new playout timeline invalidates the learned reserve; do not leave
    // queued frames waiting out a stale reserve that no longer exists.
    ResetGapReserve(true);
    gap_reserve_.last_completion_ms = completion_local_ms;
    drift_window_valid_ = false;
    ++stats_.anchor_resets;
    return 0;
  }

  if (GapCompensationEnabled()) {
    ObserveDeliveryInterval(delta_ticks, completion_local_ms);
  }
  rtp_elapsed_ticks_ += delta_ticks;
  const int64_t expected_arrival_ms = anchor_local_ms_ + RtpElapsedMs();
  const int64_t arrival_offset_ms = completion_local_ms - expected_arrival_ms;

  if (arrival_offset_ms < 0) {
    // This frame beat the anchor: the network can deliver faster than the
    // current baseline assumes. Pull the anchor DOWN immediately to the new
    // minimum envelope. This is the fast lower-envelope tracking that keeps
    // expected_arrival honest — without it the anchor would sit above the true
    // fastest path and every frame would look artificially late.
    //
    // Restart the unwrapped clock at the earliest observed arrival.
    rtp_elapsed_ticks_ = 0;
    anchor_local_ms_ = completion_local_ms;
    ++stats_.anchor_pull_downs;
    drift_window_valid_ = false;
    return 0;
  }

  // Positive offset: the frame arrived late. This may be jitter (transient) or
  // genuine drift / an RTT step-up (persistent). Track the minimum offset over
  // the sliding window; only the persistent component may move the anchor up,
  // and even then only smoothly.
  const int64_t now = completion_local_ms;
  if (!drift_window_valid_ || now - drift_window_start_ms_ >= kDriftWindowMs) {
    // Close the previous window: if even the tightest frame of the window was
    // consistently late by a large sustained margin, this is a real RTT
    // step-up — rebase. Otherwise nudge up by at most the smooth step.
    if (drift_window_valid_ && drift_window_min_offset_ms_ > 0) {
      if (drift_window_min_offset_ms_ > kRebaseThresholdMs) {
        // Sustained large positive offset: rebase the anchor up by the
        // sustained amount (the minimum offset is the most conservative —
        // i.e. smallest — estimate of the persistent component).
        anchor_local_ms_ += drift_window_min_offset_ms_;
        ++stats_.anchor_resets;
      } else {
        // Gentle drift: nudge up smoothly, clamped so a single window cannot
        // jump the baseline.
        anchor_local_ms_ += std::min(drift_window_min_offset_ms_,
                                     kMaxAnchorStepUpMs);
      }
    }
    drift_window_start_ms_ = now;
    drift_window_min_offset_ms_ = arrival_offset_ms;
    drift_window_valid_ = true;
  } else {
    drift_window_min_offset_ms_ =
        std::min(drift_window_min_offset_ms_, arrival_offset_ms);
  }

  return arrival_offset_ms;
}

VideoPlayoutBuffer::QueuedFrame* VideoPlayoutBuffer::HeadDue(int64_t now_ms) {
  if (queue_.empty()) return nullptr;
  QueuedFrame& head = queue_.front();
  if (now_ms >= head.playout_time_ms) {
    return &head;
  }
  // Frames spanning the learned outage are intentional protection. Beyond
  // that time span (or the hard count bound), drain in decode order.
  constexpr size_t kMaxProtectedFrames = 32;
  if (queue_.size() > kAccelerateBacklogDepth &&
      (gap_reserve_.delay_ms == 0 || queue_.size() > kMaxProtectedFrames ||
       queue_.back().playout_time_ms - head.playout_time_ms > gap_reserve_.delay_ms)) {
    ++stats_.released_accelerated;
    return &head;
  }
  return nullptr;
}

void VideoPlayoutBuffer::DiscardSupersededDeltas() {
  // If a complete newer keyframe is queued behind leading delta frames, those
  // deltas are decode parents for a chain the consumer no longer needs — the
  // keyframe restarts the chain cleanly. Dropping them is safe (it does not
  // orphan anything that is itself retained). A keyframe is never dropped, and
  // deltas are dropped only when such a newer keyframe exists.
  if (queue_.size() < 2) return;

  // Find the first keyframe in the queue.
  size_t key_index = queue_.size();
  for (size_t i = 0; i < queue_.size(); ++i) {
    if (queue_[i].is_keyframe) {
      key_index = i;
      break;
    }
  }
  if (key_index == 0 || key_index == queue_.size()) return;  // nothing to drop

  // Every delta before key_index is superseded. Drop them.
  for (size_t i = 0; i < key_index; ++i) {
    if (!queue_.front().is_keyframe) {
      ++stats_.dropped_superseded_delta;
      queue_.pop_front();
    } else {
      break;
    }
  }
}

size_t VideoPlayoutBuffer::DiscardLeadingDeltas() {
  size_t dropped = 0;
  while (!queue_.empty() && !queue_.front().is_keyframe) {
    ++stats_.dropped_superseded_delta;
    queue_.pop_front();
    ++dropped;
  }
  return dropped;
}

int64_t VideoPlayoutBuffer::MsUntilNextPlayout(int64_t now_ms) const {
  if (queue_.empty()) return -1;
  const int64_t deadline = queue_.front().playout_time_ms;
  const int64_t delta = deadline - now_ms;
  return delta < 0 ? 0 : delta;
}

}  // namespace minirtc
