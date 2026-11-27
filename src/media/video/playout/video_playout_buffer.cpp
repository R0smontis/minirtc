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

namespace minirtc {

namespace {

// Same-binary A/B switch for the jitter estimator. The wave-4D harness A/B
// measured end-to-end PARITY — not a net win — for the windowed estimator
// on the real codec path (wan/D4_V2_WINDOW_AB.md), so the default remains
// the legacy RFC 3550 EWMA target exactly as shipped in wave-4 D4, and the
// sliding-window percentile estimator is strictly opt-in:
// MINIRTC_PLAYOUT_ESTIMATOR=window selects it, any other value (or unset)
// keeps the legacy default. Explicitly-constructed Configs bypass this
// entirely — the unit tests pin their estimator explicitly either way.
VideoPlayoutBuffer::Estimator EstimatorFromEnv() {
  const char* v = std::getenv("MINIRTC_PLAYOUT_ESTIMATOR");
  if (v && std::strcmp(v, "window") == 0) {
    return VideoPlayoutBuffer::Estimator::kWindow;
  }
  return VideoPlayoutBuffer::Estimator::kEwma;
}

}  // namespace

VideoPlayoutBuffer::VideoPlayoutBuffer()
    : VideoPlayoutBuffer([] {
        Config c;
        c.estimator = EstimatorFromEnv();
        // Tuning overrides for same-binary harness sweeps. These exist so the
        // wave-4D estimator constants can be measured against reality without
        // a rebuild per data point; production runs leave them unset.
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
  anchor_rtp_ = 0;
  anchor_local_ms_ = 0;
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
  window_live_count_ = 0;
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
  for (size_t i = 0; i < window_count_; ++i) {
    const ArrivalSample& s = window_samples_[i];
    if (now_ms - s.time_ms <= config_.window_ms) {
      values[live++] = s.offset_ms;
    }
  }
  window_live_count_ = static_cast<int>(live);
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
  const bool window_quiet =
      p95 >= 0 && p95 < config_.zero_jitter_threshold_ms;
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
    const int floor_ms = std::max(p95, recent_max_offset_ms_);
    desired = std::min(config_.max_target_ms,
                       static_cast<int>(config_.jitter_k * floor_ms + 0.5));
    // Minimum useful protection: a target below 4 ms cannot smooth anything
    // at video frame cadences (a quarter of a 60 fps frame period) yet costs
    // its full value in added latency on every frame. Sub-threshold jitter
    // is presentation-invisible, so the honest target is exactly zero —
    // this is what keeps marginal Wi-Fi noise from silently taxing a
    // LAN-quality path the zero-jitter gate was designed to protect.
    if (desired < 4) {
      desired = 0;
    }
  }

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
      last_decay_ms_ = now_ms;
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
  const int64_t expected_arrival_ms =
      anchor_local_ms_ + RtpDeltaMs(rtp_timestamp, anchor_rtp_);
  const int64_t playout_time_ms = expected_arrival_ms + target_delay_ms_;

  QueuedFrame entry;
  entry.rtp_timestamp = rtp_timestamp;
  entry.is_keyframe = is_keyframe;
  entry.playout_time_ms = playout_time_ms;
  entry.frame = std::move(frame);

  // Frames complete in RTP order from the assembly layer, so appending keeps
  // the queue ordered. A frame that completes out of order (a late keyframe
  // landing after deltas) is inserted by playout time to preserve release
  // order; the common case is a pure append.
  if (queue_.empty() ||
      queue_.back().playout_time_ms <= entry.playout_time_ms) {
    queue_.push_back(std::move(entry));
  } else {
    auto it = queue_.end();
    while (it != queue_.begin() &&
           std::prev(it)->playout_time_ms > entry.playout_time_ms) {
      --it;
    }
    queue_.insert(it, std::move(entry));
  }

  // A frame that is already late when it completes must not wait longer —
  // holding it would only add latency on top of the jitter already suffered.
  // Pump() releases it on the caller's next invocation; nothing more is needed
  // here because ReleaseHead accounts it as on-time/late by deadline.
  //
  // Re-evaluate superseded deltas on every insert: when a newer keyframe lands
  // behind leading deltas they become useless regardless of whether anything
  // has been released yet, and dropping them promptly keeps the backlog (and
  // its latency) from being inflated by frames that will never be shown.
  DiscardSupersededDeltas();
}

int64_t VideoPlayoutBuffer::UpdateAnchor(uint32_t rtp,
                                         int64_t completion_local_ms) {
  if (!anchor_valid_) {
    anchor_rtp_ = rtp;
    anchor_local_ms_ = completion_local_ms;
    anchor_valid_ = true;
    drift_window_valid_ = false;
    return 0;
  }

  const int64_t rtp_gap_ms = RtpDeltaMs(rtp, anchor_rtp_);

  // Static pause / discontinuity: the RTP clock advanced far more than the
  // local elapsed time implies the source stopped (a window drag pause, a
  // scene freeze, or a stream restart). The old baseline is meaningless —
  // re-anchor on the resuming frame.
  if (rtp_gap_ms > kStaticPauseThresholdMs) {
    anchor_rtp_ = rtp;
    anchor_local_ms_ = completion_local_ms;
    drift_window_valid_ = false;
    ++stats_.anchor_resets;
    return 0;
  }

  const int64_t expected_arrival_ms = anchor_local_ms_ + rtp_gap_ms;
  const int64_t arrival_offset_ms = completion_local_ms - expected_arrival_ms;

  if (arrival_offset_ms < 0) {
    // This frame beat the anchor: the network can deliver faster than the
    // current baseline assumes. Pull the anchor DOWN immediately to the new
    // minimum envelope. This is the fast lower-envelope tracking that keeps
    // expected_arrival honest — without it the anchor would sit above the true
    // fastest path and every frame would look artificially late.
    //
    // Move the anchor forward in RTP space to this frame and pin its local
    // time to completion, i.e. re-baseline so this frame's offset becomes 0.
    anchor_rtp_ = rtp;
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
  // Backlog acceleration. In steady state the buffer holds at most one or two
  // frames — one being de-jittered while the next assembles. A deeper backlog
  // means frames are arriving (completing) faster than the target-delayed
  // schedule drains them, which happens after a burst or stall, or when the
  // target is miscalibrated high. Latency then dominates jitter protection:
  // every extra frame queued is another frame-period of added end-to-end
  // delay. Decoding faster is always safe — a frame decoded early merely waits
  // in the decoder's input — so under a deep backlog the head is released
  // ahead of its deadline, shrinking the effective target toward zero until
  // the backlog drains. The threshold is deliberately small: a shallow backlog
  // of one or two frames is normal de-jittering, not a backlog, and must NOT
  // be accelerated or the cushion collapses. The P-frame dependency rule is
  // preserved because acceleration only moves release earlier in time, never
  // reorders or drops a decode parent: frames are stored and released in RTP
  // order head-first, so the head is always the earliest frame and releasing
  // it can never orphan a later frame's chain.
  if (queue_.size() > kAccelerateBacklogDepth) {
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

int64_t VideoPlayoutBuffer::MsUntilNextPlayout(int64_t now_ms) const {
  if (queue_.empty()) return -1;
  const int64_t deadline = queue_.front().playout_time_ms;
  const int64_t delta = deadline - now_ms;
  return delta < 0 ? 0 : delta;
}

}  // namespace minirtc
