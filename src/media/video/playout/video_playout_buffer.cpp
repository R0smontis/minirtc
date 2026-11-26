/*
 * @Author: Farlink contributors
 * @Date: 2026-11-27
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 */

#include "video_playout_buffer.h"

#include "received_frame.h"
#include <algorithm>

namespace minirtc {

VideoPlayoutBuffer::VideoPlayoutBuffer() : VideoPlayoutBuffer(Config{}) {}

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
}

void VideoPlayoutBuffer::SetSmoothedJitterMs(double jitter_ms) {
  if (jitter_ms < 0) jitter_ms = 0;
  if (jitter_ms == smoothed_jitter_ms_) return;
  smoothed_jitter_ms_ = jitter_ms;
  UpdateTargetDelay();
}

void VideoPlayoutBuffer::UpdateTargetDelay() {
  // Zero-jitter passthrough: negligible jitter means no added delay at all, so
  // the LAN path stays latency-neutral.
  if (smoothed_jitter_ms_ < config_.zero_jitter_threshold_ms) {
    target_delay_ms_ = 0;
    return;
  }
  const double scaled = config_.jitter_k * smoothed_jitter_ms_;
  target_delay_ms_ =
      std::min(config_.max_target_ms, static_cast<int>(scaled + 0.5));
}

void VideoPlayoutBuffer::Insert(uint32_t rtp_timestamp, bool is_keyframe,
                                int64_t completion_local_ms,
                                std::unique_ptr<ReceivedFrame> frame,
                                int64_t now_ms) {
  ++stats_.inserted;
  UpdateAnchor(rtp_timestamp, completion_local_ms);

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

void VideoPlayoutBuffer::UpdateAnchor(uint32_t rtp,
                                      int64_t completion_local_ms) {
  if (!anchor_valid_) {
    anchor_rtp_ = rtp;
    anchor_local_ms_ = completion_local_ms;
    anchor_valid_ = true;
    drift_window_valid_ = false;
    return;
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
    return;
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
    return;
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
