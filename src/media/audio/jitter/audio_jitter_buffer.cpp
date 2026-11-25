/*
 * @Author: Farlink contributors
 * @Date: 2026-11-25
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 */

#include "audio_jitter_buffer.h"

#include <limits>

namespace minirtc {

AudioJitterBuffer::AudioJitterBuffer()
    : frame_samples_(config_.sample_rate / 100),
      target_ms_(config_.base_target_ms) {}

AudioJitterBuffer::AudioJitterBuffer(const Config& config)
    : config_(config),
      frame_samples_(config.sample_rate / 100),  // 10 ms grid
      target_ms_(config.base_target_ms) {}

void AudioJitterBuffer::Reset() {
  for (auto& slot : slots_) {
    slot.present = false;
    slot.reordered = false;
    slot.tardy = false;
  }
  started_ = false;
  playout_sequence_ = 0;
  max_sequence_inserted_ = 0;
  have_max_sequence_ = false;
  playout_deadline_ms_ = 0;
  plc_run_ = 0;
  target_ms_ = config_.base_target_ms;
  pending_grow_frames_ = 0;
  pending_shrink_frames_ = 0;
  late_in_window_ = 0;
  frames_in_window_ = 0;
  last_grow_ms_ = 0;
  min_slack_in_window_ms = -1;
  slack_window_count_ = 0;
  pending_converge_frames_ = 0;
  // Stats are cumulative across resets; they describe the stream lifetime.
}

bool AudioJitterBuffer::Insert(uint16_t sequence, const uint8_t* payload,
                               size_t payload_size, int64_t now_ms) {
  if (!payload || payload_size == 0 ||
      payload_size > static_cast<size_t>(std::numeric_limits<opus_int32>::max())) {
    return false;
  }
  ++stats_.received;

  const int frame_samples = opus_packet_get_nb_samples(
      payload, static_cast<opus_int32>(payload_size), config_.sample_rate);
  if (frame_samples <= 0) return false;

  if (!started_) {
    // Anchor the stream on the first packet (or the first after a re-anchor):
    // it becomes the next frame due, one target delay from now.
    started_ = true;
    playout_sequence_ = sequence;
    max_sequence_inserted_ = sequence;
    have_max_sequence_ = true;
    playout_deadline_ms_ = now_ms + target_ms_;
    plc_run_ = 0;
    Slot& slot = slots_[sequence % kCapacity];
    slot.payload.assign(payload, payload + payload_size);
    slot.sequence = sequence;
    slot.samples = frame_samples;
    slot.present = true;
    slot.reordered = false;
    slot.tardy = false;  // anchoring packet defines the schedule itself
    return true;
  }

  // Duplicate detection uses the highest sequence number ever inserted rather
  // than the playout head, so reordered duplicates are caught even before
  // their first copy is emitted.
  const int32_t behind_max =
      have_max_sequence_ ? SeqDiff(sequence, max_sequence_inserted_) : 0;
  if (behind_max <= 0) {
    // Not newer than anything seen before. It is only useful if it fills a
    // still-empty slot ahead of the playout head (a reordered or recovered
    // packet); otherwise it is a duplicate or too late.
    const int32_t ahead = SeqDiff(sequence, playout_sequence_);
    if (ahead < 0) {
      ++stats_.dropped_too_late;
      return false;
    }
    Slot& slot = slots_[sequence % kCapacity];
    if (slot.present && slot.sequence == sequence) {
      ++stats_.duplicates;
      return false;
    }
    // Empty slot ahead of the head: a packet arriving out of order for a
    // position that has not been emitted yet. Welcome it below.
  } else {
    max_sequence_inserted_ = sequence;
  }

  const int32_t ahead = SeqDiff(sequence, playout_sequence_);
  if (ahead < 0) {
    ++stats_.dropped_too_late;
    return false;
  }

  // Beyond the ring capacity the packet cannot be held; dropping it is the
  // correct response to a pathological forward jump (the intervening slots
  // will conceal on schedule).
  if (static_cast<size_t>(ahead) >= kCapacity) {
    ++stats_.dropped_too_late;
    return false;
  }

  Slot& slot = slots_[sequence % kCapacity];
  if (slot.present && slot.sequence == sequence) {
    ++stats_.duplicates;
    return false;
  }

  // Slot recycling: a stale entry from a previous generation (a wraparound
  // away) is simply overwritten.
  slot.payload.assign(payload, payload + payload_size);
  slot.sequence = sequence;
  slot.samples = frame_samples;
  slot.present = true;
  slot.reordered = behind_max < 0;
  // Tardiness accounting for adaptation: the deadline of this position is
  // the running schedule (playout head deadline advanced by `ahead` frames).
  // A packet arriving after its position's deadline would have been
  // concealed without reorder repair — it is the operational definition of
  // jitter the current target failed to absorb, even though reorder repair
  // still plays it in place. Counted exactly like a concealment below.
  const int64_t position_deadline_ms =
      playout_deadline_ms_ + frame_ms_ * ahead;
  slot.tardy = now_ms > position_deadline_ms;

  // Arrival-slack convergence tracking. slack is how long this packet will
  // wait in the buffer before its position is due. If the schedule is loose
  // (a late anchoring packet shifted every deadline forward), even the
  // tightest packet of a window waits longer than the target needs — the
  // signal that the schedule can be pulled forward without starving anyone.
  // Tracked over a min-filtered window and consumed by MaybeConverge().
  const int64_t slack_ms = position_deadline_ms - now_ms;
  if (min_slack_in_window_ms < 0 || slack_ms < min_slack_in_window_ms) {
    min_slack_in_window_ms = slack_ms;
  }
  ++slack_window_count_;
  MaybeConverge(now_ms);

  return true;
}

}  // namespace minirtc
