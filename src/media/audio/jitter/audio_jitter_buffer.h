/*
 * @Author: Farlink contributors
 * @Date: 2026-11-25
 * Copyright (c) 2026 by Farlink contributors, All Rights Reserved.
 * SPDX-License-Identifier: LGPL-3.0-only
 *
 * Bounded frame-level Opus jitter buffer for the audio receive path.
 */

#ifndef _AUDIO_JITTER_BUFFER_H_
#define _AUDIO_JITTER_BUFFER_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "opus/opus.h"

namespace minirtc {

// Frame-level jitter buffer for Opus audio.
//
// Latency budget rationale: interactive remote-desktop audio must track the
// video, which is delivered essentially without buffering on LAN. Previously
// the receiver decoded every packet the instant it arrived, so network jitter
// either produced gaps (late/reordered packets) or bunched output (bursts),
// and a stall was followed by an unbounded catch-up burst glued on top of
// whatever the playback device had already queued. This buffer instead adds a
// small, bounded and self-limiting delay:
//
//   base target   30 ms - absorbs reordering/late packets of typical jitter.
//   hard ceiling  60 ms - the target may adapt up to this under persistent
//                         jitter, never beyond; any backlog above it is
//                         drained by dropping whole frame positions at the
//                         playout head, so latency can never accumulate
//                         unboundedly after a stall.
//
// Frame-grid coherence: every frame occupies exactly one 10 ms grid position,
// so the target delay only ever changes in whole frame steps. Growing the
// target delays the schedule by one frame (the position is concealed once,
// its packet preserved for the next slot, so downstream never sees a hole
// beyond that single concealment). Shrinking the target drops exactly one
// head frame without emitting it — the only mechanism that truly reduces
// latency, since emitting earlier without dropping would merely move the
// delay into the playback device's queue.
//
// Reordering is repaired whenever the delayed packet arrives before its slot
// falls due; the effective reorder horizon is bounded in practice by the
// target delay. A single lost packet is preferentially recovered through
// Opus in-band FEC using the following packet when that packet carries LBRR;
// longer loss runs fall back to Opus PLC, and after 4 consecutive concealed
// frames the stream re-anchors on the next arriving packet instead of
// playing stale audio late.
//
// Single-threaded contract, matching the existing audio receive threading:
// Insert()/Pump()/Reset() all run on the owner's thread (in production, the
// libnice receive callback thread). Time is injected as a plain millisecond
// argument, keeping the buffer free of wall-clock coupling and the tests
// deterministic. The steady-state path performs no allocation: packet bytes
// land in a fixed ring of slots whose payload vectors are recycled.
class AudioJitterBuffer {
 public:
  struct Config {
    int sample_rate = 48000;     // RTP clock / decoder rate, Hz
    int base_target_ms = 30;     // startup/floor target delay
    int target_ceiling_ms = 60;  // hard cap for total added buffering
  };

  enum class FrameKind {
    kNormal,     // arrived in time for its slot
    kReordered,  // arrived after a higher sequence number, but in time
    kFec,        // single loss recovered via in-band FEC of the next packet
    kPlc,        // packet missing; decoder performs concealment
  };

  struct Frame {
    FrameKind kind = FrameKind::kNormal;
    // Valid only during the Pump() callback. For kFec this is the *next*
    // packet's payload and must be decoded with fec=1; for kPlc it is null.
    const uint8_t* payload = nullptr;
    size_t payload_size = 0;
    int samples = 0;  // samples per channel the decoder must produce
    // Grid position this frame is emitted for. For normal/reordered frames
    // these are the packet's own header values; for kFec/kPlc they are the
    // missing position's, extrapolated from the stream anchor at frame-grid
    // spacing (480 ticks per 10 ms at 48 kHz). Consumers that key their
    // decode pipeline on sequence/timestamp observe an uninterrupted cadence.
    uint16_t sequence = 0;
    uint32_t timestamp = 0;
  };

  struct Stats {
    uint64_t received = 0;
    uint64_t duplicates = 0;
    uint64_t dropped_too_late = 0;
    uint64_t dropped_drain = 0;
    uint64_t dropped_shrink = 0;
    uint64_t emitted_normal = 0;
    uint64_t emitted_reordered = 0;
    uint64_t emitted_fec = 0;
    uint64_t emitted_plc = 0;
    uint64_t grow_events = 0;
    uint64_t shrink_events = 0;
  };

 public:
  AudioJitterBuffer();
  explicit AudioJitterBuffer(const Config& config);
  ~AudioJitterBuffer() = default;
  AudioJitterBuffer(const AudioJitterBuffer&) = delete;
  AudioJitterBuffer& operator=(const AudioJitterBuffer&) = delete;

  // Feed one received packet; payload bytes are copied into internal storage.
  // Returns false for duplicates or packets too late to ever be played.
  bool Insert(uint16_t sequence, uint32_t timestamp, const uint8_t* payload,
              size_t payload_size, int64_t now_ms);

  // Emit every frame whose playout deadline has passed, in playout order.
  // Called once per incoming packet and once per scheduled timer wakeup.
  template <typename F>
  void Pump(int64_t now_ms, F&& on_frame) {
    // If emission has fallen far behind real time (long pump gap, network
    // stall, or a burst arrival), the committed schedule is meaningless:
    // every queued packet is already late. Re-anchor the stream onto the
    // newest available packet instead of grinding through concealment and
    // then draining the backlog position by position.
    if (started_ && now_ms - playout_deadline_ms_ >= kReanchorBehindMs) {
      ReanchorToLatest(now_ms);
    }
    while (started_ && now_ms >= playout_deadline_ms_) {
      EmitOne(now_ms, on_frame);
    }
  }

  // True once the first packet established the stream. While false,
  // DeadlineMs() has no meaning and no wakeup should be scheduled.
  bool Active() const { return started_; }

  // Next playback deadline in the same clock domain as Insert/Pump.
  int64_t DeadlineMs() const { return playout_deadline_ms_; }

  int TargetDelayMs() const { return target_ms_; }
  const Stats& GetStats() const { return stats_; }
  void Reset();

 private:
  struct Slot {
    std::vector<uint8_t> payload;
    uint16_t sequence = 0;
    uint32_t timestamp = 0;
    int samples = 0;  // per channel, parsed once at insert time
    bool present = false;
    bool reordered = false;
    // True when the packet arrived after this position's playout deadline:
    // it will still be emitted in place (reorder repair) but represents
    // jitter the current target could not absorb. Adaptation counts these
    // exactly like concealments — the operational definition of tardy.
    bool tardy = false;
  };

  static constexpr size_t kCapacity = 24;  // ring slots, recycled in place
  static constexpr int kMaxPlcRun = 4;  // concealed frames before re-anchor
  // Emission may lag real time by at most this much before the stream
  // re-anchors: twice the ceiling bounds the worst-case audible hole while
  // still guaranteeing latency recovery after any stall or burst.
  static constexpr int kReanchorBehindMs = 120;
  static constexpr int kAdaptWindow = 64;     // emitted frames per window
  static constexpr int kAdaptGrowLate = 6;    // grow when >= this many tardy
  static constexpr int kAdaptShrinkLate = 1;  // shrink when <= this many tardy
  static constexpr int kAdaptGrowCooldownMs = 500;

  // Emit exactly one frame for the current head position, applying at most
  // one pending target-adaptation step. Adaptation is frame-grid coherent:
  //
  //   shrink (applied first) - drop the head frame without emission: latency
  //     falls by exactly one frame. The emission for this position then
  //     proceeds as normal for the *new* head inside the same pump cycle.
  //   grow - conceal the current head position WITHOUT consuming its packet:
  //     the packet shifts one slot later on the schedule, downstream sees
  //     exactly one concealment frame, latency rises by exactly one frame.
  template <typename F>
  void EmitOne(int64_t now_ms, F& on_frame) {
    bool head_tardy = false;
    // --- shrink step: drop exactly one head frame before emitting ---
    if (pending_shrink_frames_ > 0) {
      --pending_shrink_frames_;
      Slot& head = slots_[playout_sequence_ % kCapacity];
      if (head.present && head.sequence == playout_sequence_) {
        head.present = false;
      }
      ++stats_.dropped_shrink;
      ++stats_.shrink_events;
      // Skipped positions never reach the deadline schedule: sequence moves
      // on, the schedule stays — exactly one frame of latency is removed.
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
    }

    Slot& head = slots_[playout_sequence_ % kCapacity];
    const bool head_valid =
        head.present && head.sequence == playout_sequence_;

    // --- grow step: conceal this position without consuming the packet ---
    const bool grow_conceal = pending_grow_frames_ > 0;
    if (grow_conceal) {
      --pending_grow_frames_;
      ++stats_.grow_events;
    }

    Frame frame;
    frame.sequence = playout_sequence_;
    frame.timestamp = emission_timestamp_;

    if (head_valid && !grow_conceal) {
      frame.kind =
          head.reordered ? FrameKind::kReordered : FrameKind::kNormal;
      frame.payload = head.payload.data();
      frame.payload_size = head.payload.size();
      frame.samples = head.samples;
      frame.timestamp = head.timestamp;
      // Re-sync the extrapolation anchor on every real packet so sender
      // timestamp jumps cannot accumulate error.
      emission_timestamp_ = head.timestamp + rtp_ticks_per_frame_;
      if (head.reordered) {
        ++stats_.emitted_reordered;
      } else {
        ++stats_.emitted_normal;
      }
      head_tardy = head.tardy;
      head.present = false;
      head.reordered = false;
      head.tardy = false;
      plc_run_ = 0;
    } else {
      // Concealment: either a genuinely missing packet, or a grow step
      // deliberately skipping the packet's consumption. In-band FEC applies
      // only to genuine single loss — for a grow step the decoder would
      // consume FEC state that belongs to a different position, so PLC is
      // correct there.
      emission_timestamp_ += rtp_ticks_per_frame_;
      const uint16_t next_seq = uint16_t(playout_sequence_ + 1);
      Slot& next = slots_[next_seq % kCapacity];
      const bool fec_available =
          !grow_conceal && next.present && next.sequence == next_seq &&
          !next.payload.empty() &&
          opus_packet_has_lbrr(
              next.payload.data(),
              static_cast<opus_int32>(next.payload.size())) == 1;
      if (fec_available) {
        frame.kind = FrameKind::kFec;
        frame.payload = next.payload.data();
        frame.payload_size = next.payload.size();
        frame.samples = frame_samples_;
        ++stats_.emitted_fec;
      } else {
        frame.kind = FrameKind::kPlc;
        frame.payload = nullptr;
        frame.payload_size = 0;
        frame.samples = frame_samples_;
        ++stats_.emitted_plc;
      }
      plc_run_ = plc_run_ + 1;
      // A grow concealment leaves the head packet in place: do not clear it.
      if (!grow_conceal) {
        head.present = false;
        head.reordered = false;
      }
    }

    // A frame counts as on-time only if it is a normal in-order emission of
    // a packet that arrived before its position's deadline. Reordered frames
    // and concealments represent jitter the target failed to absorb — those
    // are exactly what adaptation must react to.
    const bool on_time = frame.kind == FrameKind::kNormal && !head_tardy;
    AdaptTarget(on_time, now_ms);

    AdvanceOnePosition();

    // After a long outage (loss burst or sender pause) everything still
    // queued is stale. Concealing a short run is fine; beyond it, drop the
    // backlog and re-anchor on the next fresh packet rather than playing
    // seconds-old audio seconds late.
    if (plc_run_ >= kMaxPlcRun) {
      DrainAll();
      started_ = false;
      plc_run_ = 0;
    } else {
      DrainBacklog();
    }

    on_frame(frame);
  }

  // Advance the playout grid by exactly one position. The deadline schedule
  // is not advanced for positions skipped without emission (shrink drops,
  // drain drops): the next frame is due at the time the skipped one would
  // have been, which is exactly the compaction that reduces latency.
  void AdvanceOnePosition() {
    playout_sequence_ = uint16_t(playout_sequence_ + 1);
    playout_deadline_ms_ += frame_ms_;
  }

  // Frames of real media currently held at or ahead of the playout head.
  int BufferedFrames() const {
    int frames = 0;
    for (size_t i = 0; i < kCapacity; ++i) {
      const uint16_t seq = uint16_t(playout_sequence_ + i);
      const Slot& s = slots_[seq % kCapacity];
      if (s.present && s.sequence == seq) ++frames;
    }
    return frames;
  }

  // Enforce the hard latency ceiling. Excess backlog is drained by dropping
  // whole frame positions at the playout head: positions skipped this way
  // are never emitted, so the running deadline schedule compacts by one slot
  // per drop — the next real frame is due at the time the skipped one would
  // have been. That compaction is what actually reduces latency; dropping
  // mid-queue frames instead would only convert them into future
  // concealments without pulling any audio forward in time.
  void DrainBacklog() {
    while (BufferedFrames() * frame_ms_ > config_.target_ceiling_ms) {
      Slot& head = slots_[playout_sequence_ % kCapacity];
      if (head.present && head.sequence == playout_sequence_) {
        head.present = false;
      }
      ++stats_.dropped_drain;
      // Skipping without emission: the sequence advances but the deadline
      // schedule does not move forward for this position, so every later
      // frame is effectively due one frame period earlier. That compaction
      // is what actually reduces latency.
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
    }
  }

  void DrainAll() {
    for (auto& slot : slots_) {
      if (slot.present) {
        slot.present = false;
        ++stats_.dropped_drain;
      }
    }
  }

  // Abandon the current stream position and restart playout from the newest
  // buffered packet, one target delay from now. Everything older is dropped.
  // Used when the emission schedule has fallen unrecoverably behind real
  // time; without it, latency would persist long after the network recovers.
  void ReanchorToLatest(int64_t now_ms) {
    int newest_ahead = -1;
    for (size_t i = 0; i < kCapacity; ++i) {
      const uint16_t seq = uint16_t(playout_sequence_ + i);
      const Slot& s = slots_[seq % kCapacity];
      if (s.present && s.sequence == seq) newest_ahead = static_cast<int>(i);
    }
    if (newest_ahead < 0) {
      // Nothing queued at all: the stream goes idle and re-anchors on the
      // next arriving packet through the normal !started_ path.
      started_ = false;
      plc_run_ = 0;
      return;
    }

    const uint16_t newest_seq = uint16_t(playout_sequence_ + newest_ahead);
    for (size_t i = 0; i < kCapacity; ++i) {
      const uint16_t seq = uint16_t(playout_sequence_ + i);
      if (seq == newest_seq) break;
      Slot& s = slots_[seq % kCapacity];
      if (s.present && s.sequence == seq) {
        s.present = false;
        ++stats_.dropped_drain;
      }
    }
    // Restart the grid on the newest packet: the positions in between are
    // abandoned as one continuous hole rather than trickled out as stale
    // audio or a long PLC run. Its emission timestamp re-anchors on the
    // packet's own RTP timestamp, keeping the downstream cadence continuous
    // from the sender's point of view.
    Slot& newest = slots_[newest_seq % kCapacity];
    playout_sequence_ = newest_seq;
    emission_timestamp_ = newest.timestamp;
    playout_deadline_ms_ = now_ms + target_ms_;
    plc_run_ = 0;
  }

  // Target adaptation over windows of kAdaptWindow emitted frames. The
  // target is tracked in whole-frame units internally: enough tardy frames
  // (concealed or late) mean the network jitter exceeds the buffer, so the
  // target grows one frame step at a time, rate-limited to avoid oscillation;
  // sustained clean windows shrink it back towards the floor. The steps are
  // not applied here but queued as pending_grow/shrink_frames_ and consumed
  // one per emission boundary — see EmitOne for why this is the only
  // grid-coherent way to change the effective delay.
  void AdaptTarget(bool on_time, int64_t now_ms) {
    ++frames_in_window_;
    if (!on_time) ++late_in_window_;
    if (frames_in_window_ < kAdaptWindow) return;

    const int ceiling_frames = config_.target_ceiling_ms / frame_ms_;
    const int base_frames = config_.base_target_ms / frame_ms_;

    if (late_in_window_ >= kAdaptGrowLate &&
        target_ms_ + frame_ms_ <= ceiling_frames * frame_ms_ &&
        now_ms - last_grow_ms_ >= kAdaptGrowCooldownMs) {
      target_ms_ += frame_ms_;
      ++pending_grow_frames_;
      last_grow_ms_ = now_ms;
    } else if (late_in_window_ <= kAdaptShrinkLate &&
               target_ms_ - frame_ms_ >= base_frames * frame_ms_) {
      target_ms_ -= frame_ms_;
      ++pending_shrink_frames_;
    }
    frames_in_window_ = 0;
    late_in_window_ = 0;
  }

  static int32_t SeqDiff(uint16_t a, uint16_t b) {
    const uint16_t d = static_cast<uint16_t>(a - b);
    return d < 0x8000 ? static_cast<int32_t>(d)
                      : static_cast<int32_t>(d) - 0x10000;
  }

 private:
  Config config_;
  std::array<Slot, kCapacity> slots_;

  bool started_ = false;
  uint16_t playout_sequence_ = 0;
  uint16_t max_sequence_inserted_ = 0;
  bool have_max_sequence_ = false;
  int64_t playout_deadline_ms_ = 0;
  // Playout grid: 10 ms slots, matching the sender's fixed 10 ms Opus
  // frames (OPUS_SET_EXPERT_FRAME_DURATION in audio_encoder.cpp).
  int frame_ms_ = 10;
  int frame_samples_ = 480;  // samples per channel per grid frame
  // RTP timestamp of the next emitted grid position, extrapolated at 480
  // ticks per 10 ms frame and re-anchored by every real packet so sender
  // timestamp jumps cannot accumulate error.
  uint32_t emission_timestamp_ = 0;
  static constexpr uint32_t rtp_ticks_per_frame_ = 480;  // 10 ms @ 48 kHz
  int plc_run_ = 0;

  int target_ms_ = 0;
  int pending_grow_frames_ = 0;
  int pending_shrink_frames_ = 0;
  int late_in_window_ = 0;
  int frames_in_window_ = 0;
  int64_t last_grow_ms_ = 0;

  Stats stats_;
};

}  // namespace minirtc

#endif
