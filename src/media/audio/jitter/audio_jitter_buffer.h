/*
 * @Author: DI JUNKUN
 * @Date: 2023-11-24
 * Copyright (c) 2023 by DI JUNKUN, All Rights Reserved.
 *
 * Bounded frame-level Opus jitter buffer for the audio receive path
 * (audio-line fork change; original copyright/license retained).
 */

#ifndef _AUDIO_JITTER_BUFFER_H_
#define _AUDIO_JITTER_BUFFER_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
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
// Reordering is repaired whenever the delayed packet arrives before its slot
// falls due; the effective reorder horizon is the ring capacity (24 frames)
// bounded in practice by the target delay. A single lost packet is
// preferentially recovered through Opus in-band FEC using the following
// packet; longer loss runs fall back to Opus PLC, and after 4 consecutive
// concealed frames the stream re-anchors on the next arriving packet instead
// of playing stale audio late.
//
// Single-threaded contract, matching the existing audio receive threading:
// Insert()/Pump()/Reset() all run on the owner's thread (in production, the
// libnice receive callback thread). Time is injected as a plain millisecond
// argument, keeping the buffer free of wall-clock coupling and the tests
// deterministic. The steady-state path performs no allocation: packet bytes
// land in a fixed ring of slots whose payload vectors are recycled, so the
// underlying memory is reused after the first packets.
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
    uint64_t emitted_normal = 0;
    uint64_t emitted_reordered = 0;
    uint64_t emitted_fec = 0;
    uint64_t emitted_plc = 0;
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
    // then draining the backlog position by position — the audible result
    // is identical (a gap) but latency returns to the target immediately.
    if (started_ && now_ms - playout_deadline_ms_ >= kReanchorBehindMs) {
      ReanchorToLatest(now_ms);
    }
    while (started_ && now_ms >= playout_deadline_ms_) {
      Slot& head = slots_[playout_sequence_ % kCapacity];
      const bool head_valid =
          head.present && head.sequence == playout_sequence_;

      Frame frame;
      frame.sequence = playout_sequence_;
      frame.timestamp = emission_timestamp_;
      emission_timestamp_ += rtp_ticks_per_frame_;
      if (head_valid) {
        frame.kind =
            head.reordered ? FrameKind::kReordered : FrameKind::kNormal;
        frame.payload = head.payload.data();
        frame.payload_size = head.payload.size();
        frame.samples = head.samples;
        frame.timestamp = head.timestamp;
        // Re-sync the extrapolation anchor on every real packet so clock
        // drift or sender timestamp jumps cannot accumulate error.
        emission_timestamp_ =
            head.timestamp + rtp_ticks_per_frame_;
        if (head.reordered) {
          ++stats_.emitted_reordered;
        } else {
          ++stats_.emitted_normal;
        }
      } else {
        // Missing frame: prefer in-band FEC from the *next* packet, which
        // carries redundancy for its predecessor when the sender enabled it.
        const uint16_t next_seq = uint16_t(playout_sequence_ + 1);
        Slot& next = slots_[next_seq % kCapacity];
        if (next.present && next.sequence == next_seq &&
            !next.payload.empty() &&
            opus_packet_has_lbrr(
                next.payload.data(),
                static_cast<opus_int32>(next.payload.size())) == 1) {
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
      }

      AdaptTarget(frame.kind == FrameKind::kNormal, now_ms);

      head.present = false;
      head.reordered = false;
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
      playout_deadline_ms_ += frame_ms_;
      plc_run_ = frame.kind == FrameKind::kPlc ? plc_run_ + 1 : 0;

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
  };

  static constexpr size_t kCapacity = 24;  // ring slots, recycled in place
  static constexpr int kMaxPlcRun = 4;  // concealed frames before re-anchor
  // Emission may lag real time by at most this much before the stream
  // re-anchors: twice the ceiling bounds the worst-case audible hole while
  // still guaranteeing latency recovery after any stall or burst.
  static constexpr int kReanchorBehindMs = 120;
  static constexpr int kAdaptWindow = 64;    // emitted frames per adapt window
  static constexpr int kAdaptGrowLate = 6;   // grow when >= this many tardy
  static constexpr int kAdaptShrinkLate = 1;  // shrink when <= this many tardy
  static constexpr int kAdaptGrowStepMs = 10;
  static constexpr int kAdaptShrinkStepMs = 5;
  static constexpr int kAdaptGrowCooldownMs = 500;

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
        ++stats_.dropped_drain;
      } else {
        // Skipping a position that was already going to conceal costs
        // nothing audibly and compacts the schedule the same way; count it
        // as a drain skip so the loop provably terminates.
        ++stats_.dropped_drain;
      }
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
    }
  }

  // Abandon the current stream position and restart playout from the newest
  // buffered packet, one target delay from now. Everything older is dropped.
  // Used when the emission schedule has fallen unrecoverably behind real
  // time; without it, latency would persist long after the network recovers.
  void ReanchorToLatest(int64_t now_ms) {
    // Locate the newest present slot (highest sequence ahead of the head).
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
    // Drop everything before the newest packet, counting towards the drain
    // statistics. Positions that were never filled vanish without cost.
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

  void DrainAll() {
    for (auto& slot : slots_) {
      if (slot.present) {
        slot.present = false;
        ++stats_.dropped_drain;
      }
    }
  }

  // Target adaptation: frames that had to be concealed (or arrived too late
  // to use, counted at insert time) are evidence the target is smaller than
  // the network jitter; sustained clean windows mean headroom to shrink back
  // towards the floor. Growth is rate-limited; shrinkage is gradual, so a
  // single lossy window cannot oscillate the target.
  void AdaptTarget(bool on_time, int64_t now_ms) {
    ++frames_in_window_;
    if (!on_time) ++late_in_window_;
    if (frames_in_window_ < kAdaptWindow) return;

    if (late_in_window_ >= kAdaptGrowLate &&
        target_ms_ < config_.target_ceiling_ms &&
        now_ms - last_grow_ms_ >= kAdaptGrowCooldownMs) {
      target_ms_ =
          std::min(target_ms_ + kAdaptGrowStepMs, config_.target_ceiling_ms);
      last_grow_ms_ = now_ms;
    } else if (late_in_window_ <= kAdaptShrinkLate &&
               target_ms_ > config_.base_target_ms) {
      target_ms_ =
          std::max(target_ms_ - kAdaptShrinkStepMs, config_.base_target_ms);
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
  int late_in_window_ = 0;
  int frames_in_window_ = 0;
  int64_t last_grow_ms_ = 0;

  Stats stats_;
};

}  // namespace minirtc

#endif
