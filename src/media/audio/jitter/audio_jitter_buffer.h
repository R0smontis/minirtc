/*
 * @Author: Farlink contributors
 * @Date: 2026-11-25
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 *
 * Bounded frame-level Opus jitter buffer for the audio receive path.
 */

#ifndef _AUDIO_JITTER_BUFFER_H_
#define _AUDIO_JITTER_BUFFER_H_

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
// so the target delay only ever changes in whole frame steps. The two
// adaptation steps are exact duals:
//
//   grow   - insert exactly one concealment frame at the head WITHOUT
//            consuming its packet, and advance ONLY the deadline (not the
//            playout sequence). The head packet is then emitted one grid
//            position later than it would have been, so latency rises by
//            exactly one frame. Downstream sees one extra concealment frame
//            in an otherwise unbroken cadence. No packet is lost.
//   shrink - drop exactly one head frame without emitting it, advancing ONLY
//            the playout sequence (not the deadline). Latency falls by
//            exactly one frame. Emitting earlier without dropping would not
//            reduce latency at all — it would merely move the delay into the
//            playback device's queue.
//
// Loss concealment uses Opus PLC. In-band FEC is not used: the production
// sender is OPUS_APPLICATION_VOIP with 10 ms frames, which produces
// super-wideband CELT-dominant packets that overwhelmingly carry no LBRR
// redundancy (measured: the redundant frames are a minority even with
// INBAND_FEC forced on, and the negotiation only enables it when both sides
// opt in). PLC is the correct universal concealment here.
//
// After 4 consecutive concealed frames the stream re-anchors on the next
// arriving packet instead of playing stale audio late.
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
    kPlc,        // packet missing or deliberately concealed; decoder
                 // performs packet-loss concealment
  };

  // One frame handed to the decode pipeline during Pump(). The decode pipeline
  // (AudioDecoder::DecodeNormal/DecodeLoss) keys only on payload bytes and
  // frame size, and the production application callback never receives RTP
  // sequence or timestamp — those stay out of the consumption interface.
  // `sequence` is carried here solely so measurement/test harnesses driving
  // the buffer directly can correlate an emission back to its source packet;
  // it is not part of what the production decode path reads.
  struct Frame {
    FrameKind kind = FrameKind::kNormal;
    // Valid only during the Pump() callback. Null for kPlc.
    const uint8_t* payload = nullptr;
    size_t payload_size = 0;
    int samples = 0;       // samples per channel the decoder must produce
    uint16_t sequence = 0;  // playout sequence of this frame (test observability)
  };

  struct Stats {
    uint64_t received = 0;
    uint64_t duplicates = 0;
    uint64_t dropped_too_late = 0;
    uint64_t dropped_drain = 0;
    uint64_t dropped_shrink = 0;
    uint64_t emitted_normal = 0;
    uint64_t emitted_reordered = 0;
    uint64_t emitted_plc = 0;
    uint64_t grow_events = 0;
    uint64_t shrink_events = 0;
    // Positions dropped by arrival-slack convergence: the schedule had drifted
    // loose (a late anchoring packet) and was pulled back toward target.
    uint64_t converge_drops = 0;
  };

 public:
  AudioJitterBuffer();
  explicit AudioJitterBuffer(const Config& config);
  ~AudioJitterBuffer() = default;
  AudioJitterBuffer(const AudioJitterBuffer&) = delete;
  AudioJitterBuffer& operator=(const AudioJitterBuffer&) = delete;

  // Feed one received packet; payload bytes are copied into internal storage.
  // The RTP timestamp is not part of the interface: the decode pipeline keys
  // only on payload bytes and frame size, never on RTP timestamps, so the
  // buffer does not need it. Returns false for duplicates or packets too
  // late to ever be played.
  bool Insert(uint16_t sequence, const uint8_t* payload, size_t payload_size,
              int64_t now_ms);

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
  // Packets currently held in the ring (for conservation checks in tests).
  int BufferedCountForTesting() const { return BufferedFrames(); }
  // Min arrival slack of the most recently completed convergence window, in
  // the Insert/Pump clock domain; -1 until the first window completes. Test
  // observability for the convergence contract (the latest packet's margin).
  int64_t LastWindowMinSlackForTesting() const {
    return last_window_min_slack_ms_;
  }
  void Reset();

 private:
  struct Slot {
    std::vector<uint8_t> payload;
    uint16_t sequence = 0;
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
  // Arrival-slack convergence. The schedule is anchored once on the first
  // packet's arrival; if that packet (or a re-anchor packet after a stall) is
  // late, every later packet sits target+L in the buffer and nothing in the
  // tardy/grow path ever pulls the schedule back down. Convergence watches
  // the minimum arrival slack over a sliding window: if even the tightest
  // packet of the window waited more than one frame beyond the target, the
  // whole schedule is loose by at least a frame and is pulled forward by
  // dropping one head position. The window is ~1 s of arrivals so a single
  // lucky early packet cannot trigger a step; one step per cooldown so
  // convergence from a large offset is gradual and never oscillates.
  //
  // Convergence contract and its limit. The trigger is the window's MINIMUM
  // slack, so the guarantee it converges toward is "the latest packet of the
  // last ~1 s still waits at least target + one frame", NOT "every packet's
  // residence equals target". Two consequences follow:
  //   - A packet displaced by reorder/jitter arrives d ms later, so its slack
  //     is (its in-order slack) - d. The minimum over a window is set by the
  //     tightest such packet, not the median. Measured steady-state min slack:
  //     ~25-30 ms under 5%/15 ms reordering, ~17-18 ms under uniform 5-35 ms
  //     jitter — both below the target+frame (40 ms) trigger, so convergence
  //     correctly never fires under reorder/jitter even though the median
  //     packet has slack to spare.
  //   - Because min slack cannot distinguish a late-anchor offset L from the
  //     genuine buffering the spread requires, convergence is suppressed
  //     whenever reorder/jitter spread is present. That is the conservative
  //     correct choice: forcing convergence anyway would starve the genuinely
  //     tight packets. Convergence therefore repairs a late anchor only on a
  //     stream whose arrivals are otherwise tight (the clean/loss cases, where
  //     it measurably returns residence to exactly target).
  static constexpr int kConvergeWindowPackets = 100;  // ~1 s at 10 ms frames
  static constexpr int kConvergeCooldownMs = 300;


  // Emit exactly one frame for the current head position, applying at most
  // one pending target-adaptation step. The grow and shrink steps are exact
  // duals on the frame grid (see the class comment):
  //
  //   shrink (applied first) advances ONLY the playout sequence, dropping one
  //     head frame without emission — latency falls by exactly one frame.
  //   grow advances ONLY the deadline, emitting one concealment frame while
  //     leaving the head packet in place to be emitted at the next boundary —
  //     latency rises by exactly one frame, and no packet is lost.
  template <typename F>
  void EmitOne(int64_t now_ms, F& on_frame) {
    bool head_tardy = false;
    // --- shrink step: drop exactly one head frame before emitting. The
    // deadline is deliberately NOT advanced: the next position becomes due
    // at the time the dropped one would have been, removing one frame of
    // latency. ---
    if (pending_shrink_frames_ > 0) {
      --pending_shrink_frames_;
      Slot& head = slots_[playout_sequence_ % kCapacity];
      if (head.present && head.sequence == playout_sequence_) {
        head.present = false;
      }
      ++stats_.dropped_shrink;
      ++stats_.shrink_events;
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
    }

    // --- convergence step: drop exactly one head position to pull a loose
    // schedule back toward target. Mechanically identical to shrink (advance
    // only the sequence; the deadline is NOT advanced, so the next position
    // becomes due at the time the dropped one would have been, removing one
    // frame of latency), but triggered by windowed arrival slack rather than
    // target adaptation and accounted separately. When the head position is
    // empty it would have been concealed anyway, so the drop is free; when it
    // holds a real packet that frame is sacrificed — the price of healing a
    // schedule that was anchored on a late packet. ---
    if (pending_converge_frames_ > 0) {
      --pending_converge_frames_;
      Slot& head = slots_[playout_sequence_ % kCapacity];
      if (head.present && head.sequence == playout_sequence_) {
        head.present = false;
        // Count only real packets sacrificed. Advancing past an empty head
        // position compacts the schedule identically but loses nothing (that
        // position would have been concealed), so it is invisible to packet
        // conservation and not counted.
        ++stats_.converge_drops;
      }
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
    }

    Slot& head = slots_[playout_sequence_ % kCapacity];
    const bool head_valid =
        head.present && head.sequence == playout_sequence_;

    // --- grow step: conceal this position WITHOUT consuming the packet, and
    // advance ONLY the deadline. The sequence is NOT advanced, so the head
    // packet is still the head at the next emission boundary — emitted one
    // frame later than it would have been. This is what actually inserts
    // latency; no packet is lost. ---
    const bool grow_conceal = pending_grow_frames_ > 0 && head_valid;
    if (grow_conceal) {
      --pending_grow_frames_;
      ++stats_.grow_events;
    } else if (pending_grow_frames_ > 0) {
      // A grow step requires a real head packet to delay. If the head is
      // already empty (a genuine loss), concealing it is the normal loss
      // path, not an adaptation step — consuming the pending grow here would
      // silently drop latency that was never inserted, so keep it pending
      // for the next boundary that has a real packet.
    }

    Frame frame;
    frame.sequence = playout_sequence_;

    if (head_valid && !grow_conceal) {
      frame.kind =
          head.reordered ? FrameKind::kReordered : FrameKind::kNormal;
      frame.payload = head.payload.data();
      frame.payload_size = head.payload.size();
      frame.samples = head.samples;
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
      // deliberately inserting one concealment frame ahead of the head
      // packet. Both are PLC — the decode pipeline treats them identically.
      frame.kind = FrameKind::kPlc;
      frame.payload = nullptr;
      frame.payload_size = 0;
      frame.samples = frame_samples_;
      ++stats_.emitted_plc;
      plc_run_ = plc_run_ + 1;
      // A grow concealment leaves the head packet in place for the next
      // boundary; a genuine loss consumes the (empty) position normally.
      if (!grow_conceal) {
        head.present = false;
        head.reordered = false;
        head.tardy = false;
      }
    }

    // A frame counts as on-time if its packet arrived before its position's
    // deadline — regardless of whether it arrived in order. Reorder repair is
    // the mechanism that absorbs reordering: a reordered packet that still
    // reaches its slot before the deadline is a successful absorb, not a
    // failure, and must not drive the target up. Only a packet that arrived
    // after its deadline (head_tardy), or a concealment, represents jitter the
    // current target genuinely failed to absorb.
    const bool on_time = frame.kind != FrameKind::kPlc && !head_tardy;
    AdaptTarget(on_time, now_ms);

    // Advance the grid. For a normal/consumed emission both sequence and
    // deadline step forward one frame. For a grow step the sequence must NOT
    // advance (the head packet is retained); only the deadline does, which
    // is exactly the one frame of inserted latency.
    if (grow_conceal) {
      playout_deadline_ms_ += frame_ms_;
    } else {
      playout_sequence_ = uint16_t(playout_sequence_ + 1);
      playout_deadline_ms_ += frame_ms_;
    }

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
      pending_grow_frames_ = 0;
      pending_shrink_frames_ = 0;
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
    // audio or a long PLC run.
    playout_sequence_ = newest_seq;
    playout_deadline_ms_ = now_ms + target_ms_;
    plc_run_ = 0;
    // Adaptation steps pending against the abandoned schedule are void:
    // applying them to the fresh anchor would corrupt the new latency.
    pending_grow_frames_ = 0;
    pending_shrink_frames_ = 0;
    // Convergence state likewise belongs to the abandoned schedule. Reset the
    // slack window so the fresh anchor is re-measured: if the re-anchoring
    // packet itself arrived late, convergence will pull this schedule back
    // down over the next windows exactly as it does a late first anchor.
    pending_converge_frames_ = 0;
    min_slack_in_window_ms = -1;
    slack_window_count_ = 0;
  }

  // Target adaptation over windows of kAdaptWindow emitted frames. Enough
  // tardy frames (concealed or late) mean the network jitter exceeds the
  // buffer, so the target grows one frame step at a time, rate-limited to
  // avoid oscillation; sustained clean windows shrink it back towards the
  // floor. The steps are queued as pending_grow/shrink_frames_ and consumed
  // one per emission boundary — see EmitOne for the grid-coherent mechanics.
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

  // Arrival-slack convergence: pull a loose schedule back toward the target.
  //
  // Trigger: the windowed minimum arrival slack exceeds target_ms_ + one
  // frame. Because the filter is a MINIMUM over the window, this means even
  // the packet that arrived latest relative to its schedule still waited a
  // full frame longer than the target requires — so dropping one head
  // position (pulling every later deadline one frame earlier) cannot starve
  // any packet in the window. The minimum is what makes this safe: a mean
  // would let one lucky early packet trigger a step that underruns the late
  // tail.
  //
  // Hysteresis / no-oscillation contract with AdaptTarget: the two mechanisms
  // act on different quantities in opposite directions and converge on the
  // SAME value, so they cannot flap. Grow acts on target_ms_ (raises the
  // latency goal when jitter exceeds the buffer). Convergence acts on the
  // schedule's offset and pulls residence only toward the CURRENT target_ms_
  // — never below it. If jitter has grown target_ms_ to 50 ms, convergence
  // is satisfied once residence reaches 50 ms and does not push lower; if
  // jitter then clears and target shrinks back toward base, convergence
  // follows it down. They are consistent by construction, never in tension.
  //
  // The step itself is consumed one per emission boundary in EmitOne (see
  // pending_converge_frames_), coherent with the playout grid.
  void MaybeConverge(int64_t now_ms) {
    if (slack_window_count_ < kConvergeWindowPackets) return;
    // Evaluate the completed window, then always reset it whether or not a
    // step is taken — each window is an independent measurement.
    const int64_t min_slack = min_slack_in_window_ms;
    min_slack_in_window_ms = -1;
    slack_window_count_ = 0;
    if (min_slack >= 0) last_window_min_slack_ms_ = min_slack;

    if (min_slack < 0) return;  // no in-order samples this window
    if (now_ms - last_converge_ms_ < kConvergeCooldownMs) return;
    // Loose by at least one frame relative to the current target?
    if (min_slack >= target_ms_ + frame_ms_) {
      ++pending_converge_frames_;
      last_converge_ms_ = now_ms;
    }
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
  int plc_run_ = 0;

  int target_ms_ = 0;
  int pending_grow_frames_ = 0;
  int pending_shrink_frames_ = 0;
  int late_in_window_ = 0;
  int frames_in_window_ = 0;
  int64_t last_grow_ms_ = 0;
  // Arrival-slack convergence state. min_slack_in_window_ms is the smallest
  // (position_deadline - arrival) seen over the current window of accepted
  // in-order packets: the tightest-possible playout bound. When it exceeds
  // target + one frame the schedule is provably loose by at least a frame.
  int64_t min_slack_in_window_ms = -1;  // -1 = no sample yet this window
  int slack_window_count_ = 0;
  int64_t last_converge_ms_ = 0;
  int pending_converge_frames_ = 0;
  int64_t last_window_min_slack_ms_ = -1;  // test observability, completed windows

  Stats stats_;
};

}  // namespace minirtc

#endif
