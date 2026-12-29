/*
 * @Author: Farlink contributors
 * @Date: 2026-11-27
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 *
 * Deterministic unit test for VideoPlayoutBuffer. Self-contained: no test
 * framework exists in this tree, so the test is a plain assertion program that
 * returns non-zero on the first failure. Time is injected, matching the
 * buffer's no-wall-clock contract, so every scenario is reproducible.
 *
 * Both estimators are covered: the opt-in sliding-window percentile
 * estimator (Config::Estimator::kWindow) and the legacy RFC 3550 EWMA target
 * (kEwma — the shipping default). The default constructor reads
 * MINIRTC_PLAYOUT_ESTIMATOR from the environment, so every test that depends
 * on a specific estimator passes an explicit Config — the suite is
 * independent of the environment it runs in.
 *
 * Run: build the video_playout_buffer_test target and execute it. Exit 0 with
 * "video_playout_buffer_test: all passed" means success.
 */

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>

#include "received_frame.h"
#include "video_playout_buffer.h"

using minirtc::ReceivedFrame;
using minirtc::VideoPlayoutBuffer;

namespace {

int g_failures = 0;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                              \
    }                                                            \
  } while (0)

// 90 kHz RTP clock: ms -> RTP ticks.
uint32_t MsToRtp(int64_t ms) { return static_cast<uint32_t>(ms * 90); }

// Make a frame whose payload size encodes an identity tag we can read back.
std::unique_ptr<ReceivedFrame> MakeFrame() {
  return std::unique_ptr<ReceivedFrame>(new ReceivedFrame());
}

int PumpAll(VideoPlayoutBuffer& buf, int64_t now_ms) {
  int count = 0;
  buf.Pump(now_ms, [&](std::unique_ptr<ReceivedFrame>) { ++count; });
  return count;
}

// Window-estimator config with defaults (the production default arm).
VideoPlayoutBuffer::Config WindowConfig() {
  VideoPlayoutBuffer::Config c;
  c.estimator = VideoPlayoutBuffer::Estimator::kWindow;
  return c;
}

// Legacy EWMA config (the wave-4 D4 control arm).
VideoPlayoutBuffer::Config EwmaConfig() {
  VideoPlayoutBuffer::Config c;
  c.estimator = VideoPlayoutBuffer::Estimator::kEwma;
  return c;
}

// Feed a stream of frames on a perfect 16 ms capture grid whose completions
// are offset from the grid by jitter_pattern_ms[i % pattern_len], starting at
// capture time start_ms. The first frame (at start_ms) completes exactly on
// time to pin the anchor. Returns the end time. Frames are pumped
// aggressively so the queue never backlogs — these helpers exercise the
// estimator, not the scheduler.
void FeedJitteredStream(VideoPlayoutBuffer& buf, int64_t start_ms,
                        int frame_count, const int* jitter_pattern_ms,
                        int pattern_len) {
  for (int i = 0; i < frame_count; ++i) {
    const int64_t capture = start_ms + i * 16;
    const int64_t completion = capture + jitter_pattern_ms[i % pattern_len];
    buf.Insert(MsToRtp(capture), i == 0, completion, MakeFrame(), completion);
    PumpAll(buf, completion + 200);
  }
}

// Feed a 16 ms capture grid whose completions equal the capture time, pumping
// far enough ahead that the queue never carries frames across a step. This
// isolates the recurring-gap detector from the scheduler backlog.
void FeedOnTime(VideoPlayoutBuffer& buf, int64_t first_capture_ms,
                int frame_count) {
  for (int i = 0; i < frame_count; ++i) {
    const int64_t capture = first_capture_ms + i * 16;
    buf.Insert(MsToRtp(capture), capture == 0, capture, MakeFrame(), capture);
    PumpAll(buf, capture + 300);
  }
}

// 16 ms capture cadence held back by the network and released in one burst at
// completion_ms, which makes the detector see one large delivery excess over
// a normal source interval.
void FeedHeldBurst(VideoPlayoutBuffer& buf, int64_t first_capture_ms,
                   int frame_count, int64_t completion_ms) {
  for (int i = 0; i < frame_count; ++i) {
    const int64_t capture = first_capture_ms + i * 16;
    buf.Insert(MsToRtp(capture), capture == 0, completion_ms, MakeFrame(),
               completion_ms);
    PumpAll(buf, completion_ms + 300);
  }
}

// Two recurring outages separated by more than the detector's 160 ms
// refractory period. The first records the excess; the second converts it
// into a goal, after which each on-time frame raises the reserve by 4 ms.
// At ~84 ms of reserve after the final run of clean frames.
void BuildRecurringGapReserve(VideoPlayoutBuffer& buf, int64_t start_ms) {
  FeedOnTime(buf, start_ms, 16);                    // 0..240 ms
  FeedHeldBurst(buf, start_ms + 256, 6,
                start_ms + 352);                    // first outage
  FeedOnTime(buf, start_ms + 352, 11);              // 352..512 ms
  FeedHeldBurst(buf, start_ms + 528, 6,
                start_ms + 624);                    // second outage
  FeedOnTime(buf, start_ms + 624, 21);              // reserve grows to goal
}

// Queue frames at a 16 ms capture cadence without pumping, so their deadlines
// are still ahead of now under the learned reserve.
void QueueFrames(VideoPlayoutBuffer& buf, int64_t first_capture_ms,
                 int frame_count) {
  for (int i = 0; i < frame_count; ++i) {
    const int64_t capture = first_capture_ms + i * 16;
    auto frame = MakeFrame();
    frame->SetCapturedTimestamp(capture * 1000);
    buf.Insert(MsToRtp(capture), capture == 0, capture, std::move(frame),
               capture);
  }
}

// ---------------------------------------------------------------------------
// Legacy EWMA estimator scenarios (control arm, unchanged wave-4 behaviour).
// ---------------------------------------------------------------------------

// --- Zero-jitter passthrough: with negligible jitter the target is zero and
// frames release immediately on the pump right after insertion. ---
void TestEwmaZeroJitterPassthrough() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(0.5);  // below the 2 ms threshold
  CHECK(buf.TargetDelayMs() == 0);

  // Frames arrive on a perfect 16 ms cadence, completing exactly on time.
  for (int i = 0; i < 30; ++i) {
    const int64_t t = i * 16;
    buf.Insert(MsToRtp(t), i == 0, t, MakeFrame(), t);
    // Right after insertion the head is already due (target 0), so a pump at
    // the same instant releases exactly one frame.
    const int released = PumpAll(buf, t);
    CHECK(released == 1);
    CHECK(buf.BufferedCount() == 0);
  }
  const auto& s = buf.GetStats();
  CHECK(s.inserted == 30);
  // Zero added latency: nothing should ever sit in the buffer.
  CHECK(buf.MsUntilNextPlayout(1000) == -1);
}

// --- EWMA jitter smoothing: with high jitter the target is non-zero and a
// frame completing early is held back so output cadence is smoothed. ---
void TestEwmaJitterSmoothing() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // legacy target = 1.5 * 20 = 30 ms
  CHECK(buf.TargetDelayMs() == 30);

  buf.Insert(MsToRtp(100), true, 100, MakeFrame(), 100);
  CHECK(PumpAll(buf, 100) == 0);
  CHECK(buf.BufferedCount() == 1);
  CHECK(PumpAll(buf, 129) == 0);
  CHECK(PumpAll(buf, 130) == 1);
  CHECK(buf.BufferedCount() == 0);
}
// Lowering the cap must retime frames that were queued under the old base
// target. Relaxing the cap must not restore a deadline already pulled in.
void TestTargetCapRetimesQueuedFrame() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // legacy target = 30 ms
  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  CHECK(PumpAll(buf, 0) == 0);
  CHECK(buf.MsUntilNextPlayout(0) == 30);

  buf.SetMaxTargetDelayMs(16);
  CHECK(buf.TargetDelayMs() == 16);
  CHECK(buf.MsUntilNextPlayout(0) == 16);
  CHECK(PumpAll(buf, 15) == 0);
  CHECK(PumpAll(buf, 16) == 1);

  // A relay-cap restore changes future insertions only; it must not move this
  // already-retimed deadline back out (repeat with a fresh queued frame).
  buf.Insert(MsToRtp(16), true, 16, MakeFrame(), 16);
  CHECK(PumpAll(buf, 16) == 0);
  buf.SetMaxTargetDelayMs(120);
  CHECK(buf.MsUntilNextPlayout(16) == 16);
  CHECK(PumpAll(buf, 31) == 0);
  CHECK(PumpAll(buf, 32) == 1);
}

// Runtime cap changes must use the base target held by each queued frame, not
// the estimator's current target, which may have changed since insertion.
void TestTargetCapUsesPerFrameBaseTarget() {
  VideoPlayoutBuffer old_high_target(EwmaConfig());
  old_high_target.SetSmoothedJitterMs(20.0);  // base target = 30 ms
  old_high_target.Insert(MsToRtp(0), true, 100, MakeFrame(), 100);
  CHECK(old_high_target.MsUntilNextPlayout(100) == 30);

  old_high_target.SetSmoothedJitterMs(0.0);  // current target = 0 ms
  old_high_target.SetMaxTargetDelayMs(16);
  CHECK(old_high_target.MsUntilNextPlayout(100) == 16);
  CHECK(PumpAll(old_high_target, 115) == 0);
  CHECK(PumpAll(old_high_target, 116) == 1);

  VideoPlayoutBuffer old_low_target(EwmaConfig());
  old_low_target.SetSmoothedJitterMs(0.0);  // base target = 0 ms
  old_low_target.Insert(MsToRtp(0), true, 100, MakeFrame(), 100);
  CHECK(old_low_target.MsUntilNextPlayout(0) == 100);

  old_low_target.SetSmoothedJitterMs(20.0);  // current target = 30 ms
  old_low_target.SetMaxTargetDelayMs(16);
  CHECK(old_low_target.MsUntilNextPlayout(0) == 100);
}

// A lower target must not submit a dependent frame before its queued parent.
void TestTargetDecreasePreservesDecodeOrder() {
  VideoPlayoutBuffer buf(EwmaConfig());
  auto first = MakeFrame();
  first->SetCapturedTimestamp(100'000);
  buf.SetSmoothedJitterMs(40.0);
  buf.Insert(MsToRtp(100), false, 100, std::move(first), 100);

  buf.SetSmoothedJitterMs(0.0);
  buf.Insert(MsToRtp(116), false, 116, MakeFrame(), 116);
  CHECK(PumpAll(buf, 116) == 0);
  CHECK(buf.MsUntilNextPlayout(116) == 44);

  int released = 0;
  buf.Pump(160, [&](std::unique_ptr<ReceivedFrame> frame) {
    if (released++ == 0) CHECK(frame->CapturedTimestamp() == 100'000);
  });
  CHECK(released == 2);
}

// --- Burst de-bursting: a burst of frames completing together must be spread
// across their scheduled playout times, not dumped at once. ---
void TestBurstDeBursting() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // target 30 ms

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);  // flush anchor frame far in the future

  buf.Insert(MsToRtp(1016), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1032), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1048), false, 200, MakeFrame(), 200);

  int total = 0;
  for (int64_t t = 200; t <= 400; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == 3);
  CHECK(buf.BufferedCount() == 0);
  CHECK(buf.GetStats().dropped_superseded_delta == 0);
}

// --- Late frame immediate release: a frame completing after its playout time
// releases on the very next pump rather than waiting further. ---
void TestLateFrameImmediateRelease() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // target 30

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  buf.Insert(MsToRtp(16), false, 100, MakeFrame(), 100);
  const int released = PumpAll(buf, 100);
  CHECK(released == 1);
  CHECK(buf.GetStats().released_on_time >= 1);
}

// --- P-frame chain preservation: under backlog the buffer accelerates release
// but NEVER drops a delta that has no newer keyframe behind it. ---
void TestPFrameChainPreservation() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(30.0);  // large target -> backlog forms

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  const int chain = 6;
  for (int i = 1; i <= chain; ++i) {
    buf.Insert(MsToRtp(i * 16), false, 200, MakeFrame(), 200);
  }
  int total = 0;
  for (int64_t t = 200; t <= 600; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == chain);
  CHECK(buf.GetStats().dropped_superseded_delta == 0);
}

// --- Keyframe fast-forward: deltas superseded by a queued newer keyframe are
// discarded, but the keyframe itself is always released. ---
void TestKeyframeFastForward() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(30.0);

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  buf.Insert(MsToRtp(1016), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1032), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1048), true, 200, MakeFrame(), 200);  // newer keyframe

  int total = 0;
  for (int64_t t = 200; t <= 600; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(buf.GetStats().dropped_superseded_delta == 2);
  CHECK(total == 1);
  CHECK(buf.BufferedCount() == 0);
}

// --- Static pause anchor reset: a long RTP gap resets the anchor so the
// resuming frame is not artificially delayed. ---
void TestStaticPauseAnchorReset() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 100);

  const uint64_t resets_before = buf.GetStats().anchor_resets;
  buf.Insert(MsToRtp(2000), false, 2000, MakeFrame(), 2000);
  CHECK(buf.GetStats().anchor_resets > resets_before);
  int total = 0;
  for (int64_t t = 2000; t <= 2300; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == 1);
}

void TestContinuousStreamDoesNotRebaseOnDelayedFrame() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(8.0);  // 12 ms target
  for (int64_t t = 0; t <= 1000; t += 20) {
    buf.Insert(MsToRtp(t), t == 0, t, MakeFrame(), t);
    CHECK(PumpAll(buf, t + 12) == 1);
  }

  // The next frame assembled 30 ms late. Decoder admission unblocks only
  // after the following frame assembled too; neither arrival resets the
  // baseline or adds a fresh delay to the already overdue frame.
  buf.Insert(MsToRtp(1020), false, 1050, MakeFrame(), 1051);
  CHECK(PumpAll(buf, 1051) == 1);
  buf.Insert(MsToRtp(1040), false, 1051, MakeFrame(), 1051);
  CHECK(PumpAll(buf, 1051) == 0);
  CHECK(buf.MsUntilNextPlayout(1051) == 1);
  CHECK(PumpAll(buf, 1052) == 1);
  CHECK(buf.GetStats().anchor_resets == 0);
}

// --- 32-bit RTP wrap: timestamps near the wrap boundary compute correct
// signed deltas and release in order. ---
void TestRtpWrap() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(0.5);  // target 0 -> immediate release
  CHECK(buf.TargetDelayMs() == 0);

  const uint32_t near_wrap = 0xFFFFFFF0u;
  buf.Insert(near_wrap, true, 0, MakeFrame(), 0);
  PumpAll(buf, 0);

  const uint32_t wrapped = near_wrap + 1440;  // wraps past 2^32
  buf.Insert(wrapped, false, 16, MakeFrame(), 16);
  const int released = PumpAll(buf, 16);
  CHECK(released == 1);
  CHECK(buf.GetStats().anchor_resets == 0);
}

void TestLongStreamRetainsPlayoutDelay() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(8.0);  // 12 ms target
  // Virtual time crosses the signed half range and then a full 90 kHz wrap.
  // A wrapped anchor-relative delta would release a frame before its deadline.
  for (int64_t t = 0; t <= 48'000'000; t += 1000) {
    buf.Insert(MsToRtp(t), t == 0, t, MakeFrame(), t);
    if (buf.MsUntilNextPlayout(t) != 12) {
      CHECK(buf.MsUntilNextPlayout(t) == 12);
      return;
    }
    CHECK(PumpAll(buf, t + 12) == 1);
  }
}

// --- MsUntilNextPlayout: reports the correct deadline for wake scheduling. ---
void TestDeadlineReporting() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // target 30

  CHECK(buf.MsUntilNextPlayout(0) == -1);  // empty
  buf.Insert(MsToRtp(0), true, 100, MakeFrame(), 100);
  const int64_t wait = buf.MsUntilNextPlayout(100);
  CHECK(wait == 30);
  CHECK(buf.MsUntilNextPlayout(200) == 0);
}

// ---------------------------------------------------------------------------
// Sliding-window percentile estimator scenarios (the wave-4D default arm).
// ---------------------------------------------------------------------------

// --- Window zero-jitter LAN passthrough: perfectly on-time frames never
// raise the target, even over hundreds of frames — exact 0 ms regression. ---
void TestWindowZeroJitterPassthrough() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(0.5);  // LAN-quiet EWMA, matching a clean link

  int jitter[1] = {0};
  // 300 frames (~5 s at 60 fps) of perfectly on-time completion. The window
  // fills, the p95 converges to 0, and the passthrough gate must hold the
  // target at exactly zero throughout — no warmup excursion, no drift.
  int max_target = 0;
  for (int i = 0; i < 300; ++i) {
    const int64_t t = i * 16;
    buf.Insert(MsToRtp(t), i == 0, t + jitter[0], MakeFrame(), t);
    if (buf.TargetDelayMs() > max_target) max_target = buf.TargetDelayMs();
    const int released = PumpAll(buf, t);
    CHECK(released == 1);
    CHECK(buf.BufferedCount() == 0);
  }
  CHECK(max_target == 0);
  CHECK(buf.TargetDelayMs() == 0);
}

// --- Window convergence under steady +-20 ms jitter: the target rises to a
// stable plateau in the 20-28 ms band and — critically — does NOT collapse
// when a brief quiet gap follows. ---
void TestWindowSteadyJitterConverges() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(8.0);  // packet-level EWMA noise floor, non-zero

  // Deterministic +-20 ms symmetric jitter around the capture grid. The
  // anchor tracks the fastest envelope, so arrival offsets end up in
  // [0, 40]; the p95 converges near the top of the envelope.
  int pattern[8] = {0, 20, -20, 20, -20, 0, 20, -20};
  // Warmup: the first frames have few samples, the target must stay at 0
  // until min_samples are in — no panic buffering on the first late frame.
  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 0);
  CHECK(buf.TargetDelayMs() == 0);

  FeedJitteredStream(buf, 16, 200, pattern, 8);
  const int converged = buf.TargetDelayMs();
  // Uniform [-20,+20] ms jitter: frame-completion offsets span ~[0,40]
  // because completion waits for the last (worst-jittered) packet — the
  // max-of-draws inflation the 0.5 multiplier corrects. p95 lands in the
  // upper tail (~35-40ms), so the plateau belongs in ~14-23 ms, matching the
  // WAN-measured mean target of ~14ms at exactly this jitter scale.
  CHECK(converged >= 10);
  CHECK(converged <= 23);

  // Stability: another 120 frames of the same pattern must not move the
  // target by more than a couple of ms — no frame-to-frame oscillation of
  // the kind the EWMA exhibited.
  const int before = buf.TargetDelayMs();
  FeedJitteredStream(buf, 16 + 200 * 16 + 16, 120, pattern, 8);
  const int after = buf.TargetDelayMs();
  CHECK(std::abs(after - before) <= 3);
}

// --- Quiet-gap persistence: after convergence, a burst of perfectly on-time
// frames (a calm few hundred ms) must NOT collapse the target to zero — the
// slow decay steps down at most decay_step_ms per decay_interval_ms. ---
void TestWindowQuietGapDoesNotCollapse() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(8.0);

  int pattern[8] = {0, 20, -20, 20, -20, 0, 20, -20};
  FeedJitteredStream(buf, 0, 200, pattern, 8);
  const int converged = buf.TargetDelayMs();
  CHECK(converged >= 15);

  // 300 ms quiet gap with no frames at all (a held window drag), then a run
  // of perfectly on-time frames over the next 500 ms. Even if the EWMA has
  // collapsed to zero in the quiet window — the exact failure mode measured
  // in wave-4 D4 — the windowed target must bleed off only slowly.
  buf.SetSmoothedJitterMs(0.2);  // EWMA collapses in the quiet gap
  const int64_t resume_ms = 200 * 16 + 300;
  int quiet[1] = {0};
  FeedJitteredStream(buf, resume_ms, 30, quiet, 1);  // ~480 ms of clean
  // 480 ms of clean frames is two decay intervals at 200 ms: at most
  // 2 * decay_step_ms (6 ms) may drain, minus attack/decay interplay. The
  // target must still be a large fraction of the converged value.
  CHECK(buf.TargetDelayMs() >= converged - 12);
  CHECK(buf.TargetDelayMs() > 0);
}

// --- Fast attack on sudden burst: a step from quiet to heavy jitter must
// raise the target within a few frames, not over seconds. ---
void TestWindowFastAttackOnBurst() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(0.5);

  // 60 clean frames: converged-quiet baseline, target 0.
  int quiet[1] = {0};
  FeedJitteredStream(buf, 0, 60, quiet, 1);
  CHECK(buf.TargetDelayMs() == 0);

  // Sudden heavy jitter: every frame 40 ms late from here on (a congestion
  // step). The 40 ms jump exceeds attack_jump_ms, so the very first frame
  // past warmup that extends the window must attack hard.
  buf.SetSmoothedJitterMs(15.0);
  int spike[1] = {40};
  const int64_t t0 = 60 * 16 + 16;
  // Feed 10 spike frames and watch the target frame by frame.
  int first_target = -1;
  for (int i = 0; i < 10; ++i) {
    const int64_t capture = t0 + i * 16;
    const int64_t completion = capture + spike[0];
    buf.Insert(MsToRtp(capture), false, completion, MakeFrame(), completion);
    if (first_target < 0 && buf.TargetDelayMs() > 0) {
      first_target = buf.TargetDelayMs();
    }
    PumpAll(buf, completion + 200);
  }
  // The p95 of a pure-40ms spike window is 40, desired = 0.5*40 = 20, and
  // the attack corroborates within the second spiked frame — measured in
  // frames, not the seconds a percentile-only estimator would need while
  // the long window still holds clean samples from the quiet phase.
  CHECK(buf.TargetDelayMs() >= 15);
  // And it must have attacked early — the first non-zero reading appears
  // well before the window fully turns over.
  CHECK(first_target > 0);
}

// --- Slow decay back to zero: after the burst ends the target must drain in
// small steps over seconds (not collapse), and must reach exactly zero once
// the window has fully turned over to clean samples. ---
void TestWindowSlowDecayToZero() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(8.0);

  int pattern[8] = {0, 20, -20, 20, -20, 0, 20, -20};
  FeedJitteredStream(buf, 0, 200, pattern, 8);
  CHECK(buf.TargetDelayMs() >= 15);

  // Burst ends: perfectly clean frames for ~4 s. The decay must be gradual:
  // after the first 400 ms of clean frames (2 decay intervals, at most
  // 6-8 ms of drain) the target is still well above zero; after the full
  // window turns over (2 s of clean) plus decay time it must reach exactly
  // zero — the passthrough re-engages when BOTH measures are quiet.
  buf.SetSmoothedJitterMs(0.5);  // link really is clean now
  const int64_t t0 = 200 * 16 + 16;
  int quiet[1] = {0};

  // First 25 clean frames (~400 ms).
  FeedJitteredStream(buf, t0, 25, quiet, 1);
  const int early = buf.TargetDelayMs();
  CHECK(early > 0);  // slow decay: not collapsed

  // Continue clean for another ~4 s — the window fully turns over, the
  // percentile drops below the 2 ms gate, the passthrough re-engages.
  FeedJitteredStream(buf, t0 + 25 * 16, 250, quiet, 1);
  CHECK(buf.TargetDelayMs() == 0);
}

// --- Single outlier immunity: one pathologically late frame inside a clean
// stream must not inflate the p95 target beyond a fraction of the outlier. ---
void TestWindowSingleOutlierImmunity() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(0.5);

  // Clean stream, then one 100 ms outlier, then clean again. The p95 of a
  // window with >= 20 samples tolerates up to 5% outliers entirely — one in
  // sixty is 1.7% — so the outlier never even enters the percentile.
  int quiet[1] = {0};
  FeedJitteredStream(buf, 0, 60, quiet, 1);
  CHECK(buf.TargetDelayMs() == 0);

  const int64_t outlier_capture = 60 * 16;
  buf.Insert(MsToRtp(outlier_capture), false, outlier_capture + 100,
             MakeFrame(), outlier_capture + 100);
  PumpAll(buf, outlier_capture + 400);
  // The outlier is one sample in a window of ~60 zeros: p95 = 0. Even the
  // attack path cannot fire because desired stays 0.
  CHECK(buf.TargetDelayMs() == 0);

  // The frames after the outlier must release exactly on time too — no
  // lasting inflation.
  FeedJitteredStream(buf, outlier_capture + 16, 60, quiet, 1);
  CHECK(buf.TargetDelayMs() == 0);
}

// --- Warmup behaviour: with fewer than min_samples in the window the
// estimator stays silent even when individual frames arrive late — the
// buffer must not panic-buffer the first frames of a session. ---
void TestWindowWarmupIsSilent() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(0.5);

  // 5 frames (below the 8-sample minimum), every one 30 ms late. The
  // estimator must not react: percentile not yet trustworthy.
  for (int i = 0; i < 5; ++i) {
    const int64_t capture = i * 16;
    buf.Insert(MsToRtp(capture), i == 0, capture + 30, MakeFrame(),
               capture + 30);
    PumpAll(buf, capture + 200);
  }
  CHECK(buf.TargetDelayMs() == 0);
}

// --- Idle reset: a pause longer than estimator_idle_reset_ms discards the
// window, so a stream resuming after a long freeze starts estimation fresh
// rather than carrying stale jitter across a network-state change. ---
void TestWindowIdleReset() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(8.0);

  int pattern[8] = {0, 20, -20, 20, -20, 0, 20, -20};
  FeedJitteredStream(buf, 0, 200, pattern, 8);
  CHECK(buf.TargetDelayMs() >= 15);

  // 3 s complete silence — no frames at all. Note: the anchor itself will
  // reset through the static-pause path when frames resume (RTP gap >
  // 1000 ms), which is exactly the production pairing.
  const int64_t resume = 200 * 16 + 3000;
  buf.SetSmoothedJitterMs(0.5);
  buf.Insert(MsToRtp(resume), false, resume, MakeFrame(), resume);
  PumpAll(buf, resume + 200);
  // Estimator state was wiped by the idle reset: warmup restarts, so the
  // target must be zero regardless of what the pre-pause window held.
  CHECK(buf.TargetDelayMs() == 0);
}

void TestWindowSchedulingIntegration() {
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(8.0);

  int pattern[8] = {0, 20, -20, 20, -20, 0, 20, -20};
  FeedJitteredStream(buf, 0, 200, pattern, 8);
  const int target = buf.TargetDelayMs();
  CHECK(target >= 15);

  // A frame completing ON the fast envelope — in a +-20 pattern that is
  // 20 ms ahead of the capture grid, since the anchor tracks the fastest
  // arrival — must be held for the target delay: the estimator's output
  // genuinely gates release.
  const int64_t capture = 200 * 16 + 16;
  const int64_t envelope_completion = capture - 20;
  buf.Insert(MsToRtp(capture), false, envelope_completion, MakeFrame(),
             envelope_completion);
  // Completing on the fast envelope with a converged positive target: not
  // due immediately.
  CHECK(PumpAll(buf, envelope_completion) == 0);
  CHECK(buf.BufferedCount() >= 1);
  // Due within target + one frame period.
  int total = 0;
  for (int64_t t = envelope_completion; t <= envelope_completion + target + 32;
       t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == 1);
}

void TestGapCompensationDisableDrainsQueuedFrames() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(0.0);
  BuildRecurringGapReserve(buf, 0);
  CHECK(buf.TargetDelayMs() >= 60);  // extra reserve, base is zero
  CHECK(buf.BufferedCount() == 0);

  // Five frames are held by the learned reserve. Without compensation their
  // deadlines are ~84 ms out; none is due at the final insertion instant.
  QueueFrames(buf, 1280, 5);
  const int64_t now_ms = 1280 + 4 * 16;
  CHECK(buf.BufferedCount() == 5);
  CHECK(buf.TargetDelayMs() >= 60);
  CHECK(buf.MsUntilNextPlayout(now_ms) > 0);

  // Disabling must drop the extra reserve immediately and leave the frames
  // releasable in decode order without a reconnect or fresh keyframe.
  buf.SetGapCompensationEnabled(false);
  CHECK(buf.TargetDelayMs() == 0);
  CHECK(!buf.GapCompensationEnabled());
  int released = 0;
  int64_t expected_capture_ms = 1280;
  buf.Pump(now_ms, [&](std::unique_ptr<ReceivedFrame> frame) {
    CHECK(frame->CapturedTimestamp() == expected_capture_ms * 1000);
    expected_capture_ms += 16;
    ++released;
  });
  CHECK(released == 5);
  CHECK(expected_capture_ms == 1360);
  CHECK(buf.BufferedCount() == 0);
}

void TestGapCompensationDisableKeepsBaseJitter() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(20.0);  // legacy 1.5x -> 30 ms base target
  CHECK(buf.TargetDelayMs() == 30);

  BuildRecurringGapReserve(buf, 0);
  CHECK(buf.TargetDelayMs() >= 60);

  QueueFrames(buf, 1280, 5);
  const int64_t now_ms = 1280 + 4 * 16;
  buf.SetGapCompensationEnabled(false);

  // Only the reserve above the base target is removed: the base 30 ms hold
  // remains and paces the same five frames instead of releasing them at once.
  CHECK(buf.TargetDelayMs() == 30);
  CHECK(PumpAll(buf, now_ms) == 3);
  CHECK(buf.BufferedCount() == 2);
  CHECK(PumpAll(buf, now_ms + 100) == 2);
  CHECK(buf.BufferedCount() == 0);
}

void TestGapCompensationDisableStopsDetectionAndEnableIsFresh() {
  VideoPlayoutBuffer buf(EwmaConfig());
  buf.SetSmoothedJitterMs(0.0);
  BuildRecurringGapReserve(buf, 0);
  CHECK(buf.TargetDelayMs() >= 60);

  buf.SetGapCompensationEnabled(false);
  CHECK(buf.TargetDelayMs() == 0);
  // Another full outage cycle while disabled must not build any reserve.
  BuildRecurringGapReserve(buf, 2000);
  CHECK(buf.TargetDelayMs() == 0);
  CHECK(buf.BufferedCount() == 0);

  // Re-enabling starts from a clean slate: the stale pre-disable history must
  // not resurrect a reserve, and a fresh cycle must be able to build one.
  buf.SetGapCompensationEnabled(true);
  CHECK(buf.TargetDelayMs() == 0);
  CHECK(buf.GapCompensationEnabled());
  BuildRecurringGapReserve(buf, 4000);
  CHECK(buf.TargetDelayMs() >= 60);
}

void TestGapCompensationConfigDefaultAndRuntimeEnable() {
  VideoPlayoutBuffer::Config c = EwmaConfig();
  c.absorb_recurring_gaps = false;  // e.g. MINIRTC_GAP_RESERVE=0
  VideoPlayoutBuffer buf(c);
  buf.SetSmoothedJitterMs(0.0);
  BuildRecurringGapReserve(buf, 0);
  CHECK(buf.TargetDelayMs() == 0);  // existing caller default preserved

  buf.SetGapCompensationEnabled(true);
  CHECK(buf.TargetDelayMs() == 0);  // fresh detection, not old samples
  BuildRecurringGapReserve(buf, 2000);
  CHECK(buf.TargetDelayMs() >= 60);
}

void TestRecurringDeliveryGaps() {
  VideoPlayoutBuffer buf(EwmaConfig());
  int64_t next_capture = 0;
  int64_t last_release = -1;
  int64_t worst_gap = 0;
  int released = 0;
  for (int64_t now = 0; now < 9000; ++now) {
    // A 62.5 fps source runs through outages every 512 ms. Shorter outages
    // in the second phase should also reduce the capture-to-release delay.
    const int outage_ms = now < 4096 ? 96 : 64;
    const bool link_paused = now >= 512 && now < 6144 && now % 512 < outage_ms;
    while (!link_paused && next_capture <= now) {
      auto frame = MakeFrame();
      frame->SetCapturedTimestamp(next_capture * 1000);
      buf.Insert(MsToRtp(next_capture), next_capture == 0, now, std::move(frame), now);
      next_capture += 16;
    }
    buf.Pump(now, [&](std::unique_ptr<ReceivedFrame> frame) {
      CHECK(frame->CapturedTimestamp() == released * 16'000);
      if (now >= 2048 && now < 4096) worst_gap = std::max(worst_gap, now - last_release);
      if (now >= 5500 && now < 6144) CHECK(now - frame->CapturedTimestamp() / 1000 <= 80);
      last_release = now;
      ++released;
    });
    if (now == 1000) CHECK(buf.TargetDelayMs() == 0);  // a single outage
  }
  CHECK(worst_gap > 0 && worst_gap <= 32);
  CHECK(buf.TargetDelayMs() == 0);
  CHECK(released * 16 == next_capture);
}

void TestDefaultWindowEstimatorAndDirectPathCap() {
  // Production default estimator is now kWindow (frame arrival-offset percentile).
  VideoPlayoutBuffer::Config default_cfg;
  CHECK(default_cfg.estimator == VideoPlayoutBuffer::Estimator::kWindow);

  // Direct P2P cap (16 ms) bounds active target delay even under heavy jitter,
  // and lowering the cap at runtime clamps active target delay immediately.
  VideoPlayoutBuffer buf(WindowConfig());
  const int heavy_jitter[] = {0, 5, 40, 80, 10, 60, 20, 90};
  buf.SetSmoothedJitterMs(35.0);
  FeedJitteredStream(buf, 0, 24, heavy_jitter, 8);
  CHECK(buf.TargetDelayMs() > 16);

  buf.SetMaxTargetDelayMs(16);
  CHECK(buf.MaxTargetDelayMs() == 16);
  CHECK(buf.TargetDelayMs() <= 16);
  FeedJitteredStream(buf, 500, 16, heavy_jitter, 8);
  CHECK(buf.TargetDelayMs() <= 16);

  // Restoring relay cap allows headroom again when jitter persists.
  buf.SetMaxTargetDelayMs(120);
  FeedJitteredStream(buf, 1000, 16, heavy_jitter, 8);
  CHECK(buf.TargetDelayMs() > 16);
}

void TestWindowSubThresholdLanSpreadStaysZero() {
  // Direct LAN/tunnel capture+encode micro-jitter (0-9 ms arrival spread ->
  // desired 4-5 ms < 6 ms deadzone) must snap to 0 ms instead of taxing every
  // interactive frame, while genuine >= 14 ms spread still engages protection.
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetSmoothedJitterMs(2.5);
  const int lan_spread[] = {0, 3, 6, 9, 2, 5, 8, 4};
  FeedJitteredStream(buf, 0, 120, lan_spread, 8);
  CHECK(buf.TargetDelayMs() == 0);

  buf.SetSmoothedJitterMs(6.0);
  const int wifi_spread[] = {0, 14, 2, 16, 4, 14, 0, 16};
  FeedJitteredStream(buf, 120 * 16 + 16, 120, wifi_spread, 8);
  CHECK(buf.TargetDelayMs() >= 6);
}

void TestDecoderAdmissionPressure() {
  // At 120 Hz, a late delta with a ready successor can advance the DPB
  // without a texture, but never skip two outputs or leave a stale last frame.
  CHECK(!VideoPlayoutBuffer::SkipLatePresentation(120, 16, false, true, false));
  CHECK(VideoPlayoutBuffer::SkipLatePresentation(120, 17, false, true, false));
  CHECK(!VideoPlayoutBuffer::SkipLatePresentation(120, 35, true, true, false));
  CHECK(!VideoPlayoutBuffer::SkipLatePresentation(120, 35, false, true, true));
  CHECK(!VideoPlayoutBuffer::SkipLatePresentation(120, 35, false, false, false));
  CHECK(!VideoPlayoutBuffer::SkipLatePresentation(60, 20, false, true, false));
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, true, true) == 160);
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(60, true, true) ==
        VideoPlayoutBuffer::AdmissionBudgetMs(60, true));
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, false, true) ==
        VideoPlayoutBuffer::AdmissionBudgetMs(120, false));
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, true) == 64);
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, true, false, true) == 96);
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, false, false, true) == 200);
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(60, true, false, true) ==
        VideoPlayoutBuffer::AdmissionBudgetMs(60, true));
  CHECK(VideoPlayoutBuffer::AdmissionBudgetMs(120, false) >= 200);
}

void TestDirectPathMaxTargetScalesWithFrameRate() {
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(0) == 16);
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(30) == 16);
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(60) == 16);
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(90) == 11);
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(120) == 8);
  CHECK(VideoPlayoutBuffer::DirectPathMaxTargetMs(144) == 6);

  // Live switch from 60 fps (16 ms cap) to 120 fps (8 ms cap) clamps an active
  // direct-path target immediately to one 120 fps frame.
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetMaxTargetDelayMs(VideoPlayoutBuffer::DirectPathMaxTargetMs(60));
  const int heavy_jitter[] = {0, 5, 40, 80, 10, 60, 20, 90};
  buf.SetSmoothedJitterMs(35.0);
  FeedJitteredStream(buf, 0, 24, heavy_jitter, 8);
  CHECK(buf.TargetDelayMs() == 16);

  buf.SetMaxTargetDelayMs(VideoPlayoutBuffer::DirectPathMaxTargetMs(120));
  CHECK(buf.MaxTargetDelayMs() == 8);
  CHECK(buf.TargetDelayMs() <= 8);
}

void TestWindowDeadzoneSnapOnDecay() {
  // 1) At 120 fps direct cap (8 ms), once jitter subsides a single 200 ms
  // decay tick steps 8 -> 5 (< 6 ms deadzone) and snaps cleanly to 0 ms.
  VideoPlayoutBuffer buf(WindowConfig());
  buf.SetMaxTargetDelayMs(VideoPlayoutBuffer::DirectPathMaxTargetMs(120));
  buf.SetSmoothedJitterMs(8.0);
  int burst[8] = {0, 20, 0, 20, 0, 20, 0, 20};
  FeedJitteredStream(buf, 0, 160, burst, 8);
  CHECK(buf.TargetDelayMs() == 8);

  // Keep EWMA above zero_jitter_threshold_ms so only the windowed decay path
  // runs; flush the 2 s window with clean frames until desired == 0.
  buf.SetSmoothedJitterMs(3.0);
  int quiet[1] = {0};
  FeedJitteredStream(buf, 160 * 16 + 16, 150, quiet, 1);
  CHECK(buf.TargetDelayMs() == 0);

  // 2) A single-frame attack nudge into the 1-5 ms deadzone (two 14 ms late
  // frames spaced 5 frames apart so late_count == 2 for only one frame:
  // desired = 7 -> target = 3) must snap straight back to 0 on the very next
  // clean frame when the older late frame leaves the 6-frame horizon.
  VideoPlayoutBuffer blip(WindowConfig());
  blip.SetMaxTargetDelayMs(VideoPlayoutBuffer::DirectPathMaxTargetMs(120));
  blip.SetSmoothedJitterMs(3.0);
  FeedJitteredStream(blip, 0, 40, quiet, 1);
  CHECK(blip.TargetDelayMs() == 0);

  int64_t t = 40 * 16;
  // First late frame (offset = 14) + 4 clean frames: still single outlier -> 0.
  t += 8;
  blip.Insert(MsToRtp(t), false, t + 14, MakeFrame(), t + 14);
  PumpAll(blip, t + 50);
  for (int i = 0; i < 4; ++i) {
    t += 8;
    blip.Insert(MsToRtp(t), false, t, MakeFrame(), t);
    PumpAll(blip, t + 50);
  }
  CHECK(blip.TargetDelayMs() == 0);

  // Second late frame at slot 6 of the 6-frame horizon -> desired = 7,
  // attack steps 0 -> 3 (inside the < 6 ms deadzone).
  t += 8;
  blip.Insert(MsToRtp(t), false, t + 14, MakeFrame(), t + 14);
  PumpAll(blip, t + 50);
  CHECK(blip.TargetDelayMs() > 0 && blip.TargetDelayMs() < 6);

  // Very next clean frame evicts the first late frame (only 8 ms later, well
  // before decay_interval_ms = 200 ms): sub-threshold target must snap to 0.
  t += 8;
  blip.Insert(MsToRtp(t), false, t, MakeFrame(), t);
  PumpAll(blip, t + 50);
  CHECK(blip.TargetDelayMs() == 0);
}

}  // namespace

int main() {
  TestDecoderAdmissionPressure();
  // Legacy EWMA control arm.
  TestEwmaZeroJitterPassthrough();
  TestEwmaJitterSmoothing();
  TestTargetDecreasePreservesDecodeOrder();
  TestTargetCapUsesPerFrameBaseTarget();
  TestTargetCapRetimesQueuedFrame();
  TestBurstDeBursting();
  TestLateFrameImmediateRelease();
  TestPFrameChainPreservation();
  TestKeyframeFastForward();
  TestStaticPauseAnchorReset();
  TestContinuousStreamDoesNotRebaseOnDelayedFrame();
  TestRtpWrap();
  TestLongStreamRetainsPlayoutDelay();
  TestRecurringDeliveryGaps();
  TestGapCompensationDisableDrainsQueuedFrames();
  TestGapCompensationDisableKeepsBaseJitter();
  TestGapCompensationDisableStopsDetectionAndEnableIsFresh();
  TestGapCompensationConfigDefaultAndRuntimeEnable();
  TestDeadlineReporting();

  // Windowed percentile estimator (wave-4D default arm).
  TestWindowZeroJitterPassthrough();
  TestWindowSteadyJitterConverges();
  TestWindowQuietGapDoesNotCollapse();
  TestWindowFastAttackOnBurst();
  TestWindowSlowDecayToZero();
  TestWindowSingleOutlierImmunity();
  TestWindowWarmupIsSilent();
  TestWindowIdleReset();
  TestWindowSchedulingIntegration();
  TestDefaultWindowEstimatorAndDirectPathCap();
  TestWindowSubThresholdLanSpreadStaysZero();
  TestDirectPathMaxTargetScalesWithFrameRate();
  TestWindowDeadzoneSnapOnDecay();

  if (g_failures == 0) {
    std::printf("video_playout_buffer_test: all passed\n");
    return 0;
  }
  std::fprintf(stderr, "video_playout_buffer_test: %d failure(s)\n", g_failures);
  return 1;
}
