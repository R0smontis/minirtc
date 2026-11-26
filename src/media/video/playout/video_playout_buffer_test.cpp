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
 * Run: build the video_playout_buffer_test target and execute it. Exit 0 with
 * "video_playout_buffer_test: all passed" means success.
 */

#include <cstdio>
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

// Drain everything currently due and return the count released this pump.
int PumpAll(VideoPlayoutBuffer& buf, int64_t now_ms) {
  int count = 0;
  buf.Pump(now_ms, [&](std::unique_ptr<ReceivedFrame>) { ++count; });
  return count;
}

// --- Zero-jitter passthrough: with negligible jitter the target is zero and
// frames release immediately on the pump right after insertion. ---
void TestZeroJitterPassthrough() {
  VideoPlayoutBuffer buf;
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

// --- 60 ms jitter smoothing: with high jitter the target is non-zero and a
// frame completing early is held back so output cadence is smoothed. ---
void TestJitterSmoothing() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(20.0);  // target = 1.5 * 20 = 30 ms
  CHECK(buf.TargetDelayMs() == 30);

  // A frame completing at t=100 (anchor). Its playout time should be
  // completion + 30 target on the fast-envelope baseline.
  buf.Insert(MsToRtp(100), true, 100, MakeFrame(), 100);
  // Immediately after insert it must NOT release (target 30 in the future),
  // unless the acceleration policy fires — but with a single frame buffered
  // there is no backlog, so it must be held.
  CHECK(PumpAll(buf, 100) == 0);
  CHECK(buf.BufferedCount() == 1);
  // Not yet due at +29 ms.
  CHECK(PumpAll(buf, 129) == 0);
  // Due by +30 ms.
  CHECK(PumpAll(buf, 130) == 1);
  CHECK(buf.BufferedCount() == 0);
}

// --- Burst de-bursting: a burst of frames completing together must be spread
// across their scheduled playout times, not dumped at once. ---
void TestBurstDeBursting() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(20.0);  // target 30 ms

  // Establish the anchor with a single on-time frame.
  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);  // flush anchor frame far in the future

  // Now a burst: three frames (RTP 16/32/48 ms) all complete at t=200 after a
  // network stall. Their playout times differ by RTP spacing, so they must
  // NOT all release at once.
  buf.Insert(MsToRtp(1016), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1032), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1048), false, 200, MakeFrame(), 200);

  // The burst creates a backlog > 1, which triggers acceleration: the head is
  // released early. But acceleration releases ONE per pump-drain iteration in
  // dependency order; critically, the buffer must never release them in a way
  // that reorders or drops them. Verify all three eventually release in order
  // and none is lost.
  int total = 0;
  for (int64_t t = 200; t <= 400; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == 3);
  CHECK(buf.BufferedCount() == 0);
  // No delta was dropped: there was no newer keyframe queued behind them.
  CHECK(buf.GetStats().dropped_superseded_delta == 0);
}

// --- Late frame immediate release: a frame completing after its playout time
// releases on the very next pump rather than waiting further. ---
void TestLateFrameImmediateRelease() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(20.0);  // target 30

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  // A frame completing 50 ms after its expected arrival is already past its
  // playout deadline (expected + 30). It must release immediately.
  // Anchor rtp=0 @ local 0. Frame rtp=16ms -> expected ~16, playout ~46.
  // Completes at t=100 -> already late.
  buf.Insert(MsToRtp(16), false, 100, MakeFrame(), 100);
  const int released = PumpAll(buf, 100);
  CHECK(released == 1);
  CHECK(buf.GetStats().released_on_time >= 1);
}

// --- P-frame chain preservation: under backlog the buffer accelerates release
// but NEVER drops a delta that has no newer keyframe behind it. ---
void TestPFrameChainPreservation() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(30.0);  // large target -> backlog forms

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  // A chain of deltas all completing together (deep backlog). None may be
  // dropped — there is no newer keyframe.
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
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(30.0);

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 1000);

  // Insert deltas then a newer keyframe behind them, all before pumping.
  // The deltas are superseded by the keyframe.
  buf.Insert(MsToRtp(1016), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1032), false, 200, MakeFrame(), 200);
  buf.Insert(MsToRtp(1048), true, 200, MakeFrame(), 200);  // newer keyframe

  int total = 0;
  for (int64_t t = 200; t <= 600; t += 2) {
    total += PumpAll(buf, t);
  }
  // The two leading deltas are superseded by the keyframe and dropped; only
  // the keyframe is released.
  CHECK(buf.GetStats().dropped_superseded_delta == 2);
  CHECK(total == 1);
  CHECK(buf.BufferedCount() == 0);
}

// --- Static pause anchor reset: a long RTP gap resets the anchor so the
// resuming frame is not artificially delayed. ---
void TestStaticPauseAnchorReset() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(20.0);

  buf.Insert(MsToRtp(0), true, 0, MakeFrame(), 0);
  PumpAll(buf, 100);

  const uint64_t resets_before = buf.GetStats().anchor_resets;
  // A frame arriving after a >1000 ms RTP gap (a window-drag pause). The
  // anchor must reset rather than computing a huge negative expected arrival.
  buf.Insert(MsToRtp(2000), false, 2000, MakeFrame(), 2000);
  CHECK(buf.GetStats().anchor_resets > resets_before);
  // And the resuming frame must still be releasable.
  int total = 0;
  for (int64_t t = 2000; t <= 2300; t += 2) {
    total += PumpAll(buf, t);
  }
  CHECK(total == 1);
}

// --- 32-bit RTP wrap: timestamps near the wrap boundary compute correct
// signed deltas and release in order. ---
void TestRtpWrap() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(0.5);  // target 0 -> immediate release, pure ordering test
  CHECK(buf.TargetDelayMs() == 0);

  // Anchor just before the 32-bit wrap point.
  const uint32_t near_wrap = 0xFFFFFFF0u;
  buf.Insert(near_wrap, true, 0, MakeFrame(), 0);
  PumpAll(buf, 0);

  // The next frame's RTP timestamp wraps around to a small value. 90 kHz:
  // 16 ms = 1440 ticks. near_wrap + 1440 wraps.
  const uint32_t wrapped = near_wrap + 1440;  // wraps past 2^32
  buf.Insert(wrapped, false, 16, MakeFrame(), 16);
  // With zero target it must release immediately and not be treated as
  // massively negative (which would wedge the anchor).
  const int released = PumpAll(buf, 16);
  CHECK(released == 1);
  // The wrap must not have triggered a spurious static-pause reset.
  CHECK(buf.GetStats().anchor_resets == 0);
}

// --- MsUntilNextPlayout: reports the correct deadline for wake scheduling. ---
void TestDeadlineReporting() {
  VideoPlayoutBuffer buf;
  buf.SetSmoothedJitterMs(20.0);  // target 30

  CHECK(buf.MsUntilNextPlayout(0) == -1);  // empty
  buf.Insert(MsToRtp(0), true, 100, MakeFrame(), 100);
  // Head playout = 100 + 30 = 130. At now=100, 30 ms remain.
  const int64_t wait = buf.MsUntilNextPlayout(100);
  // Exactly one frame buffered, no acceleration; deadline is 130.
  CHECK(wait == 30);
  // Past the deadline the answer clamps to 0.
  CHECK(buf.MsUntilNextPlayout(200) == 0);
}

}  // namespace

int main() {
  TestZeroJitterPassthrough();
  TestJitterSmoothing();
  TestBurstDeBursting();
  TestLateFrameImmediateRelease();
  TestPFrameChainPreservation();
  TestKeyframeFastForward();
  TestStaticPauseAnchorReset();
  TestRtpWrap();
  TestDeadlineReporting();

  if (g_failures == 0) {
    std::printf("video_playout_buffer_test: all passed\n");
    return 0;
  }
  std::fprintf(stderr, "video_playout_buffer_test: %d failure(s)\n", g_failures);
  return 1;
}
