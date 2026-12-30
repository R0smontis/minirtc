/*
 * Copyright (c) 2026 Farlink contributors
 *
 * SPDX-License-Identifier: GPL-3.0-only
 */

// Regression contract for frame-rate priority when the dynamic FPS-cap ladder
// and the spatial upgrade probe interact.
//
// Observed on the normal-LAN fixture (1080p90): a 90 -> 60 bandwidth_headroom
// cap step landed inside a one-second resolution probe. The probe's required
// frame rate was re-read from the new cap at verdict time (55 instead of the
// launch cadence's 82), so a measured 76 fps passed a size the 90 fps
// cadence could not sustain. The same session then could not climb back out
// of the 60 fps cap because step-up demanded native resolution, which the
// bandwidth does not afford at any cap. These checks pin the three rules that
// close both loops without touching pixel-priority modes:
//   * an active probe defers every cadence change;
//   * MaintainFrameRate may recover the cap on encoder health alone, while
//     Balanced/MaintainResolution still wait for native pixels;
//   * only Balanced/MaintainResolution may proactively spend frame rate to
//     buy bandwidth-supported pixels.

#include <array>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "video_adaptation_policy.h"
#include "video_frame_cadence.h"
namespace {

using minirtc::VideoAdaptationPolicy;

constexpr auto kMfr = MiniRtcVideoDegradationPreference::MaintainFrameRate;
constexpr auto kMr = MiniRtcVideoDegradationPreference::MaintainResolution;
constexpr auto kBal = MiniRtcVideoDegradationPreference::Balanced;

int g_failures = 0;

void Expect(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++g_failures;
  }
}

// Mirrors IceTransportController::ApplyFpsCapTransition's probe guard and the
// transition bookkeeping that matters to the ladder.
struct CapState {
  int cap = 90;
  bool probe_active = false;
  int64_t last_transition_ms = 0;
  bool transitioned = false;
};

bool TryApplyCapTransition(CapState* state, int new_cap, int64_t now_ms) {
  if (new_cap <= 0 || new_cap == state->cap) return false;
  if (state->probe_active) return false;
  state->cap = new_cap;
  state->last_transition_ms = now_ms;
  state->transitioned = true;
  return true;
}

void TestProbeDefersCadenceChange() {
  CapState state;
  state.probe_active = true;
  Expect(!TryApplyCapTransition(&state, 60, 1000),
         "a cap step during an active probe must be deferred");
  Expect(state.cap == 90, "the probe keeps measuring at its launch cadence");
  state.probe_active = false;
  Expect(TryApplyCapTransition(&state, 60, 2000),
         "the deferred cap step applies after the probe ends");
  Expect(state.cap == 60, "cap applies to the session");
}

// Mirrors the step-up gate in EvaluateFpsCapLadder, including the new
// preference-aware native-resolution requirement.
bool FpsCapStepUpAllowed(int configured, const CapState& state, bool healthy,
                         bool held, bool cooled, bool capture_limited,
                         bool resolution_at_native,
                         MiniRtcVideoDegradationPreference preference,
                         int64_t now_ms) {
  const bool native_required =
      VideoAdaptationPolicy::FpsCapStepUpNeedsNativeResolution(preference);
  const bool resolution_recovered = !native_required || resolution_at_native;
  return healthy && held && cooled && !capture_limited &&
         !state.probe_active && resolution_recovered &&
         now_ms >= state.last_transition_ms &&
         VideoAdaptationPolicy::ShouldStepUpFpsCap(configured, state.cap);
}

void TestMaintainFrameRateRecoversWithoutNative() {
  CapState state;
  state.cap = 60;
  state.last_transition_ms = 1000;
  const int64_t now_ms = 20000;  // both the 4 s hold and 8 s cooldown passed
  Expect(FpsCapStepUpAllowed(120, state, /*healthy=*/true, /*held=*/true,
                             /*cooled=*/true, /*capture_limited=*/false,
                             /*resolution_at_native=*/false, kMfr, now_ms),
         "MaintainFrameRate must recover the cap on encoder health alone");
  Expect(!FpsCapStepUpAllowed(120, state, true, true, true, false, false, kMr,
                              now_ms),
         "MaintainResolution still waits for native pixels");
  Expect(!FpsCapStepUpAllowed(120, state, true, true, true, false, false, kBal,
                              now_ms),
         "Balanced still waits for native pixels");
  Expect(FpsCapStepUpAllowed(120, state, true, true, true, false,
                             /*resolution_at_native=*/true, kMr, now_ms),
         "pixel-priority modes recover once native is restored");
}

// The exact 1080p90 trap: the bandwidth mapper wants to step 90 -> 60 about
// 0.6 s into a one-second probe. The transition must be deferred, so the
// probe's launch bar (82 fps) still governs; 76 fps is conclusively low.
// Had the step been allowed, the verdict bar would have dropped to 55 and the
// same 76 fps sample would have been accepted.
void TestCapStepCannotRescueAProbe() {
  CapState state;
  state.cap = 90;
  state.probe_active = true;
  Expect(!TryApplyCapTransition(&state, 60, 657),
         "the bandwidth_headroom step is deferred during the probe");
  Expect(state.cap == 90, "the probe keeps its launch cadence");

  const int measured_fps = 76;
  const int launch_bar = VideoAdaptationPolicy::UpgradeFrameRate(90, false);
  const int post_step_bar = VideoAdaptationPolicy::UpgradeFrameRate(60, false);
  Expect(launch_bar == 82, "the 90 fps launch bar is 82");
  Expect(post_step_bar == 55, "the post-step 60 fps bar would be 55");
  Expect(VideoAdaptationPolicy::IsProbeFrameRateConclusivelyLow(
             1000, /*insufficient_capture=*/false, measured_fps, launch_bar),
         "76 fps must fail the probe at the launch cadence");
  Expect(!VideoAdaptationPolicy::IsProbeFrameRateConclusivelyLow(
             1000, false, measured_fps, post_step_bar),
         "the same sample would pass only if the bar were rewritten");
}

void TestProbeBlocksStepUp() {
  CapState state;
  state.cap = 60;
  state.probe_active = true;
  state.last_transition_ms = 1000;
  Expect(!FpsCapStepUpAllowed(120, state, true, true, true, false, true, kMfr,
                              20000),
         "no cap step-up while a spatial probe is measuring");
}

void TestProactiveTradeIsPixelPriorityOnly() {
  Expect(!VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(kMfr),
         "MaintainFrameRate never proactively spends frame rate for pixels");
  Expect(VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(kMr),
         "MaintainResolution may trade frame rate for pixels");
  Expect(VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(kBal),
         "Balanced may trade frame rate for pixels");

  // At 96 with a lower rung available, the pure gate is open for every mode;
  // the new policy gate closes only the frame-rate-priority path.
  for (auto preference : {kMfr, kMr, kBal}) {
    const bool ladder_open =
        VideoAdaptationPolicy::ShouldStepDownFpsCapBeforeResolution(
            120, 96, preference, /*capture_limited=*/false);
    Expect(ladder_open, "the raw ladder gate remains open above the floor");
    const bool proactive_trade =
        VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(preference) &&
        ladder_open;
    Expect(proactive_trade == (preference != kMfr),
           "only pixel-priority modes take the proactive bandwidth trade");
  }
}

void TestCaptureLimited120FpsDoesNotDowngrade() {
  // Live Windows RTX 3060 + 120 fps MaintainFrameRate regression:
  // A GPU-bound game oscillating between 69 and 103 fps under a 120 fps tier
  // (floor 90, upgrade bar 110) must not trigger spurious spatial downgrades
  // when encoding keeps up with capture.
  Expect(VideoAdaptationPolicy::IsCaptureLimited(120, true, 89, 86, false),
         "86 encoded vs 89 capture at 120 fps tier is within 5% tolerance");
  Expect(!VideoAdaptationPolicy::IsCaptureLimited(120, true, 89, 70, false),
         "70 encoded vs 89 capture is a real encoder shortfall");
  Expect(!VideoAdaptationPolicy::IsCaptureLimited(120, true, 102, 101, false),
         "102 capture is above the 90 fps floor, not capture-limited");

  // Two capture-limited low windows followed by recovery to 101/102 fps must
  // not trigger a stale downgrade once capture rises above the floor.
  const std::array<int, 3> recovered_rates = {75, 86, 101};
  const std::array<bool, 3> capture_limited_first_two = {true, true, false};
  Expect(!VideoAdaptationPolicy::IsEncodedFrameRatePersistentlyLow(
             120, recovered_rates, capture_limited_first_two, 3, false),
         "capture-limited windows + recovered latest window must not fire");

  // Even if earlier windows were not capture-limited, a latest window already
  // back above the floor must not fire a stale downgrade.
  const std::array<bool, 3> none_capture_limited = {false, false, false};
  Expect(!VideoAdaptationPolicy::IsEncodedFrameRatePersistentlyLow(
             120, recovered_rates, none_capture_limited, 3, false),
         "recovered latest window suppresses stale downgrade");

  // Real encoder stall (120 fps capture, encoder struggling at 75/92/74 fps)
  // must still fire persistently low.
  const std::array<int, 3> real_stall = {75, 92, 74};
  Expect(VideoAdaptationPolicy::IsEncodedFrameRatePersistentlyLow(
             120, real_stall, none_capture_limited, 3, false),
         "real encoder stall with low latest window still downgrades");

  // Capture-limited healthy source (95 fps under 120 fps cap) can satisfy
  // EffectiveUpgradeFrameRate without lowering the bar on full-rate or idle
  // sources.
  Expect(VideoAdaptationPolicy::EffectiveUpgradeFrameRate(120, true, 95, false) ==
             87,
         "95 fps capture sets proportional 87 fps upgrade bar");
  Expect(
      VideoAdaptationPolicy::EffectiveUpgradeFrameRate(120, true, 120, false) ==
          110,
      "full-rate 120 fps capture keeps nominal 110 fps upgrade bar");
  Expect(VideoAdaptationPolicy::EffectiveUpgradeFrameRate(120, true, 10, false) ==
             110,
         "near-idle capture below 15 fps never relaxes upgrade bar");
  Expect(VideoAdaptationPolicy::EffectiveUpgradeFrameRate(120, true, 24, false) ==
             22,
         "low active capture above 15 fps stays reachable");
}

void TestVideoFrameCadenceSubharmonicAndPause() {
  using minirtc::VideoFrameCadence;
  constexpr double kVsync144Us = 1000000.0 / 144.0;

  auto measure_pattern = [&](const std::vector<int>& vsync_steps,
                             int target_fps, double duration_s) {
    VideoFrameCadence cadence;
    int accepted = 0;
    double t = 0.0;
    size_t idx = 0;
    while (t < duration_s * 1e6) {
      if (cadence.Accept(static_cast<int64_t>(t), target_fps)) ++accepted;
      t += vsync_steps[idx % vsync_steps.size()] * kVsync144Us;
      ++idx;
    }
    return accepted / duration_s;
  };

  // 96 Hz quantized on a 144 Hz display ([1, 2] vsyncs = 6.94 ms, 13.89 ms)
  // previously locked at 48.0 fps under a 60 fps cap.
  const double fps_96_to_60 = measure_pattern({1, 2}, 60, 20.0);
  Expect(fps_96_to_60 >= 59.5 && fps_96_to_60 <= 60.5,
         "96 Hz (1,2@144) -> 60 fps must deliver ~60 fps, not 48 fps");

  // 72 Hz ([2] vsyncs = 13.89 ms) and 64 Hz ([2,2,2,3]) must deliver ~60 fps.
  const double fps_72_to_60 = measure_pattern({2}, 60, 20.0);
  Expect(fps_72_to_60 >= 59.5 && fps_72_to_60 <= 60.5,
         "72 Hz (2@144) -> 60 fps must deliver ~60 fps");
  const double fps_64_to_60 = measure_pattern({2, 2, 2, 3}, 60, 20.0);
  Expect(fps_64_to_60 >= 59.5 && fps_64_to_60 <= 60.5,
         "64 Hz (2,2,2,3@144) -> 60 fps must deliver ~60 fps");

  // 57.6 Hz ([2, 3] vsyncs = 13.89 ms, 20.83 ms) is below 60 fps and must
  // admit every frame without dropping to 28.8 fps.
  const double fps_57_to_60 = measure_pattern({2, 3}, 60, 20.0);
  Expect(fps_57_to_60 >= 57.0,
         "57.6 Hz (2,3@144) -> 60 fps must pass through all frames");

  // 144 Hz -> 120 fps previously dropped to ~115.2 fps.
  const double fps_144_to_120 = measure_pattern({1}, 120, 20.0);
  Expect(fps_144_to_120 >= 119.5 && fps_144_to_120 <= 120.5,
         "144 Hz -> 120 fps must deliver ~120 fps");

  // The 160 Hz Windows desktop under GPU load delivers short/long pairs.
  // They are fresh frames below the negotiated cap, not a 144 Hz clock.
  {
    VideoFrameCadence cadence;
    int accepted = 0;
    for (int i = 0; i < 100; ++i) {
      accepted += cadence.Accept(i * 21000, 120);
      accepted += cadence.Accept(i * 21000 + 5000, 120);
    }
    Expect(accepted >= 198, "short/long readbacks must preserve 95 fps under a 120 cap");
  }
  for (int cap : {120, 144}) {
    VideoFrameCadence cadence;
    int accepted = 0;
    for (int i = 0; i < 1600; ++i) accepted += cadence.Accept(i * 6250, cap);
    Expect(accepted >= 10 * cap - 1 && accepted <= 10 * cap + 1,
           "160 Hz scan-out must feed negotiated high-refresh cadence");
  }
  // DXGI at 125 Hz with a brief encode queue conflict twice per second.
  // Account for frames actually admitted, while still enforcing the cap.
  {
    VideoFrameCadence cadence;
    int sent = 0, conflicts = 0;
    for (int i = 0; i < 1250; ++i) {
      if (!cadence.Accept(i * 8000, 120)) continue;
      if (i % 62 == 5) {
        ++conflicts;
        cadence.EncoderBusy();
      } else {
        ++sent;
      }
    }
    Expect(conflicts >= 15 && sent >= 1198 && sent <= 1201,
           "recover the missed encoder slot without exceeding 120 fps");
    Expect(cadence.Accept(20000000, 120), "admit after a pause");
    cadence.EncoderBusy();
    Expect(!cadence.Accept(20000100, 120), "busy must not cause a burst");
    Expect(cadence.Accept(20008000, 120), "fresh scan after encoder backpressure");
    VideoFrameCadence slow;
    slow.Accept(0, 60);
    slow.EncoderBusy();
    Expect(!slow.Accept(8000, 60), "lower-rate cadence is unaffected");
  }
  // 120 Hz -> 60 fps must keep exact 16.67 ms cadence.
  {
    VideoFrameCadence cadence;
    int64_t last = -1;
    int accepted = 0;
    for (int i = 0; i < 240; ++i) {
      const int64_t now = static_cast<int64_t>(i * (1000000.0 / 120.0));
      if (cadence.Accept(now, 60)) {
        if (last >= 0) {
          const int64_t gap = now - last;
          Expect(gap >= 16000 && gap <= 17000,
                 "120 Hz -> 60 fps keeps steady 16.67 ms spacing");
        }
        last = now;
        ++accepted;
      }
    }
    Expect(accepted == 120, "120 Hz -> 60 fps accepts exactly half");
  }

  // Pause of 500 ms followed by 1000 Hz burst must never emit a catch-up burst.
  {
    VideoFrameCadence cadence;
    for (int i = 0; i < 144; ++i) {
      cadence.Accept(static_cast<int64_t>(i * kVsync144Us), 60);
    }
    std::vector<int64_t> post_pause;
    for (int i = 0; i < 2000; ++i) {
      const int64_t now = 1500000 + static_cast<int64_t>(i) * 1000;
      if (cadence.Accept(now, 60)) post_pause.push_back(now);
    }
    size_t max_in_1s = 0;
    size_t left = 0;
    for (size_t right = 0; right < post_pause.size(); ++right) {
      while (post_pause[left] <= post_pause[right] - 1000000) ++left;
      if (right - left + 1 > max_in_1s) max_in_1s = right - left + 1;
    }
    Expect(max_in_1s <= 61,
           "post-pause 1000 Hz input must not exceed 61 frames in any 1 s window");
  }

  // Dynamic FPS cap switch (60 -> 120) and non-monotonic timestamp must recover
  // cleanly without stalling.
  {
    VideoFrameCadence cadence;
    Expect(cadence.Accept(1000000, 60), "initial accept");
    Expect(cadence.Accept(1008500, 120),
           "stepping cap 60 -> 120 admits at 8.5 ms");
    Expect(cadence.Accept(500000, 60),
           "non-monotonic timestamp re-anchors cleanly");
  }
}

}  // namespace

int main() {
  const auto requested = minirtc::FitVideoResolution(3840, 2160, 2560, 1440);
  const auto local = VideoAdaptationPolicy::OutputSize(
      requested.first, requested.second, 1280, 720, true);
  Expect(local == std::make_pair(2560, 1440),
         "LAN respects explicit bounds without retaining a smaller WAN target");
  Expect(VideoAdaptationPolicy::OutputSize(3840, 2160, 1280, 720, false) ==
             std::make_pair(1280, 720),
         "public paths retain spatial adaptation");
  Expect(VideoAdaptationPolicy::FrameRateCap(120, 60, true) == 120 &&
             VideoAdaptationPolicy::FrameRateCap(120, 60, false) == 60,
         "LAN restores requested cadence independently of the public path");
  TestProbeDefersCadenceChange();
  TestMaintainFrameRateRecoversWithoutNative();
  TestProbeBlocksStepUp();
  TestCapStepCannotRescueAProbe();
  TestProactiveTradeIsPixelPriorityOnly();
  TestCaptureLimited120FpsDoesNotDowngrade();
  TestVideoFrameCadenceSubharmonicAndPause();
  if (g_failures == 0) {
    std::fprintf(stderr,
                 "PASS: frame-rate-priority cap/probe, capture-limited & cadence tests\n");
    return 0;
  }
  std::fprintf(stderr, "FAILURES: %d\n", g_failures);
  return 1;
}
