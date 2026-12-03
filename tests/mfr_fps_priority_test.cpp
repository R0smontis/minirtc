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

#include <cstdint>
#include <cstdio>

#include "video_adaptation_policy.h"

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

}  // namespace

int main() {
  TestProbeDefersCadenceChange();
  TestMaintainFrameRateRecoversWithoutNative();
  TestProbeBlocksStepUp();
  TestCapStepCannotRescueAProbe();
  TestProactiveTradeIsPixelPriorityOnly();
  if (g_failures == 0) {
    std::fprintf(stderr,
                 "PASS: frame-rate-priority cap/probe interaction tests\n");
    return 0;
  }
  std::fprintf(stderr, "FAILURES: %d\n", g_failures);
  return 1;
}
