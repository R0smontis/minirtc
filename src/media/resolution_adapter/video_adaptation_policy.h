/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-01
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_ADAPTATION_POLICY_H_
#define _VIDEO_ADAPTATION_POLICY_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <utility>

#include "minirtc.h"
#include "video_resolution_limit.h"

namespace minirtc {

// Timing and network thresholds shared by the screen-content adaptation
// state machine. Keep the pure decisions here so policy changes can be unit
// tested without constructing an ICE transport.
class VideoAdaptationPolicy {
public:
  // The input is already fitted to the user's explicit viewport. On a
  // verified local screen route never inherit a smaller WAN adaptation target.
  static std::pair<int, int> OutputSize(int width, int height, int adapted_width,
                                        int adapted_height, bool local_screen) {
    return local_screen ? std::make_pair(width, height)
                        : FitVideoResolution(width, height, adapted_width, adapted_height);
  }

  static int FrameRateCap(int requested, int adapted, bool local_screen) {
    return local_screen || adapted <= 0 ? requested : adapted;
  }

  struct FrameHealthSignals {
    bool encoded_frame_rate_low = false;
    bool capture_frame_rate_low = false;
    bool pacer_rejection_high = false;
    bool encode_queue_drop_high = false;

    bool Any() const {
      return encoded_frame_rate_low || capture_frame_rate_low ||
             pacer_rejection_high || encode_queue_drop_high;
    }
  };

  static constexpr int64_t kBandwidthMappingStabilityMs = 2000;
  static constexpr int64_t kBandwidthMappingIncreaseStabilityMs = 500;
  static constexpr int64_t kBandwidthResolutionStartupGraceMs = 5000;
  static constexpr int64_t kBandwidthResolutionCooldownMs = 5000;
  static constexpr int64_t kStaticContentEnterHoldMs = 1000;
  static constexpr int64_t kStaticContentExitHoldMs = 3000;
  static constexpr int64_t kFrameHealthWindowMs = 1000;
  static constexpr int64_t kFrameHealthSustainMs = 1500;

  static constexpr float kStaticContentMaxLossRate = 0.02f;
  static constexpr int64_t kStaticContentMaxRttMs = 150;
  static constexpr float kStaticContentCriticalLossRate = 0.05f;
  static constexpr int64_t kStaticContentCriticalRttMs = 300;

  // Ignore small bandwidth-estimate movements. A spatial downgrade is only
  // useful when the mapped area is at least 20% below the current area.
  static constexpr int kMeaningfulDownscaleAreaPercent = 80;
  static constexpr int kPacerRejectionThresholdPercent = 10;
  static constexpr int kEncodeQueueDropThresholdPercent = 5;
  static constexpr int kMinimumPacerAdmissionSamples = 15;
  static constexpr size_t kLowFrameRateWindowCount = 3;
  static constexpr size_t kLowFrameRateRequiredWindows = 2;
  static constexpr int kBalancedFrameRate = 30;

  static int MinimumFrameRate(int configured_frame_rate,
                              bool balanced = false) {
    if (balanced) return kBalancedFrameRate;
    // The downgrade floor is 25 fps at a 30 fps configuration and 45 fps at
    // 60 fps (75%). Scale the same ratio for higher configured rates instead
    // of pinning every stream to the 60 fps thresholds.
    return configured_frame_rate <= 30 ? 25 : (configured_frame_rate * 3) / 4;
  }

  static int UpgradeFrameRate(int configured_frame_rate,
                              bool balanced = false) {
    // Balanced mode trades excess frame rate for spatial detail, accepting
    // the same 30 fps floor before and during a resolution upgrade.
    if (balanced) return kBalancedFrameRate;
    // Keep substantially more headroom than the downgrade floor before
    // probing a higher spatial rung. A stream that only just reaches the
    // downgrade floor at the lower resolution is very likely to fall below
    // the floor immediately after an upgrade. 28/30 at 30 fps and 55/60 at
    // 60 fps are both about 92%; scale that ratio for higher rates.
    return configured_frame_rate <= 30 ? 28 : (configured_frame_rate * 11) / 12;
  }

  static bool IsUpgradeFrameRateHealthy(int configured_frame_rate,
                                        int measured_frame_rate,
                                        bool balanced = false) {
    return measured_frame_rate >=
           UpgradeFrameRate(configured_frame_rate, balanced);
  }

  static int CaptureLimitedTolerance(int capture_frame_rate) {
    // Absorb 1-2 in-flight frames across window boundaries while scaling with
    // capture rate (5%, matching kEncodeQueueDropThresholdPercent) at high FPS.
    return std::max(2, capture_frame_rate / 20);
  }

  static int EffectiveUpgradeFrameRate(int configured_frame_rate,
                                       bool capture_ready,
                                       int capture_frame_rate,
                                       bool balanced = false) {
    const int nominal = UpgradeFrameRate(configured_frame_rate, balanced);
    if (!capture_ready || capture_frame_rate < kMinimumPacerAdmissionSamples ||
        capture_frame_rate >= configured_frame_rate) {
      return nominal;
    }
    const int capture_bar =
        std::max(1, std::min((capture_frame_rate * 11) / 12,
                             capture_frame_rate - 2));
    return std::min(nominal, capture_bar);
  }

  static size_t CountLowFrameRateWindows(
      int configured_frame_rate,
      const std::array<int, kLowFrameRateWindowCount>& frame_rates,
      size_t valid_window_count, bool balanced = false) {
    const size_t count =
        valid_window_count < frame_rates.size() ? valid_window_count
                                                 : frame_rates.size();
    const int minimum_frame_rate =
        MinimumFrameRate(configured_frame_rate, balanced);
    size_t low_window_count = 0;
    for (size_t i = 0; i < count; ++i) {
      if (frame_rates[i] < minimum_frame_rate) {
        ++low_window_count;
      }
    }
    return low_window_count;
  }

  static size_t CountEncoderLimitedLowFrameRateWindows(
      int configured_frame_rate,
      const std::array<int, kLowFrameRateWindowCount>& frame_rates,
      const std::array<bool, kLowFrameRateWindowCount>& capture_limited_windows,
      size_t valid_window_count, bool balanced = false) {
    const size_t count =
        valid_window_count < frame_rates.size() ? valid_window_count
                                                 : frame_rates.size();
    const int minimum_frame_rate =
        MinimumFrameRate(configured_frame_rate, balanced);
    size_t low_window_count = 0;
    for (size_t i = 0; i < count; ++i) {
      if (!capture_limited_windows[i] && frame_rates[i] < minimum_frame_rate) {
        ++low_window_count;
      }
    }
    return low_window_count;
  }

  static bool IsEncodedFrameRatePersistentlyLow(
      int configured_frame_rate,
      const std::array<int, kLowFrameRateWindowCount>& frame_rates,
      size_t valid_window_count, bool balanced = false) {
    return valid_window_count >= kLowFrameRateWindowCount &&
           CountLowFrameRateWindows(configured_frame_rate, frame_rates,
                                    valid_window_count,
                                    balanced) >= kLowFrameRateRequiredWindows;
  }

  static bool IsEncodedFrameRatePersistentlyLow(
      int configured_frame_rate,
      const std::array<int, kLowFrameRateWindowCount>& frame_rates,
      const std::array<bool, kLowFrameRateWindowCount>& capture_limited_windows,
      size_t valid_window_count, bool balanced = false) {
    if (valid_window_count < kLowFrameRateWindowCount) return false;
    const size_t latest =
        (valid_window_count < frame_rates.size() ? valid_window_count
                                                 : frame_rates.size()) -
        1;
    const int minimum_frame_rate =
        MinimumFrameRate(configured_frame_rate, balanced);
    // Once the latest window is either capture-limited or already back at or
    // above the floor, older low windows must not trigger a stale downgrade.
    if (capture_limited_windows[latest] ||
        frame_rates[latest] >= minimum_frame_rate) {
      return false;
    }
    return CountEncoderLimitedLowFrameRateWindows(
               configured_frame_rate, frame_rates, capture_limited_windows,
               valid_window_count, balanced) >= kLowFrameRateRequiredWindows;
  }

  static bool IsCaptureLimited(int configured_frame_rate,
                               bool admission_metrics_ready,
                               int capture_frame_rate, int encoded_frame_rate,
                               bool balanced = false) {
    // If encoding keeps up with a source slower than the downgrade floor,
    // reducing encoded dimensions cannot create the missing input frames.
    const int tolerance = CaptureLimitedTolerance(capture_frame_rate);
    return admission_metrics_ready && capture_frame_rate > 0 &&
           capture_frame_rate <
               MinimumFrameRate(configured_frame_rate, balanced) &&
           encoded_frame_rate + tolerance >= capture_frame_rate;
  }

  static bool ShouldDowngradeForFrameHealth(
      bool sustained_low_encoded_frame_rate, bool capture_limited,
      bool sustained_pacer_rejection, bool sustained_encode_queue_drop) {
    // Low capture FPS alone cannot be fixed by scaling after capture. Keep
    // responding to real queue/network pressure even when the source is slow.
    return (sustained_low_encoded_frame_rate && !capture_limited) ||
           sustained_pacer_rejection || sustained_encode_queue_drop;
  }

  static FrameHealthSignals EvaluateFrameHealth(
      int configured_frame_rate, bool encoded_frame_rate_persistently_low,
      bool admission_metrics_ready, int capture_frame_rate,
      uint64_t capture_samples, uint64_t pacer_rejected_samples,
      uint64_t encode_queue_dropped_samples, bool balanced = false) {
    const int minimum_frame_rate =
        MinimumFrameRate(configured_frame_rate, balanced);
    FrameHealthSignals signals;
    signals.encoded_frame_rate_low = encoded_frame_rate_persistently_low;
    signals.capture_frame_rate_low =
        admission_metrics_ready && capture_frame_rate < minimum_frame_rate;
    signals.pacer_rejection_high =
        admission_metrics_ready &&
        capture_samples >= kMinimumPacerAdmissionSamples &&
        pacer_rejected_samples * 100 >=
            capture_samples * kPacerRejectionThresholdPercent;
    signals.encode_queue_drop_high =
        admission_metrics_ready &&
        capture_samples >= kMinimumPacerAdmissionSamples &&
        encode_queue_dropped_samples * 100 >=
            capture_samples * kEncodeQueueDropThresholdPercent;
    return signals;
  }

  static bool IsFrameHealthPressureSustained(int64_t now_ms,
                                             int64_t pressure_since_ms) {
    return pressure_since_ms > 0 && now_ms >= pressure_since_ms &&
           now_ms - pressure_since_ms >= kFrameHealthSustainMs;
  }

  static bool IsStaticContentCandidate(bool is_screen_content, bool in_alr,
                                       float loss_rate, int64_t rtt_ms) {
    return is_screen_content && in_alr &&
           loss_rate <= kStaticContentMaxLossRate &&
           rtt_ms <= kStaticContentMaxRttMs;
  }

  static bool IsStaticContentNetworkCritical(float loss_rate, int64_t rtt_ms) {
    return loss_rate >= kStaticContentCriticalLossRate ||
           rtt_ms >= kStaticContentCriticalRttMs;
  }

  static bool IsBandwidthMappingStable(int64_t now_ms,
                                       int64_t candidate_since_ms) {
    return candidate_since_ms > 0 && now_ms >= candidate_since_ms &&
           now_ms - candidate_since_ms >= kBandwidthMappingStabilityMs;
  }

  static bool IsBandwidthStartupGraceElapsed(int64_t now_ms,
                                             int64_t source_started_ms) {
    return source_started_ms > 0 && now_ms >= source_started_ms &&
           now_ms - source_started_ms >= kBandwidthResolutionStartupGraceMs;
  }

  static bool IsMeaningfulBandwidthDownscale(int64_t current_area,
                                             int64_t target_area) {
    return current_area > 0 && target_area > 0 && target_area < current_area &&
           target_area * 100 <= current_area * kMeaningfulDownscaleAreaPercent;
  }

  static bool ShouldApplyBandwidthResolutionDowngrade(
      bool allow_spatial_downgrade, int64_t now_ms, int64_t source_started_ms,
      int64_t last_resolution_change_ms, int64_t current_area,
      int64_t target_area) {
    return allow_spatial_downgrade &&
           IsMeaningfulBandwidthDownscale(current_area, target_area) &&
           IsBandwidthStartupGraceElapsed(now_ms, source_started_ms) &&
           now_ms >= last_resolution_change_ms &&
           now_ms - last_resolution_change_ms >= kBandwidthResolutionCooldownMs;
  }

  // ---- D6a: dynamic FPS-cap degradation ladder ----
  //
  // At high refresh rates (above 60 fps) the first degradation axis should be
  // temporal, not spatial: halving the frame rate halves the encoder and
  // bitrate load while keeping razor-sharp native resolution — exactly the
  // tradeoff a screen share wants, because text legibility depends on pixels
  // far more than on the difference between 144 and 96 fps. The ladder below
  // is the pure, unit-testable policy; the transport owns the per-stream
  // state machine that consumes it.
  //
  // The rungs deliberately skip 144->120->96 first (small temporal sacrifice
  // for a large bitrate saving), then 60 as the universally smooth floor.
  // 48 exists as a final pre-resolution rung for modes that are willing to
  // trade still more smoothness for pixels (MaintainResolution / Balanced);
  // MaintainFrameRate never goes below 60 because crossing that line is a
  // spatial decision, not a temporal one.

  // Step-down hysteresis/cooldown: after a cap transition the measurement
  // window resets, so the cadence must not re-evaluate instantly. Step-down
  // is cheap (immediate bitrate relief) but must not flap; step-up is
  // expensive (it re-opens the throughput question) so it demands a longer
  // healthy hold and a longer cooldown after the last transition.
  static constexpr int64_t kFpsCapStepDownCooldownMs = 3000;
  static constexpr int64_t kFpsCapStepUpHoldMs = 4000;
  static constexpr int64_t kFpsCapStepUpCooldownMs = 8000;
  // The proactive bandwidth_headroom trade (spend fps to keep resolution) must
  // not fire while the initial bandwidth probe is still establishing the link's
  // capacity: the estimate is artificially low then, so trading fps would lock
  // in a low frame rate before native@full-fps has been attempted, and the
  // cadence/encoder reconfiguration mid-ramp destabilizes the stream. Probe
  // ramp completes in the first few seconds, so the trade stays frozen briefly.
  static constexpr int64_t kFpsCapBandwidthTradeStartupFreezeMs = 4000;

  // The intermediate ladder rungs below the configured cap. 0 terminates the
  // walk (no further temporal step is available — resolution must adapt).
  static int NextLowerFrameRateCap(int current_cap) {
    if (current_cap > 120) return 120;
    if (current_cap > 96) return 96;
    if (current_cap > 60) return 60;
    if (current_cap > 48) return 48;
    return 0;
  }

  // Walk back up toward the configured cap one rung at a time. The caller
  // passes the configured ceiling so the final step returns to the full
  // configured rate (which may be 144, 120, or any tier) rather than stopping
  // at the highest intermediate rung.
  static int NextHigherFrameRateCap(int current_cap, int configured_cap) {
    if (configured_cap <= current_cap) return 0;
    if (current_cap < 60) {
      // Below the 60 fps floor the first recovery step is back to 60.
      return std::min(60, configured_cap);
    }
    if (current_cap < 96) {
      return std::min(96, configured_cap);
    }
    if (current_cap < 120) {
      return std::min(120, configured_cap);
    }
    // At or above 120 there is no intermediate rung left: return straight to
    // the configured ceiling (e.g. 144).
    return configured_cap;
  }

  // The lowest cap a degradation preference is allowed to reach purely on the
  // temporal axis before resolution must take over. MaintainFrameRate treats
  // 60 as hard floor: below 60 the sacrifice is no longer "high smooth fps"
  // and resolution is the honest lever. Balanced and MaintainResolution
  // accept 48 as the last temporal rung because their users already chose
  // pixels over motion.
  static int FrameRateCapFloor(MiniRtcVideoDegradationPreference pref) {
    return pref == MiniRtcVideoDegradationPreference::MaintainFrameRate ? 60
                                                                        : 48;
  }

  // Whether the session should exhaust the temporal ladder before touching
  // spatial resolution. This is only meaningful for high-FPS sessions: at a
  // 60 fps configuration there is no temporal headroom to sacrifice, so
  // resolution adaptation behaves exactly as before.
  static bool IsFpsCapLadderRelevant(int configured_fps) {
    return configured_fps > 60;
  }

  // Whether a spatial downgrade should first step the FPS cap down instead.
  // Conditions:
  //  - high-FPS session (temporal headroom exists to sacrifice);
  //  - not capture-limited: if the source itself is starved, lowering the cap
  //    cannot create input frames and resolution adaptation is the only lever;
  //  - a lower rung exists AND that rung still respects the preference floor
  //    (MaintainFrameRate never steps below 60).
  static bool ShouldStepDownFpsCapBeforeResolution(
      int configured_fps, int current_cap,
      MiniRtcVideoDegradationPreference pref, bool capture_limited) {
    if (!IsFpsCapLadderRelevant(configured_fps)) return false;
    if (capture_limited) return false;
    const int next = NextLowerFrameRateCap(current_cap);
    if (next == 0) return false;
    return next >= FrameRateCapFloor(pref);
  }

  // Whether the cap may climb back one rung. Stepping up re-opens encoder
  // throughput and network load, so it requires the stream to be measurably
  // healthy (encoded rate at the current cap's upgrade bar) and is subject to
  // the longer hold/cooldown enforced by the transport.
  static bool ShouldStepUpFpsCap(int configured_fps, int current_cap) {
    if (!IsFpsCapLadderRelevant(configured_fps)) return false;
    return NextHigherFrameRateCap(current_cap, configured_fps) != 0;
  }

  // Whether bandwidth pressure may proactively spend frame rate to buy
  // pixels. MaintainFrameRate exists to keep the configured cadence: under a
  // bandwidth squeeze it must shrink resolution, not halve the frame rate and
  // then let the larger spatial rung pass the probe at the lowered bar.
  // Balanced and MaintainResolution users explicitly chose pixels over motion,
  // so the proactive temporal trade remains theirs.
  static bool ShouldTradeFpsCapForBandwidth(
      MiniRtcVideoDegradationPreference preference) {
    return preference != MiniRtcVideoDegradationPreference::MaintainFrameRate;
  }

  // Whether a cap step-up must wait for the spatial size to return to native.
  // That requirement protects pixel-priority modes from a bandwidth-driven
  // cap/fps ping-pong, but it is a ratchet for MaintainFrameRate: when the
  // link cannot afford native at any cap, the cap can never climb back even
  // though the encoder sustains the lower cadence. Frame-rate priority
  // recovers on encoder health alone; the reactive frame-health ladder still
  // steps it down again if the higher cadence cannot be held.
  static bool FpsCapStepUpNeedsNativeResolution(
      MiniRtcVideoDegradationPreference preference) {
    return preference != MiniRtcVideoDegradationPreference::MaintainFrameRate;
  }

  // Env kill-switch resolution, kept as a pure function of the raw value so
  // the exact parsing contract is unit-testable. Default on; MINIRTC_FPS_CAP_LADDER=0
  // reverts to the static max_frame_rate behavior for exact A/B measurement.
  static bool IsFpsCapLadderEnabled(const char* env_value) {
    if (!env_value) return true;
    return !(env_value[0] == '0' && env_value[1] == '\0');
  }

  // Read the process environment once. Kept separate so tests inject the raw
  // string through IsFpsCapLadderEnabled without mutating the environment.
  static bool IsFpsCapLadderEnabledFromEnv() {
    return IsFpsCapLadderEnabled(std::getenv("MINIRTC_FPS_CAP_LADDER"));
  }

  // Encoder-throughput ceiling re-probe decisions. The ceiling is a learned
  // hardware property, but a transient overload can produce the same evidence,
  // so the transport re-examines it with an exponential backoff instead of
  // treating it as permanent for the session. Keep the three pure decisions
  // here so the backoff/gating contract can be unit tested without an ICE
  // transport.

  // An upgrade-probe target is blocked by the ceiling when its area exceeds
  // the largest size still considered safe — the rung below the failed size,
  // remembered as the ceiling's base area. This boundary is exact, not a
  // fixed fraction of the failed size: the even-sizing ladder produces a
  // given rung with small rounding variation (the re-probe of the rung that
  // just failed can come back a couple of pixels narrower, e.g. 1456x946 vs
  // the remembered 1458x946), so a strict target_area >= ceiling comparison
  // lets the re-probe slip just below the ceiling, bypass the backoff gate
  // entirely, and re-fire on the short ordinary-upgrade cadence — the
  // permanent undamped oscillation seen at 4K@144. A fixed-ratio threshold
  // (e.g. 7/8 of the ceiling area) cannot fix that in general, because the
  // ladder step is not a constant ratio: it compresses where the top rung is
  // clamped at the source or a quality cap, and where the bottom rung is
  // clamped at the smallest bitrate-limit size. At those compressed steps a
  // fixed fraction either swallows the genuinely lower rung (blocking a size
  // that is safe) or misses the step back up (letting the probe escape). The
  // rung below the failed size is the exact boundary in every case: the
  // failed rung and all its rounding variants exceed it, and every rung at or
  // below it is free to run.
  static bool IsBlockedByEncoderThroughputCeiling(int64_t target_area,
                                                  int64_t ceiling_base_area) {
    return ceiling_base_area > 0 && target_area > ceiling_base_area;
  }

  // A blocked target may still launch as a re-probe once the backoff deadline
  // has passed.
  static bool IsEncoderThroughputReprobeDue(int64_t now_ms,
                                            int64_t reprobe_ms) {
    return reprobe_ms > 0 && now_ms >= reprobe_ms;
  }

  // Re-probing into a still-saturated encoder re-measures the overload it
  // already lives in and costs a sub-second degraded probe for nothing (the
  // conclusive-failure window is kProbeFrameRateFailureWindowMs). Saturation
  // defers the deadline rather than advancing the ladder, because a probe that
  // never ran is not evidence about capacity.
  static bool IsEncoderSaturated(bool sustained_encode_backlog,
                                 bool sustained_severe_encode_backlog,
                                 bool sustained_critical_encode_backlog,
                                 bool startup_critical_encode_backlog,
                                 bool sustained_high_encode_queue_drop,
                                 bool encoded_frame_rate_ready,
                                 int measured_encoded_frame_rate,
                                 int minimum_upgrade_frame_rate) {
    return sustained_encode_backlog || sustained_severe_encode_backlog ||
           sustained_critical_encode_backlog ||
           startup_critical_encode_backlog || sustained_high_encode_queue_drop ||
           (encoded_frame_rate_ready &&
            measured_encoded_frame_rate < minimum_upgrade_frame_rate);
  }

  // Resolution upgrade-probe lifecycle decisions, kept pure so the verdict
  // contract can be unit tested without an ICE transport.

  // The encoded dimensions a probe target actually produces end to end. The
  // transport clamps every adaptation target with FitVideoResolution before
  // scaling, re-deriving the scale from the source and re-rounding to even
  // (video_resolution_limit.h). A ladder rung such as 2242x1456 therefore
  // reaches the encoder as 2240x1456, NOT the rung value itself. The probe
  // measurement must compare the encoder output against this fitted size:
  // comparing against the raw rung never matches, the measurement never
  // starts, and the probe can only end on the resolution-not-applied timeout
  // (kUpgradeProbeInputWaitMs), which is what made every failed probe cost
  // ~5 s regardless of how quickly the frame rate collapse was conclusive.
  static std::pair<int, int> ProbeEncodedSize(int source_width,
                                              int source_height,
                                              int probe_target_width,
                                              int probe_target_height) {
    return FitVideoResolution(source_width, source_height, probe_target_width,
                              probe_target_height);
  }

  // An encoded frame belongs to the probe measurement when it is produced at
  // the size the probe target actually reaches end to end.
  static bool IsProbeEncodedFrame(int source_width, int source_height,
                                  int probe_target_width,
                                  int probe_target_height, int encoded_width,
                                  int encoded_height) {
    const auto fitted =
        ProbeEncodedSize(source_width, source_height, probe_target_width,
                         probe_target_height);
    return fitted.first > 0 && encoded_width == fitted.first &&
           encoded_height == fitted.second;
  }

  // Frame rate a probe measures over its window, rounding half up. Returns 0
  // before the measurement has started.
  static int ProbeMeasuredFrameRate(int64_t sample_count,
                                    int64_t probe_duration_ms) {
    if (probe_duration_ms <= 0) return 0;
    return static_cast<int>(
        (sample_count * 1000 + probe_duration_ms / 2) / probe_duration_ms);
  }

  // The minimum frame-rate evidence window before a probe may be declared
  // failed. This is deliberately much shorter than the success/acceptance
  // window, and it is NOT a relaxation of the success criteria: acceptance
  // still requires the full measurement window. The asymmetry is sound because
  // of how the measurement is started. The measurement clock starts only when
  // the encoder produces its first frame at the new size — a keyframe — so the
  // reconfigure and keyframe stall at probe start are entirely BEFORE the
  // window and never enter the rate statistics. Every frame inside the window
  // is a steady-state delta frame. A healthy encoder therefore has no reason
  // to sit below the upgrade bar for a sustained stretch of the window: if it
  // can sustain the bar it is above it within a frame or two of the keyframe,
  // and a shortfall that persists for half a second of clean delta-frame
  // production is the encoder's real capacity, not a transient. Waiting longer
  // only re-measures the same incapacity while the output stays degraded.
  static constexpr int64_t kProbeFrameRateFailureWindowMs = 500;

  // Whether a probe whose measurement is underway has conclusively failed on
  // frame rate. The reconfigure/keyframe blip cannot be miscounted because it
  // is before the measurement window (see above). Inside the window the
  // shortfall is conclusive once kProbeFrameRateFailureWindowMs of clean
  // delta-frame production has elapsed below the bar; a marginal probe at or
  // above the bar never trips this and runs its full measurement before being
  // accepted, so the success criteria are unchanged.
  static bool IsProbeFrameRateConclusivelyLow(int64_t probe_duration_ms,
                                              bool insufficient_capture,
                                              int probe_frame_rate,
                                              int minimum_upgrade_frame_rate) {
    return probe_duration_ms >= kProbeFrameRateFailureWindowMs &&
           !insufficient_capture &&
           probe_frame_rate < minimum_upgrade_frame_rate;
  }

  // First-session hardware encoder/capture spin-up (VideoToolbox/NVENC/SCK) can
  // briefly exceed the 100 ms queue threshold while the driver warms up. Keep
  // startup critical backlog armed only after this cold-start window elapses.
  static constexpr int64_t kEncoderColdStartGraceMs = 2000;

  static bool InEncoderColdStartGrace(int64_t now_ms, int64_t initialized_ms) {
    return initialized_ms > 0 && now_ms >= initialized_ms &&
           now_ms - initialized_ms < kEncoderColdStartGraceMs;
  }

  // Only sustained post-calibration encoder overload proves a hardware ceiling.
  // Uncalibrated startup spikes (!encoded_frame_rate_ready) must never latch
  // the 30s->60s->120s re-probe backoff ladder.
  static bool ShouldLatchEncoderThroughputCeiling(
      bool sustained_encode_backlog, bool sustained_high_encode_queue_drop,
      bool encoded_frame_rate_ready, bool capture_limited) {
    return encoded_frame_rate_ready && !capture_limited &&
           (sustained_encode_backlog || sustained_high_encode_queue_drop);
  }
};

} // namespace minirtc

#endif
