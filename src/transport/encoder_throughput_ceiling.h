/*
 * Copyright (c) 2026 Farlink contributors
 *
 * SPDX-License-Identifier: LGPL-3.0-only
 */

#ifndef _ENCODER_THROUGHPUT_CEILING_H_
#define _ENCODER_THROUGHPUT_CEILING_H_

#include <algorithm>
#include <cstdint>

namespace minirtc {

// Encoder-throughput ceiling learned by operating at a resolution. A failed
// upgrade probe or an encode-path downgrade at (width,height) proves the
// encoder could not sustain the configured frame rate there at that moment.
// Hardware capacity is mostly static, but a ceiling learned during a
// transient (thermal spike, another application's encode burst, a UI
// animation) must not pin the session at half resolution forever: the
// transport re-probes the ceiling with an exponential backoff
// (30s -> 60s -> 120s, capped) using the ordinary upgrade-probe machinery.
// A failed probe rolls back once its measured frame rate is conclusively
// below the upgrade bar: the measurement starts after the first key frame at
// the trial size, so the reconfigure/keyframe stall never counts as evidence,
// and a sustained shortfall is conclusive after
// VideoAdaptationPolicy::kProbeFrameRateFailureWindowMs (500 ms) of clean
// measurement. The end-to-end degraded cost of one failed probe is therefore
// roughly the encoder apply latency (~70 ms) plus that half-second window —
// well under a second of degraded frame rate, not the several seconds the
// resolution-not-applied timeout used to cost when the probe target never
// matched the fitted encode size. A successful re-probe clears the ceiling
// and resets the backoff; the backoff also resets when the source geometry or
// encoder configuration changes. While the encoder is saturated no re-probe
// launches and the backoff deadline is pushed out, so a permanently slow
// encoder pays at most one sub-second degraded probe per backoff interval.
//
// The pure state machine lives here, separate from the transport controller,
// so the backoff/gating contract can be unit tested without an ICE transport.
class EncoderThroughputCeiling {
 public:
  static constexpr int64_t kReprobeBaseMs = 30000;
  static constexpr int kReprobeMaxStep = 2;

  // Maximum backoff interval in milliseconds (base << max step). A permanently
  // slow encoder is re-examined at most once per this interval.
  static constexpr int64_t kReprobeMaxBackoffMs = kReprobeBaseMs << kReprobeMaxStep;

  bool IsSet() const { return width > 0; }

  int Width() const { return width; }
  int Height() const { return height; }
  int Fps() const { return fps; }
  // The largest output area still considered safe: probes at or below this
  // area are not blocked by the ceiling. This is the rung below the failed
  // size — the size the stream rolled back to (probe failure) or downgraded
  // to (saturation downgrade) — not a fixed fraction of the failed size. A
  // fixed fraction cannot separate the even-rounding variants of the failed
  // rung (~epsilon smaller) from genuinely smaller adjacent rungs where the
  // ladder step compresses at the floor or a quality cap; the rung below is
  // the exact boundary in every case.
  int64_t BaseArea() const { return base_area; }
  int64_t ReprobeMs() const { return reprobe_ms; }
  int ReprobeStep() const { return reprobe_step; }

  // Record ceiling evidence. Called when a probe fails or the encode path
  // downgrades out of encoder saturation. `base_width`/`base_height` are the
  // largest size still considered safe — the rung the stream rolled back to
  // (probe failure) or downgraded to (saturation downgrade); pass 0,0 when
  // unknown, which conservatively treats the failed size itself as the safe
  // boundary. Fresh evidence (no ceiling was set) arms the re-probe backoff
  // at the shortest interval. Re-learning while a ceiling is already set
  // updates the remembered sizes but leaves the backoff ladder alone: the
  // ladder counts consecutive failed re-probes of the same hardware
  // constraint, so replacing the evidence must not restart it — otherwise
  // every failed re-probe would re-arm the shortest backoff and the cap
  // would never be reached.
  void Set(int w, int h, int base_width, int base_height, int encoded_fps,
           int64_t now_ms) {
    const bool fresh = width == 0;
    width = w;
    height = h;
    fps = encoded_fps;
    base_area = base_width > 0 && base_height > 0
                    ? static_cast<int64_t>(base_width) * base_height
                    : static_cast<int64_t>(w) * h;
    if (fresh) {
      reprobe_step = 0;
      reprobe_ms = now_ms + kReprobeBaseMs;
    }
  }

  // Clear the ceiling and reset the backoff ladder. Called on a successful
  // re-probe at or above the ceiling, on a source-geometry change, and on an
  // encoder/settings reconfiguration.
  void Clear() {
    width = 0;
    height = 0;
    fps = 0;
    base_area = 0;
    reprobe_ms = 0;
    reprobe_step = 0;
  }

  // Advance the re-probe backoff after a failed trial at or above the
  // ceiling. The ladder doubles per failure and is capped so a permanently
  // slow encoder is re-examined at most once per kReprobeMaxBackoffMs.
  // Returns the backoff interval just scheduled.
  int64_t BackoffReprobe(int64_t now_ms) {
    reprobe_step = std::min(reprobe_step + 1, kReprobeMaxStep);
    const int64_t backoff_ms = kReprobeBaseMs << reprobe_step;
    reprobe_ms = now_ms + backoff_ms;
    return backoff_ms;
  }

  // While the encoder is saturated a re-probe would only re-measure the
  // overload it already lives in. Defer the deadline by one full backoff step
  // so the next trial happens after the pressure has had a chance to clear,
  // without advancing the ladder: the probe never ran, so this is not
  // evidence about capacity.
  void DeferReprobe(int64_t now_ms) {
    const int64_t backoff_ms = kReprobeBaseMs << reprobe_step;
    reprobe_ms = std::max(reprobe_ms, now_ms + backoff_ms);
  }

 private:
  int width = 0;
  int height = 0;
  int fps = 0;
  // Largest output area still considered safe; see BaseArea().
  int64_t base_area = 0;
  // Absolute deadline for the next ceiling re-probe and the exponential
  // backoff ladder index. Zero deadline when no ceiling is set.
  int64_t reprobe_ms = 0;
  int reprobe_step = 0;
};

}  // namespace minirtc

#endif
