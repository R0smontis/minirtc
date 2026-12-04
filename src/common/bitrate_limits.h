#ifndef MINIRTC_BITRATE_LIMITS_H_
#define MINIRTC_BITRATE_LIMITS_H_

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <string_view>

namespace minirtc {

// D2 high-bitrate ceiling: 80 Mbps network / 100 Mbps encoder. The previous
// 20/30 Mbps ceiling predates the adaptive playout buffer (D4), the 4 MiB UDP
// socket buffers (D7a) and the fps-cap ladder (D6a) that make high-rate
// operation safe; it capped crisp 4K60/144fps and HEVC 4:4:4 10-bit sessions
// well below what a clean LAN or fast WAN can carry. The cap is a *ceiling*,
// not a target: congestion control still discovers the real path capacity, so
// constrained links are unaffected.
inline constexpr int kDefaultMaxNetworkBitrateBps = 80'000'000;
inline constexpr int kDefaultMaxEncoderBitrateBps = 100'000'000;
inline constexpr int kMaxCustomBitrateBps = 500'000'000;
inline constexpr int kMaxEncoderOvershootPercent = 50;
// Runtime cap override so an exact A/B of e.g. 20M vs 80M can run against the
// same binary: when MINIRTC_MAX_NETWORK_BITRATE_BPS /
// MINIRTC_MAX_ENCODER_BITRATE_BPS parses as an integer in [1M, 500M] it
// replaces the compile-time ceiling entirely — 20M reproduces the pre-D2
// control arm, higher values buy experiment headroom. Unset, empty, or
// out-of-range values keep the compile-time default. The result is cached at
// first use so every consumer agrees on one value for the process lifetime.
inline int ParseBitrateCapEnv(const char* value, int fallback) {
  if (!value || !*value) return fallback;
  int bps = 0;
  const std::string_view view(value);
  const auto result =
      std::from_chars(view.data(), view.data() + view.size(), bps);
  if (result.ec != std::errc{} || result.ptr != view.data() + view.size() ||
      bps < 1'000'000 || bps > 500'000'000) {
    return fallback;
  }
  return bps;
}

inline bool HasValidBitrateCapEnv(const char* value) {
  if (!value || !*value) return false;
  int bps = 0;
  const std::string_view view(value);
  const auto result =
      std::from_chars(view.data(), view.data() + view.size(), bps);
  return result.ec == std::errc{} && result.ptr == view.data() + view.size() &&
         bps >= 1'000'000 && bps <= kMaxCustomBitrateBps;
}

inline bool HasNetworkBitrateCapEnvOverride() {
  static const bool overridden =
      HasValidBitrateCapEnv(std::getenv("MINIRTC_MAX_NETWORK_BITRATE_BPS"));
  return overridden;
}

inline bool HasEncoderBitrateCapEnvOverride() {
  static const bool overridden =
      HasValidBitrateCapEnv(std::getenv("MINIRTC_MAX_ENCODER_BITRATE_BPS"));
  return overridden;
}

inline int MaxNetworkBitrateCap() {
  static const int cap = ParseBitrateCapEnv(
      std::getenv("MINIRTC_MAX_NETWORK_BITRATE_BPS"),
      kDefaultMaxNetworkBitrateBps);
  return cap;
}

inline int MaxEncoderBitrateCap() {
  static const int cap = ParseBitrateCapEnv(
      std::getenv("MINIRTC_MAX_ENCODER_BITRATE_BPS"),
      kDefaultMaxEncoderBitrateBps);
  return cap;
}

// Clamps an application-requested video bitrate ceiling. An explicit process
// env override keeps precedence for A/B experiments; otherwise custom ceilings
// up to kMaxCustomBitrateBps (500 Mbps) are honored end-to-end.
inline int ClampRequestedBitrateLimit(int requested_bps) {
  if (requested_bps <= 0) return 0;
  const int hard_cap = HasNetworkBitrateCapEnvOverride()
                           ? MaxNetworkBitrateCap()
                           : std::max(MaxNetworkBitrateCap(), kMaxCustomBitrateBps);
  return std::min(requested_bps, hard_cap);
}

// Resolves the encoder bitrate cap for the active session limit so custom
// bitrates above the default 100 Mbps ceiling reach the encoder without
// silently clamping.
inline int EffectiveEncoderBitrateCap(int active_limit_bps) {
  const int base = MaxEncoderBitrateCap();
  if (active_limit_bps <= base || HasEncoderBitrateCapEnvOverride()) {
    return base;
  }
  return std::min(active_limit_bps, kMaxCustomBitrateBps);
}
struct StartingBitrates {
  // 8 Mbps with probing enabled is the measured-safe direct start on the
  // Wave-2+3 stack: on a constrained 4 Mbps / 30 ms / 20 ms-jitter / 1%-loss
  // WAN it matches or beats the retired 2.5 Mbps start on every aggregate
  // metric (wan/D2_BITRATE_AB.md cell 3), because the estimate corrects
  // within the first feedback rounds and the D4 playout buffer absorbs the
  // transient — while a low start strands the opening seconds of a fast-LAN
  // session at needlessly low quality. The relay start stays conservative:
  // relay paths are the capacity-constrained ones by design.
  int direct_bps = 8'000'000;
  int relay_bps = 1'500'000;

  static bool IsValid(int bps) {
    return bps >= 300'000 && bps <= MaxNetworkBitrateCap();
  }

  static StartingBitrates Normalize(int direct_bps, int relay_bps) {
    StartingBitrates rates;
    if (IsValid(direct_bps)) rates.direct_bps = direct_bps;
    if (IsValid(relay_bps)) rates.relay_bps = relay_bps;
    return rates;
  }

  static int Parse(std::string_view value, int fallback) {
    if (value.empty()) return fallback;
    int bps = 0;
    const auto result =
        std::from_chars(value.data(), value.data() + value.size(), bps);
    return result.ec == std::errc{} &&
                   result.ptr == value.data() + value.size() && IsValid(bps)
               ? bps : fallback;
  }
};

inline int ClampEncoderTargetBitrate(int bitrate, int max_bitrate) {
  return std::min(bitrate, max_bitrate);
}

inline int EncoderPeakBitrate(int target_bitrate, int max_bitrate) {
  const int64_t peak_bitrate =
      static_cast<int64_t>(target_bitrate) *
      (100 + kMaxEncoderOvershootPercent) / 100;
  return static_cast<int>(
      std::min<int64_t>(peak_bitrate, static_cast<int64_t>(max_bitrate)));
}

inline int EncoderOvershootPercent(int target_bitrate, int max_bitrate) {
  if (target_bitrate <= 0 || target_bitrate >= max_bitrate) {
    return 0;
  }
  const int64_t allowed_percent =
      static_cast<int64_t>(max_bitrate - target_bitrate) * 100 /
      target_bitrate;
  return static_cast<int>(std::min<int64_t>(
      allowed_percent, static_cast<int64_t>(kMaxEncoderOvershootPercent)));
}

}  // namespace minirtc

#endif  // MINIRTC_BITRATE_LIMITS_H_
