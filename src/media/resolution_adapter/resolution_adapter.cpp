#include "resolution_adapter.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include "libyuv.h"
#include "log.h"
#include "nv12_scaler.h"

namespace minirtc {
namespace {
// Standard resolution tiers, ordered from lowest to highest pixel count.
// These define the discrete "steps" the adaptive algorithm moves between;
// actual encoded dimensions are aspect-ratio-corrected in GetResolution().
constexpr std::pair<int, int> kResolutionSteps[] = {
    {320, 180},    // 180p
    {480, 270},    // 270p
    {640, 360},    // 360p
    {960, 540},    // 540p
    {1280, 720},   // 720p
    {1920, 1080},  // 1080p
    {2560, 1440},  // 1440p
    {3840, 2160},  // 4K
};

// Screen-content model: bitrate = coefficient * pixels.
//
// At 30 fps the coefficient is calibrated for sharp H.264 desktop text:
//   720p  -> ~2.5 Mbps | 1080p -> ~5.6 Mbps
//   1440p -> ~10 Mbps  | 4K    -> ~22 Mbps
// Frame-rate scaling uses sqrt(fps / 30): temporal prediction means 60 fps
// does not require exactly twice the bitrate, while still giving it enough
// headroom to avoid spending the extra frames on coarse quantization.
constexpr float kBitrateAlpha = 1.0f;
constexpr float kBitrateCoeff30Fps = 2.70f;
constexpr float kReferenceFrameRate = 30.0f;
// Reserve media-pipeline headroom when every captured frame matters. Without
// this margin, normal throughput variance keeps the pipeline on the edge of
// its budget and the input queue has to discard frames to stay bounded.
constexpr float kMaintainFrameRateHeadroom = 1.25f;
// Balanced mode keeps part of the temporal headroom while still allowing a
// higher spatial ceiling than frame-rate priority. This is the multiplicative
// midpoint between quality's 1.0 and frame-rate priority's 1.25 headroom.
constexpr float kBalancedHeadroom = 1.12f;
constexpr float kLegacyBitrateAlpha = 0.822f;
constexpr float kLegacyBitrateCoeff = 10.025f;

// Fraction of min_bitrate used as the minimum-start threshold.
// Lower values allow the encoder to attempt a resolution sooner.
constexpr float kStartRatio = 0.60f;

// Fraction of min_bitrate used as the upgrade ceiling.
// When available bitrate exceeds this level the next tier becomes a candidate.
constexpr float kMaxRatio = 1.60f;

constexpr float kDownscaleStep = 0.88f;
// Make one successful recovery probe roughly undo one downgrade instead of
// jumping across multiple spatial steps at once.
constexpr float kUpscaleStep = 1.0f / kDownscaleStep;

int64_t ClampI64(int64_t value, int64_t min_v, int64_t max_v);

// Maximum aspect-ratio distortion the ladder may introduce when snapping a
// strict-aspect size onto the hardware encoder's fast alignment grid. The
// fast path requires height % 16 == 0 (measured: VideoToolbox HEVC on Apple
// silicon encodes aligned sizes 1.5-2.5x faster than unaligned ones of the
// same pixel count, because the CTU pipeline stalls on partial rows). 1%
// distortion is below the visible threshold for desktop content and small
// enough that no client-side aspect correction is needed.
constexpr double kMaxAspectError = 0.01;

// Hardware alignment grid for the fast encode path. Widths in practice are
// always even and the horizontal direction does not show the partial-row
// penalty, so only the vertical dimension is aligned here.
constexpr int kEncodeAlignH = 16;

// Aspect-preserving resize onto the encoder's fast alignment grid. Given a
// target pixel area, find even (w, h) with h % kEncodeAlignH == 0 minimizing
// aspect error against the source, preferring the largest area not exceeding
// the target. Returns false when no aligned size within kMaxAspectError fits
// the [min_area, max_area] window; the caller then falls back to even-only
// sizing. Rationale: strict-gcd sizing collapses to just k=2 and k=4 rungs
// for sources like 3024x1964 (756:491 units), so the ladder physically could
// not stop at any intermediate size; this function unlocks the intermediate
// ladder while also landing on the encoder's fast alignment.
bool BuildAlignedAspectResolution(int src_w, int src_h, int64_t target_area,
                                  int64_t min_area, int64_t max_area,
                                  int* out_w, int* out_h) {
  if (!out_w || !out_h || src_w <= 0 || src_h <= 0 || min_area <= 0 ||
      min_area > max_area) {
    return false;
  }
  const double src_ratio = static_cast<double>(src_w) / src_h;
  const int64_t clamped_target = ClampI64(target_area, min_area, max_area);

  // The native source size always wins when it fits the window: scaling to a
  // near-native aligned size (3006x1952 for a 3024x1964 source) would cost
  // the scaler work and a generation of encoder reconfiguration for zero
  // perceptible gain, and adaptation must be able to express "full source"
  // exactly. Native is by definition aspect-exact regardless of alignment.
  const int64_t native_area = static_cast<int64_t>(src_w) * src_h;
  if (native_area >= min_area && native_area <= max_area &&
      clamped_target >= native_area) {
    *out_w = src_w;
    *out_h = src_h;
    return true;
  }

  // Search aligned heights whose aspect-matched width lands the area inside
  // the window. The height range is bounded by the area window and the
  // narrowest/widest sane aspect (the error budget constrains it much
  // earlier), so this loop is small: at most ~100 iterations for a 4K source.
  int best_w = 0, best_h = 0;
  double best_err = kMaxAspectError;
  int64_t best_area = -1;
  const int64_t h_lo = std::max<int64_t>(
      kEncodeAlignH,
      static_cast<int64_t>(std::sqrt(static_cast<double>(min_area) /
                                     (src_ratio * (1.0 + kMaxAspectError)))) -
          kEncodeAlignH);
  const int64_t h_hi = static_cast<int64_t>(
      std::sqrt(static_cast<double>(max_area) /
                (src_ratio * (1.0 - kMaxAspectError))) +
      kEncodeAlignH);
  for (int64_t h = (h_lo / kEncodeAlignH) * kEncodeAlignH; h <= h_hi;
       h += kEncodeAlignH) {
    if (h <= 0) continue;
    // Closest even width at the exact source aspect for this height.
    int64_t w = static_cast<int64_t>(std::llround(src_ratio * h)) & ~1LL;
    if (w < 2) continue;
    const int64_t area = w * h;
    if (area < min_area || area > max_area) continue;
    const double err =
        std::fabs(static_cast<double>(w) / h - src_ratio) / src_ratio;
    if (err > kMaxAspectError) continue;
    // Prefer the area closest to the adaptation target, breaking ties toward
    // the smaller aspect error and then the larger area. Ordering area first
    // is what makes the ladder walk in the intended 0.88x steps: ordering by
    // aspect error instead jumps to whichever size happens to quantize exactly
    // (1552x1008 err 0.002% at 1.56Mpx) even when the target was 2.2Mpx, so a
    // single downgrade step skipped every usable intermediate rung and the
    // stream collapsed from a borderline 2.8Mpx straight to a needlessly small
    // picture. All candidates already satisfy err <= kMaxAspectError, so no
    // fidelity is lost by prioritizing the target area.
    const bool better =
        best_area < 0 ||
        std::llabs(area - clamped_target) <
            std::llabs(best_area - clamped_target) - 1 ||
        (std::llabs(area - clamped_target) <=
             std::llabs(best_area - clamped_target) + 1 &&
         err < best_err - 1e-9) ||
        (std::llabs(area - clamped_target) <=
             std::llabs(best_area - clamped_target) + 1 &&
         std::fabs(err - best_err) <= 1e-9 && area > best_area);
    if (better) {
      best_err = err;
      best_area = area;
      best_w = static_cast<int>(w);
      best_h = static_cast<int>(h);
    }
  }
  if (best_area < 0) return false;
  *out_w = best_w;
  *out_h = best_h;
  return true;
}

// Even-only aspect resize used as fallback when no aligned size fits the
// window within the aspect-error budget (tiny sources, extreme ratios).
// Maximizes aspect fidelity without alignment constraints.
bool BuildEvenAspectResolution(int src_w, int src_h, int64_t target_area,
                               int64_t min_area, int64_t max_area, int* out_w,
                               int* out_h) {
  if (!out_w || !out_h || src_w <= 0 || src_h <= 0) return false;
  const double scale = std::sqrt(static_cast<double>(ClampI64(
                                     target_area, min_area, max_area)) /
                                 (static_cast<double>(src_w) * src_h));
  int w = static_cast<int>(std::llround(src_w * scale)) & ~1;
  int h = static_cast<int>(std::llround(src_h * scale)) & ~1;
  if (w < 2 || h < 2) return false;
  // Clamp back inside the window if rounding pushed the area out.
  while (static_cast<int64_t>(w) * h > max_area && w > 2 && h > 2) {
    if (w >= h) w -= 2; else h -= 2;
  }
  if (static_cast<int64_t>(w) * h < min_area) return false;
  *out_w = w;
  *out_h = h;
  return true;
}

// Re-fit a ladder-chosen target onto the encoder's fast grid after clamping.
// FitVideoResolution clamps adaptation targets against the viewport with
// even-only rounding, which silently strips the height%16 alignment the
// ladder paid aspect error to buy (2094x1360 became 2094x1358 end-to-end —
// the unaligned size costs ~1.5x encode time). This helper re-runs the
// aligned search in a small neighborhood around the clamped area, falling
// back to the clamped size itself when nothing aligned is nearby, so the
// pipeline keeps the fast path whenever the ladder selected it.
std::pair<int, int> RefitEncodeAlignedImpl(int src_w, int src_h, int clamped_w,
                                           int clamped_h) {
  if (clamped_w <= 0 || clamped_h <= 0 || src_w <= 0 || src_h <= 0) {
    return {clamped_w, clamped_h};
  }
  // Already aligned: nothing to do. This includes the native resolution.
  if (clamped_h % kEncodeAlignH == 0) {
    return {clamped_w, clamped_h};
  }
  const int64_t area = static_cast<int64_t>(clamped_w) * clamped_h;
  // Search a window of ±12% around the clamped area; larger deviations would
  // defeat the adaptation decision that produced this target.
  const int64_t min_area = static_cast<int64_t>(area * 88 / 100);
  const int64_t max_area = static_cast<int64_t>(area * 112 / 100);
  int out_w = 0, out_h = 0;
  if (BuildAlignedAspectResolution(src_w, src_h, area, min_area, max_area,
                                   &out_w, &out_h)) {
    return {out_w, out_h};
  }
  return {clamped_w, clamped_h};
}

libyuv::FilterMode ScaleFilterForContent(MiniRtcVideoContentType content_type) {
  return content_type == MiniRtcVideoContentType::ScreenContent
             ? libyuv::kFilterBox
             : libyuv::kFilterLinear;
}

int64_t ClampI64(int64_t value, int64_t min_v, int64_t max_v) {
  if (value < min_v) {
    return min_v;
  }
  if (value > max_v) {
    return max_v;
  }
  return value;
}

int SnapDownToMultiple(int value, int step) {
  if (step <= 1) {
    return value;
  }
  return value - (value % step);
}

int SnapUpToMultiple(int value, int step) {
  if (step <= 1) {
    return value;
  }
  return ((value + step - 1) / step) * step;
}

int ClampInt(int value, int min_v, int max_v) {
  if (value < min_v) {
    return min_v;
  }
  if (value > max_v) {
    return max_v;
  }
  return value;
}

bool BuildStrictAspectResolution(int src_w, int src_h, int64_t target_area,
                                 int min_area, int max_area, int* out_w,
                                 int* out_h) {
  if (!out_w || !out_h || src_w <= 0 || src_h <= 0 || min_area <= 0 ||
      max_area <= 0 || min_area > max_area) {
    return false;
  }

  const int gcd_wh = std::gcd(src_w, src_h);
  const int unit_w = src_w / gcd_wh;
  const int unit_h = src_h / gcd_wh;
  const int64_t unit_area = static_cast<int64_t>(unit_w) * unit_h;
  if (unit_area <= 0) {
    return false;
  }

  // NV12 requires even dimensions. Keep strict aspect ratio by forcing
  // the scaling factor k to be a multiple that makes both w/h even.
  const int k_step = (unit_w % 2 != 0 || unit_h % 2 != 0) ? 2 : 1;

  const int64_t clamped_target_area =
      ClampI64(target_area, static_cast<int64_t>(min_area),
               static_cast<int64_t>(max_area));

  int min_k = static_cast<int>(std::ceil(std::sqrt(
      static_cast<double>(min_area) / static_cast<double>(unit_area))));
  int max_k = static_cast<int>(std::floor(std::sqrt(
      static_cast<double>(max_area) / static_cast<double>(unit_area))));

  min_k = std::max(1, SnapUpToMultiple(min_k, k_step));
  max_k = SnapDownToMultiple(max_k, k_step);
  if (max_k < min_k) {
    return false;
  }

  int ideal_k = static_cast<int>(
      std::round(std::sqrt(static_cast<double>(clamped_target_area) /
                           static_cast<double>(unit_area))));
  ideal_k = ClampInt(ideal_k, min_k, max_k);

  int k_down = SnapDownToMultiple(ideal_k, k_step);
  int k_up = SnapUpToMultiple(ideal_k, k_step);
  if (k_down < min_k) {
    k_down = min_k;
  }
  if (k_up > max_k) {
    k_up = max_k;
  }

  auto area_from_k = [&](int k) -> int64_t {
    return static_cast<int64_t>(unit_area) * k * k;
  };

  int chosen_k = k_down;
  if (k_up >= min_k && k_up <= max_k) {
    int64_t down_diff = std::llabs(area_from_k(k_down) -
                                   static_cast<int64_t>(clamped_target_area));
    int64_t up_diff = std::llabs(area_from_k(k_up) -
                                 static_cast<int64_t>(clamped_target_area));
    if (up_diff < down_diff) {
      chosen_k = k_up;
    }
  }

  *out_w = unit_w * chosen_k;
  *out_h = unit_h * chosen_k;
  return (*out_w > 0 && *out_h > 0);
}
}  // namespace

ResolutionAdapter::ResolutionAdapter(MiniRtcVideoQuality video_quality,
                                     int video_frame_rate,
                                     MiniRtcVideoContentType video_content_type,
                                     MiniRtcVideoDegradationPreference
                                         video_degradation_preference)
    : video_quality_(video_quality),
      video_frame_rate_(std::clamp(video_frame_rate, 15, 144)),
      video_content_type_(video_content_type),
      video_degradation_preference_(video_degradation_preference) {}

ResolutionAdapter::~ResolutionAdapter() {}

int ResolutionAdapter::GetMaxPixelsForQuality() const {
  switch (video_quality_) {
    case MiniRtcVideoQualityHigh:
      return 3840 * 2160;  // up to 4K
    case MiniRtcVideoQualityMedium:
      return 1920 * 1080;  // up to 1080p
    default:
      return 1280 * 720;  // up to 720p
  }
}

float ResolutionAdapter::GetBitrateCoefficient() const {
  if (video_content_type_ != MiniRtcVideoContentType::ScreenContent) {
    return kLegacyBitrateCoeff;
  }
  const float frame_rate_scale =
      std::sqrt(static_cast<float>(video_frame_rate_) / kReferenceFrameRate);
  float headroom = 1.0f;
  if (video_degradation_preference_ ==
      MiniRtcVideoDegradationPreference::MaintainFrameRate) {
    headroom = kMaintainFrameRateHeadroom;
  } else if (video_degradation_preference_ ==
             MiniRtcVideoDegradationPreference::Balanced) {
    headroom = kBalancedHeadroom;
  }
  return kBitrateCoeff30Fps * frame_rate_scale * headroom;
}

float ResolutionAdapter::GetBitrateAlpha() const {
  return video_content_type_ == MiniRtcVideoContentType::ScreenContent
             ? kBitrateAlpha
             : kLegacyBitrateAlpha;
}

ResolutionBitrateLimits ResolutionAdapter::ComputeBitrateLimitsForResolution(
    int w, int h, bool is_highest) const {
  const float pixels = static_cast<float>(w * h);
  const float pow_pixels = std::pow(pixels, GetBitrateAlpha());
  const float bitrate_coefficient = GetBitrateCoefficient();

  const int min_bps = static_cast<int>(bitrate_coefficient * pow_pixels);
  const int start_bps = static_cast<int>(min_bps * kStartRatio);
  // The top tier has no upper cap so the encoder is never forced above it.
  const int max_bps = is_highest ? std::numeric_limits<int>::max()
                                 : static_cast<int>(min_bps * kMaxRatio);
  return {w, h, start_bps, min_bps, max_bps};
}

std::vector<ResolutionBitrateLimits> ResolutionAdapter::GetBitrateLimits()
    const {
  const int max_pixels = GetMaxPixelsForQuality();

  std::vector<ResolutionBitrateLimits> limits;
  limits.reserve(std::size(kResolutionSteps));

  int last_valid_idx = -1;
  for (int i = 0; i < static_cast<int>(std::size(kResolutionSteps)); ++i) {
    if (kResolutionSteps[i].first * kResolutionSteps[i].second <= max_pixels) {
      last_valid_idx = i;
    }
  }

  for (int i = 0; i <= last_valid_idx; ++i) {
    const auto [w, h] = kResolutionSteps[i];
    limits.push_back(
        ComputeBitrateLimitsForResolution(w, h, i == last_valid_idx));
  }

  return limits;
}

int ResolutionAdapter::GetStartupResolution(int source_width, int source_height,
                                            int* target_width,
                                            int* target_height) const {
  if (!target_width || !target_height || source_width < 2 || source_height < 2)
    return -1;
  const int64_t source_pixels =
      static_cast<int64_t>(source_width) * source_height;
  const int max_pixels = static_cast<int>(std::min<int64_t>(
      source_pixels, std::min(1280 * 720, GetMaxPixelsForQuality())));
  if ((BuildAlignedAspectResolution(source_width, source_height, max_pixels,
                                    std::min(320 * 180, max_pixels), max_pixels,
                                    target_width, target_height) ||
       BuildStrictAspectResolution(source_width, source_height, max_pixels,
                                   std::min(320 * 180, max_pixels), max_pixels,
                                   target_width, target_height))) {
    return 0;
  }
  // Sizes such as 1366x768 cannot be reduced to exactly the same ratio with
  // even dimensions. Round down by at most one NV12 pixel pair instead.
  const double scale =
      std::sqrt(static_cast<double>(max_pixels) / source_pixels);
  *target_width = static_cast<int>(source_width * scale) & ~1;
  *target_height = static_cast<int>(source_height * scale) & ~1;
  return *target_width >= 2 && *target_height >= 2 ? 0 : -1;
}

int ResolutionAdapter::GetResolution(int target_bitrate, int current_width,
                                     int current_height, int* target_width,
                                     int* target_height) {
  if (!target_width || !target_height || current_width <= 0 ||
      current_height <= 0 || target_bitrate <= 0) {
    return -1;
  }

  auto limits = GetBitrateLimits();
  if (limits.empty()) {
    *target_width = -1;
    *target_height = -1;
    return -1;
  }

  const int source_pixels = current_width * current_height;
  const int max_pixels = std::min(GetMaxPixelsForQuality(), source_pixels);
  const int min_pixels =
      std::min(limits.front().width * limits.front().height, max_pixels);

  const float estimated_pixels_f =
      video_degradation_preference_ ==
              MiniRtcVideoDegradationPreference::MaintainResolution
          ? static_cast<float>(max_pixels)
          : std::pow(
                static_cast<float>(target_bitrate) / GetBitrateCoefficient(),
                1.0f / GetBitrateAlpha());
  const int64_t estimated_pixels = static_cast<int64_t>(std::llround(
      std::max(static_cast<float>(min_pixels),
               std::min(estimated_pixels_f, static_cast<float>(max_pixels)))));

  if (!BuildAlignedAspectResolution(current_width, current_height,
                                    estimated_pixels, min_pixels, max_pixels,
                                    target_width, target_height) &&
      !BuildStrictAspectResolution(current_width, current_height,
                                   estimated_pixels, min_pixels, max_pixels,
                                   target_width, target_height) &&
      !BuildEvenAspectResolution(current_width, current_height,
                                 estimated_pixels, min_pixels, max_pixels,
                                 target_width, target_height)) {
    *target_width = -1;
    *target_height = -1;
    return -1;
  }

  return 0;
}

int ResolutionAdapter::ResolutionDowngrade(const MiniRtcVideoFrame* video_frame,
                                           int target_width, int target_height,
                                           MiniRtcVideoFrame* scaled_frame) {
  if (!video_frame || !video_frame->data || !scaled_frame ||
      target_width <= 0 || target_height <= 0) {
    return -1;
  }

  const size_t scaled_size =
      static_cast<size_t>(target_width) * target_height * 3 / 2;
  auto* scaled_data = new char[scaled_size];
  const int result = ScaleNv12ViaI420(
      reinterpret_cast<const uint8_t*>(video_frame->data), video_frame->width,
      reinterpret_cast<const uint8_t*>(
          video_frame->data + video_frame->width * video_frame->height),
      video_frame->width, video_frame->width, video_frame->height,
      reinterpret_cast<uint8_t*>(scaled_data), target_width,
      reinterpret_cast<uint8_t*>(scaled_data + target_width * target_height),
      target_width, target_width, target_height,
      ScaleFilterForContent(video_content_type_), &scale_scratch_buffer_);
  if (result != 0) {
    delete[] scaled_data;
    return result;
  }

  scaled_frame->width = target_width;
  scaled_frame->height = target_height;
  scaled_frame->size = scaled_size;
  scaled_frame->data = scaled_data;

  return 0;
}

int ResolutionAdapter::ResolutionDowngrade(const RawFrame& video_frame,
                                           int target_width, int target_height,
                                           RawFrame& scaled_frame) {
  if (target_width <= 0 || target_height <= 0) {
    return -1;
  }

  const size_t scaled_resolution =
      static_cast<size_t>(target_width) * target_height * 3 / 2;
  if (scaled_resolution > tmp_buffer_.size()) {
    tmp_buffer_.resize(scaled_resolution);
  }

  const int src_width = video_frame.Width();
  const int src_height = video_frame.Height();
  const uint8_t* y_plane = video_frame.Buffer();
  const uint8_t* uv_plane = y_plane + src_width * src_height;

  uint8_t* dst_y = tmp_buffer_.data();
  uint8_t* dst_uv = dst_y + target_width * target_height;

  const int result = ScaleNv12ViaI420(
      y_plane, src_width, uv_plane, src_width, src_width, src_height, dst_y,
      target_width, dst_uv, target_width, target_width, target_height,
      ScaleFilterForContent(video_content_type_), &scale_scratch_buffer_);
  if (result != 0) {
    return result;
  }

  scaled_frame.UpdateBuffer(tmp_buffer_.data(), scaled_resolution);
  scaled_frame.SetWidth(target_width);
  scaled_frame.SetHeight(target_height);
  scaled_frame.SetSize(scaled_resolution);

  return 0;
}

std::pair<int, int> ResolutionAdapter::GetNextLowerResolution(int current_w,
                                                              int current_h,
                                                              int source_w,
                                                              int source_h) {
  auto limits = GetBitrateLimits();
  if (limits.empty()) {
    return {-1, -1};
  }
  if (current_w <= 0 || current_h <= 0 || source_w <= 0 || source_h <= 0) {
    return {-1, -1};
  }

  const int source_area = source_w * source_h;
  const int min_area = std::min(
      limits.front().width * limits.front().height, source_area);
  const int64_t current_area = static_cast<int64_t>(current_w) * current_h;
  if (current_area > source_area) {
    return {source_w, source_h};
  }
  if (current_area <= min_area) {
    return {-1, -1};
  }

  const int64_t target_area = static_cast<int64_t>(
      std::llround(current_area * kDownscaleStep * kDownscaleStep));
  int next_w = -1;
  int next_h = -1;
  // Always use the original source resolution for aspect ratio. Prefer the
  // encoder's fast aligned grid (height % 16 == 0): VideoToolbox on Apple
  // silicon encodes aligned sizes 1.5-2.5x faster than unaligned ones of
  // equal pixel count, so an aligned ladder rung delivers strictly more
  // pixels per second than any unaligned neighbor. The strict-gcd ladder
  // could not stop at intermediate sizes at all for coarse aspect families
  // (for 3024x1964 the only valid strict rungs are k=4 native and k=2
  // half); the aligned search unlocks them while keeping aspect error
  // under kMaxAspectError. Fall back to strict then even-only sizing when
  // no aligned size exists inside the window.
  const int max_area = static_cast<int>(
      std::min<int64_t>(current_area - 1, static_cast<int64_t>(source_area)));
  const bool resolved =
      BuildAlignedAspectResolution(source_w, source_h, target_area, min_area,
                                   max_area, &next_w, &next_h) ||
      BuildStrictAspectResolution(source_w, source_h, target_area, min_area,
                                  max_area, &next_w, &next_h) ||
      BuildEvenAspectResolution(source_w, source_h, target_area, min_area,
                                max_area, &next_w, &next_h);
  if (!resolved || next_w >= current_w || next_h >= current_h) {
    return {-1, -1};
  }
  return {next_w, next_h};
}

std::pair<int, int> ResolutionAdapter::GetNextHigherResolution(int current_w,
                                                               int current_h,
                                                               int source_w,
                                                               int source_h) {
  auto limits = GetBitrateLimits();
  if (limits.empty()) {
    return {-1, -1};
  }
  if (current_w <= 0 || current_h <= 0 || source_w <= 0 || source_h <= 0) {
    return {-1, -1};
  }

  const int source_area = source_w * source_h;
  const int max_area =
      std::min(limits.back().width * limits.back().height, source_area);
  const int64_t current_area = static_cast<int64_t>(current_w) * current_h;
  if (current_area >= max_area) {
    return {-1, -1};
  }

  const int64_t target_area = static_cast<int64_t>(
      std::llround(current_area * kUpscaleStep * kUpscaleStep));
  int next_w = -1;
  int next_h = -1;
  // Always use the original source resolution for aspect ratio. Prefer the
  // encoder's fast aligned grid exactly as in GetNextLowerResolution: the
  // recovery probe should land on a size the hardware can actually sustain,
  // not an unaligned neighbor that costs 1.5-2.5x encode time per pixel.
  // Native resolution itself is exempt by construction — when the source is
  // unaligned (3024x1964), the top rung remains native because max_area
  // includes it and no aligned candidate can match the native area exactly,
  // so the strict/even fallback produces that final step.
  const bool resolved =
      BuildAlignedAspectResolution(source_w, source_h, target_area,
                                   static_cast<int>(current_area + 1),
                                   max_area, &next_w, &next_h) ||
      BuildStrictAspectResolution(source_w, source_h, target_area,
                                  static_cast<int>(current_area + 1),
                                  max_area, &next_w, &next_h) ||
      BuildEvenAspectResolution(source_w, source_h, target_area,
                                static_cast<int>(current_area + 1), max_area,
                                &next_w, &next_h);
  if (!resolved) {
    return {-1, -1};
  }
  return {next_w, next_h};
}

std::pair<int, int> ResolutionAdapter::RefitEncodeAligned(
    int source_w, int source_h, int target_w, int target_h) const {
  return RefitEncodeAlignedImpl(source_w, source_h, target_w, target_h);
}
}  // namespace minirtc
