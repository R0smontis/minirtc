#include "resolution_adapter.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "libyuv.h"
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

// Area of the smallest tier (320x180). Kept as a constant so the hot ladder
// queries do not build the whole bitrate-limit table just to read its ends.
constexpr int64_t kMinTierArea =
    static_cast<int64_t>(kResolutionSteps[0].first) *
    kResolutionSteps[0].second;

int64_t ClampI64(int64_t value, int64_t min_v, int64_t max_v);

// NV12 requires even dimensions. Round non-negative sizes to the nearest even value.
int RoundEvenDimension(double value) {
  if (value <= 0.0) return 0;
  return static_cast<int>(static_cast<int64_t>(value + 0.5)) & ~1;
}

int64_t AspectError(int w, int h, int src_w, int src_h) {
  const int64_t error = static_cast<int64_t>(w) * src_h -
                        static_cast<int64_t>(h) * src_w;
  return error < 0 ? -error : error;
}

// Aspect-preserving resize with plain even sizing. Given a target pixel area,
// scale the source dimensions by sqrt(target_area / source_area) and round
// width and height to the nearest even value, which preserves the aspect ratio
// as exactly as even dimensions allow, then fit the result into the
// [min_area, max_area] window. Strictness of the lower/higher step is NOT
// decided here: the callers pass a window already bounded at current_area - 1
// (GetNextLowerResolution) or current_area + 1 (GetNextHigherResolution), so
// the result is strictly below/above the current size.
//
// Plain rounding can land just outside the window: a 3440x1440 or 16:10
// desktop, an odd-sized window, or a source smaller than the 320x180 tier
// loses more than the window's slack when both dimensions round down. Capping
// a wide source by trimming only one dimension is also off-aspect. In those
// cases repair the fit by searching even heights near the clamped target and
// at the window's width/height bounds. The repair balances the pixel-area
// distance from the request against the aspect error (both in pixel-area
// units) so neither a distant exactly-proportional size nor an area-exact but
// visibly squashed size wins. Never upscales past the source. The optional
// per-dimension caps keep a caller's next rung strictly smaller in both axes.
bool BuildEvenAspectResolution(int src_w, int src_h, int64_t target_area,
                               int64_t min_area, int64_t max_area, int* out_w,
                               int* out_h, int max_fit_w = 0,
                               int max_fit_h = 0) {
  if (!out_w || !out_h || src_w < 2 || src_h < 2) return false;
  const int even_src_w = src_w & ~1;
  const int even_src_h = src_h & ~1;
  if (even_src_w < 2 || even_src_h < 2) return false;
  // Optional per-dimension caps keep a caller's next rung strictly smaller in
  // both axes (a rung that only trims one axis is not a spatial step).
  const int even_fit_w =
      max_fit_w > 0 ? std::min(even_src_w, max_fit_w & ~1) : even_src_w;
  const int even_fit_h =
      max_fit_h > 0 ? std::min(even_src_h, max_fit_h & ~1) : even_src_h;
  if (even_fit_w < 2 || even_fit_h < 2) return false;
  const int64_t even_source_area =
      static_cast<int64_t>(even_src_w) * even_src_h;
  // Encoded dimensions are even, so the largest attainable area is the even
  // fit. A degenerate source can sit below the nominal tier floor; never
  // demand more than the source can deliver and never upscale to reach it.
  min_area = std::min(min_area, even_source_area);
  max_area = std::min(max_area, even_source_area);
  if (min_area > max_area) return false;

  const int64_t clamped_area = ClampI64(target_area, min_area, max_area);
  const double scale =
      std::sqrt(static_cast<double>(clamped_area) /
                (static_cast<double>(src_w) * src_h));
  int w = std::min(RoundEvenDimension(src_w * scale), even_fit_w);
  int h = std::min(RoundEvenDimension(src_h * scale), even_fit_h);
  // A very narrow source can round a dimension below the two-pixel minimum.
  // Keep the pair valid for the repair search instead of failing outright.
  const bool base_degenerate = w < 2 || h < 2;
  w = std::max(w, 2);
  h = std::max(h, 2);

  // Clamp a shrunk fit back inside the window.
  bool clamped_by_max = false;
  while (static_cast<int64_t>(w) * h > max_area) {
    if (w >= h) w -= 2; else h -= 2;
    if (w < 2 || h < 2) return false;
    clamped_by_max = true;
  }
  if (static_cast<int64_t>(w) * h >= min_area && !clamped_by_max &&
      !base_degenerate) {
    *out_w = w;
    *out_h = h;
    return true;
  }

  // Even sizing landed outside (or was clamped inside by one dimension only):
  // search nearby heights. For each height the width window is exact, and the
  // even width nearest the source aspect is the best fit for that height.
  const double src_ratio = static_cast<double>(src_h) / src_w;
  const double inv_src_ratio = static_cast<double>(src_w) / src_h;
  // A repaired fit must stay within about one even step of the clamped
  // target area and within a few even pixels of the source aspect. Without
  // these bounds the search prefers any distant exactly-proportional size
  // (e.g. 2150x900 for a 3440x1440 source under a 1080p cap) or an area-exact
  // but visibly squashed cap fill (1440x640).
  const int64_t area_band =
      2 * static_cast<int64_t>(std::max(even_fit_w, even_fit_h)) + 4;
  const int64_t aspect_budget =
      2 * (static_cast<int64_t>(src_w) + src_h);
  int best_w = -1;
  int best_h = -1;
  int64_t best_cost = std::numeric_limits<int64_t>::max();
  int64_t best_area_delta = std::numeric_limits<int64_t>::max();

  auto consider_height = [&](int candidate_h) {
    if (candidate_h < 2 || candidate_h > even_fit_h) return;
    if (static_cast<int64_t>(candidate_h) * even_fit_w < min_area ||
        static_cast<int64_t>(candidate_h) * 2 > max_area) {
      return;
    }
    const int64_t min_w = (min_area + candidate_h - 1) / candidate_h;
    const int64_t max_w = max_area / candidate_h;
    const int even_min_w =
        static_cast<int>((std::max<int64_t>(min_w, 2) + 1) & ~1);
    const int even_max_w =
        static_cast<int>(std::min<int64_t>(max_w, even_fit_w) & ~1);
    if (even_min_w > even_max_w) return;
    int candidate_w = RoundEvenDimension(candidate_h * inv_src_ratio);
    candidate_w = std::clamp(candidate_w, even_min_w, even_max_w);
    const int64_t area = static_cast<int64_t>(candidate_w) * candidate_h;
    const int64_t area_delta = area > clamped_area ? area - clamped_area
                                                   : clamped_area - area;
    if (area_delta > area_band) return;
    const int64_t aspect_error = AspectError(candidate_w, candidate_h, src_w,
                                             src_h);
    if (aspect_error > aspect_budget) return;
    // Both terms are pixel areas: how far the candidate is from the
    // requested budget plus how many pixels its aspect deviates. Trading a
    // large shape error for a tiny area saving is a bad fit (a floor-clamped
    // low bitrate must not stretch the desktop by nearly two percent to save
    // one percent of pixels), while a distant exactly-proportional size must
    // not win over a near-target fit.
    const int64_t cost = area_delta + aspect_error;
    if (cost < best_cost ||
        (cost == best_cost && area_delta < best_area_delta)) {
      best_w = candidate_w;
      best_h = candidate_h;
      best_cost = cost;
      best_area_delta = area_delta;
    }
  };

  // The base height sits at the clamped target, so the nearest fitting height
  // is within a rounding step. The window's height bounds cover degenerate
  // aspect ratios where even height rounding forces the width to the source.
  for (int delta = 0; delta <= 64; delta += 2) {
    consider_height(h + delta);
    if (delta != 0) consider_height(h - delta);
  }
  const int height_low = static_cast<int>(std::ceil(
      std::sqrt(static_cast<double>(min_area) * src_ratio)));
  const int height_high = static_cast<int>(std::floor(
      std::sqrt(static_cast<double>(max_area) * src_ratio)));
  consider_height(height_low & ~1);
  consider_height((height_low + 1) & ~1);
  consider_height(height_high & ~1);
  consider_height((height_high + 1) & ~1);
  // A source strip whose width is smaller than its height cannot be reached
  // from the proportional height bound above (e.g. 17x3440: the even fit is
  // 16x3440, but the proportional bound stays near 3337). The even native
  // height and the tallest rectangle at the full even width cover it.
  consider_height(even_fit_h);
  consider_height(even_fit_h - 2);
  const int64_t max_height_at_max_width = max_area / even_fit_w;
  consider_height(static_cast<int>(max_height_at_max_width & ~1));
  consider_height(static_cast<int>((max_height_at_max_width + 1) & ~1));
  const int64_t min_height_at_max_width =
      (min_area + even_fit_w - 1) / even_fit_w;
  consider_height(static_cast<int>(min_height_at_max_width & ~1));
  consider_height(static_cast<int>((min_height_at_max_width + 1) & ~1));

  if (best_w < 0) return false;
  *out_w = best_w;
  *out_h = best_h;
  return true;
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
  const float alpha = GetBitrateAlpha();
  const float pow_pixels = (alpha == 1.0f) ? pixels : std::pow(pixels, alpha);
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
  const int64_t max_pixels = std::min<int64_t>(
      source_pixels, std::min<int64_t>(1280 * 720, GetMaxPixelsForQuality()));
  if (!BuildEvenAspectResolution(source_width, source_height, max_pixels,
                                 std::min(kMinTierArea, max_pixels), max_pixels,
                                 target_width, target_height)) {
    *target_width = -1;
    *target_height = -1;
    return -1;
  }
  return 0;
}

int ResolutionAdapter::GetResolution(int target_bitrate, int current_width,
                                     int current_height, int* target_width,
                                     int* target_height) {
  if (!target_width || !target_height || current_width <= 0 ||
      current_height <= 0 || target_bitrate <= 0) {
    return -1;
  }

  const int64_t source_pixels =
      static_cast<int64_t>(current_width) * current_height;
  const int64_t max_pixels =
      std::min<int64_t>(GetMaxPixelsForQuality(), source_pixels);
  const int64_t min_pixels = std::min(kMinTierArea, max_pixels);

  const float alpha = GetBitrateAlpha();
  const float ratio =
      static_cast<float>(target_bitrate) / GetBitrateCoefficient();
  const float estimated_pixels_f =
      video_degradation_preference_ ==
              MiniRtcVideoDegradationPreference::MaintainResolution
          ? static_cast<float>(max_pixels)
          : (alpha == 1.0f ? ratio : std::pow(ratio, 1.0f / alpha));
  const int64_t estimated_pixels = static_cast<int64_t>(std::llround(
      std::max(static_cast<float>(min_pixels),
               std::min(estimated_pixels_f, static_cast<float>(max_pixels)))));

  if (!BuildEvenAspectResolution(current_width, current_height,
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

  const int src_width = video_frame.Width();
  const int src_height = video_frame.Height();
  const uint8_t* y_plane = video_frame.Buffer();
  const uint8_t* uv_plane = y_plane + src_width * src_height;

  const bool in_place = (&scaled_frame == &video_frame);
  uint8_t* dst_y = nullptr;
  if (in_place) {
    if (scaled_resolution > tmp_buffer_.size()) {
      tmp_buffer_.resize(scaled_resolution);
    }
    dst_y = tmp_buffer_.data();
  } else {
    dst_y = scaled_frame.EnsureWritableBuffer(scaled_resolution);
    if (!dst_y) {
      return -1;
    }
  }
  uint8_t* dst_uv = dst_y + static_cast<size_t>(target_width) * target_height;

  const int result = ScaleNv12ViaI420(
      y_plane, src_width, uv_plane, src_width, src_width, src_height, dst_y,
      target_width, dst_uv, target_width, target_width, target_height,
      ScaleFilterForContent(video_content_type_), &scale_scratch_buffer_);
  if (result != 0) {
    if (!in_place) {
      scaled_frame.SetSize(0);
    }
    return result;
  }

  if (in_place) {
    scaled_frame.UpdateBuffer(tmp_buffer_.data(), scaled_resolution);
  } else {
    scaled_frame.SetSize(scaled_resolution);
  }
  scaled_frame.SetWidth(target_width);
  scaled_frame.SetHeight(target_height);

  return 0;
}

std::pair<int, int> ResolutionAdapter::GetNextLowerResolution(int current_w,
                                                              int current_h,
                                                              int source_w,
                                                              int source_h) {
  if (current_w <= 0 || current_h <= 0 || source_w <= 0 || source_h <= 0) {
    return {-1, -1};
  }

  const int64_t source_area = static_cast<int64_t>(source_w) * source_h;
  const int64_t min_area = std::min(kMinTierArea, source_area);
  const int64_t current_area = static_cast<int64_t>(current_w) * current_h;
  if (current_area > source_area) {
    const int even_w = source_w & ~1;
    const int even_h = source_h & ~1;
    if (even_w < 2 || even_h < 2) return {-1, -1};
    return {even_w, even_h};
  }
  if (current_area <= min_area) {
    return {-1, -1};
  }

  const int64_t target_area = static_cast<int64_t>(
      std::llround(current_area * kDownscaleStep * kDownscaleStep));
  int next_w = -1;
  int next_h = -1;
  // Always use the original source resolution for aspect ratio. Plain even
  // sizing preserves the aspect ratio as exactly as even dimensions allow;
  // the window below is bounded at current_area - 1 so the result is
  // strictly smaller than the current size.
  const int64_t max_area =
      std::min<int64_t>(current_area - 1, source_area);
  const bool resolved = BuildEvenAspectResolution(
      source_w, source_h, target_area, min_area, max_area, &next_w, &next_h,
      (current_w - 1) & ~1, (current_h - 1) & ~1);
  if (!resolved || next_w >= current_w || next_h >= current_h) {
    return {-1, -1};
  }
  return {next_w, next_h};
}

std::pair<int, int> ResolutionAdapter::GetNextHigherResolution(int current_w,
                                                               int current_h,
                                                               int source_w,
                                                               int source_h) {
  if (current_w <= 0 || current_h <= 0 || source_w <= 0 || source_h <= 0) {
    return {-1, -1};
  }

  const int64_t source_area = static_cast<int64_t>(source_w) * source_h;
  const int64_t max_area =
      std::min<int64_t>(GetMaxPixelsForQuality(), source_area);
  const int64_t current_area = static_cast<int64_t>(current_w) * current_h;
  if (current_area >= max_area) {
    return {-1, -1};
  }

  const int64_t target_area = static_cast<int64_t>(
      std::llround(current_area * kUpscaleStep * kUpscaleStep));
  int next_w = -1;
  int next_h = -1;
  // Always use the original source resolution for aspect ratio. Plain even
  // sizing preserves the aspect ratio as exactly as even dimensions allow;
  // the window below is bounded at current_area + 1 so the result is
  // strictly larger than the current size. When the window reaches the
  // native source area, the even scaling converges to the largest even fit
  // under the source (the native size itself when both dimensions are even),
  // so the top rung never upscales and never leaves the source.
  const bool resolved =
      BuildEvenAspectResolution(source_w, source_h, target_area,
                                current_area + 1, max_area, &next_w, &next_h);
  if (!resolved ||
      static_cast<int64_t>(next_w) * next_h <= current_area) {
    return {-1, -1};
  }
  return {next_w, next_h};
}

}  // namespace minirtc
