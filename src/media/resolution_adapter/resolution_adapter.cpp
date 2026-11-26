#include "resolution_adapter.h"

#include <algorithm>
#include <cmath>
#include <limits>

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

// Aspect-preserving resize with plain even sizing. Given a target pixel area,
// scale the source dimensions by sqrt(target_area / source_area) and round
// width and height to the nearest even value (NV12 requires even dimensions),
// which preserves the aspect ratio as exactly as even dimensions allow, then
// clamp the result into the [min_area, max_area] window. Strictness of the
// lower/higher step is NOT decided here: the callers pass a window already
// bounded at current_area - 1 (GetNextLowerResolution) or current_area + 1
// (GetNextHigherResolution), so the result is strictly below/above the
// current size. Returns false when the rounded size cannot fit the window.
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
  if (BuildEvenAspectResolution(source_width, source_height, max_pixels,
                                std::min(320 * 180, max_pixels), max_pixels,
                                target_width, target_height)) {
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
  // Always use the original source resolution for aspect ratio. Plain even
  // sizing preserves the aspect ratio as exactly as even dimensions allow;
  // the window below is bounded at current_area - 1 so the result is
  // strictly smaller than the current size.
  const int max_area = static_cast<int>(
      std::min<int64_t>(current_area - 1, static_cast<int64_t>(source_area)));
  const bool resolved =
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
  // Always use the original source resolution for aspect ratio. Plain even
  // sizing preserves the aspect ratio as exactly as even dimensions allow;
  // the window below is bounded at current_area + 1 so the result is
  // strictly larger than the current size. When the window reaches the
  // native source area, the even scaling converges to the native size
  // itself, so the top rung remains full source.
  const bool resolved =
      BuildEvenAspectResolution(source_w, source_h, target_area,
                                static_cast<int>(current_area + 1), max_area,
                                &next_w, &next_h);
  if (!resolved) {
    return {-1, -1};
  }
  return {next_w, next_h};
}

}  // namespace minirtc
