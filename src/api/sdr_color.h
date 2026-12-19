/*
 * @Author: DI JUNKUN
 * @Date: 2026-11-23
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _SDR_COLOR_H_
#define _SDR_COLOR_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#if defined(__aarch64__)
#include <arm_neon.h>
#elif defined(_M_X64) || defined(__x86_64__)
#include <immintrin.h>
#ifdef _MSC_VER
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#endif

namespace minirtc {

namespace detail {

#if defined(__aarch64__)
inline void NormalizeSdrNeon(uint8_t* nv12, int width, int height,
                             bool full_range, bool bt709) {
  auto* uv = nv12 + size_t(width) * height;
  const double y_scale = full_range ? 219.0 / 255.0 : 1.0;
  const double c_scale = full_range ? 1.0 / 255.0 : 1.0 / 224.0;
  const double y_offset = full_range ? 16.0 : 0.0;

  auto round_q14 = [](double v) -> int16_t {
    const double scaled = v * 16384.0;
    return static_cast<int16_t>(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
  };

  const int16x4_t v_dy_cb =
      vdup_n_s16(round_q14(bt709 ? 219.0 * 0.101579 * c_scale : 0.0));
  const int16x4_t v_dy_cr =
      vdup_n_s16(round_q14(bt709 ? 219.0 * 0.196076 * c_scale : 0.0));
  const int16x4_t v_cb_cb = vdup_n_s16(round_q14(
      224.0 * c_scale * (bt709 ? (1.8556 - 0.101579) / 1.772 : 1.0)));
  const int16x4_t v_cb_cr =
      vdup_n_s16(round_q14(224.0 * c_scale * (bt709 ? (-0.196076) / 1.772 : 0.0)));
  const int16x4_t v_cr_cb =
      vdup_n_s16(round_q14(224.0 * c_scale * (bt709 ? (-0.101579) / 1.402 : 0.0)));
  const int16x4_t v_cr_cr = vdup_n_s16(round_q14(
      224.0 * c_scale * (bt709 ? (1.5748 - 0.196076) / 1.402 : 1.0)));

  const int16x8_t v_128_16 = vdupq_n_s16(128);
  const int32x4_t v_uv_bias = vdupq_n_s32((128 << 14) + 8192);
  const int16x4_t v_yq16 =
      vdup_n_s16(static_cast<int16_t>(y_scale * 16384.0 + 0.5));
  const int32x4_t v_yoff =
      vdupq_n_s32(static_cast<int32_t>(y_offset * 16384.0 + 8192));
  const int16x8_t v_16 = vdupq_n_s16(16);
  const int16x8_t v_235 = vdupq_n_s16(235);
  const int16x8_t v_240 = vdupq_n_s16(240);

  auto code = [](float x, float hi) {
    return static_cast<uint8_t>(std::clamp(x, 16.f, hi) + .5f);
  };
  const float fy_scale = static_cast<float>(y_scale);
  const float fc_scale = static_cast<float>(c_scale);
  const float fy_offset = static_cast<float>(y_offset);

  for (int row = 0; row < height; row += 2) {
    auto* uv_row = uv + size_t(row / 2) * width;
    auto* y_row0 = nv12 + size_t(row) * width;
    auto* y_row1 = y_row0 + width;
    int x = 0;
    for (; x + 16 <= width; x += 16) {
      const uint8x8x2_t uv8 = vld2_u8(uv_row + x);
      const int16x8_t cb =
          vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(uv8.val[0])), v_128_16);
      const int16x8_t cr =
          vsubq_s16(vreinterpretq_s16_u16(vmovl_u8(uv8.val[1])), v_128_16);
      const int16x4_t cb_lo = vget_low_s16(cb), cb_hi = vget_high_s16(cb);
      const int16x4_t cr_lo = vget_low_s16(cr), cr_hi = vget_high_s16(cr);

      const int32x4_t dy_lo4 =
          vmlal_s16(vmull_s16(cb_lo, v_dy_cb), cr_lo, v_dy_cr);
      const int32x4_t dy_hi4 =
          vmlal_s16(vmull_s16(cb_hi, v_dy_cb), cr_hi, v_dy_cr);

      const int32x4_t ncb_lo4 = vshrq_n_s32(
          vaddq_s32(vmlal_s16(vmull_s16(cb_lo, v_cb_cb), cr_lo, v_cb_cr),
                    v_uv_bias),
          14);
      const int32x4_t ncb_hi4 = vshrq_n_s32(
          vaddq_s32(vmlal_s16(vmull_s16(cb_hi, v_cb_cb), cr_hi, v_cb_cr),
                    v_uv_bias),
          14);
      const int32x4_t ncr_lo4 = vshrq_n_s32(
          vaddq_s32(vmlal_s16(vmull_s16(cb_lo, v_cr_cb), cr_lo, v_cr_cr),
                    v_uv_bias),
          14);
      const int32x4_t ncr_hi4 = vshrq_n_s32(
          vaddq_s32(vmlal_s16(vmull_s16(cb_hi, v_cr_cb), cr_hi, v_cr_cr),
                    v_uv_bias),
          14);

      int16x8_t ncb16 = vcombine_s16(vqmovn_s32(ncb_lo4), vqmovn_s32(ncb_hi4));
      int16x8_t ncr16 = vcombine_s16(vqmovn_s32(ncr_lo4), vqmovn_s32(ncr_hi4));
      ncb16 = vminq_s16(vmaxq_s16(ncb16, v_16), v_240);
      ncr16 = vminq_s16(vmaxq_s16(ncr16, v_16), v_240);
      uint8x8x2_t uv_out;
      uv_out.val[0] = vqmovun_s16(ncb16);
      uv_out.val[1] = vqmovun_s16(ncr16);
      vst2_u8(uv_row + x, uv_out);

      const int32x4_t dy0 = vaddq_s32(dy_lo4, v_yoff);
      const int32x4_t dy1 = vaddq_s32(dy_hi4, v_yoff);
      const int32x4_t dy_a = vzip1q_s32(dy0, dy0);
      const int32x4_t dy_b = vzip2q_s32(dy0, dy0);
      const int32x4_t dy_c = vzip1q_s32(dy1, dy1);
      const int32x4_t dy_d = vzip2q_s32(dy1, dy1);

      auto process_y16 = [&](uint8_t* ptr) {
        const uint8x16_t y8 = vld1q_u8(ptr);
        const int16x8_t y_lo16 =
            vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(y8)));
        const int16x8_t y_hi16 =
            vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(y8)));
        const int32x4_t out_a =
            vshrq_n_s32(vmlal_s16(dy_a, vget_low_s16(y_lo16), v_yq16), 14);
        const int32x4_t out_b =
            vshrq_n_s32(vmlal_s16(dy_b, vget_high_s16(y_lo16), v_yq16), 14);
        const int32x4_t out_c =
            vshrq_n_s32(vmlal_s16(dy_c, vget_low_s16(y_hi16), v_yq16), 14);
        const int32x4_t out_d =
            vshrq_n_s32(vmlal_s16(dy_d, vget_high_s16(y_hi16), v_yq16), 14);
        int16x8_t out_lo16 =
            vcombine_s16(vqmovn_s32(out_a), vqmovn_s32(out_b));
        int16x8_t out_hi16 =
            vcombine_s16(vqmovn_s32(out_c), vqmovn_s32(out_d));
        out_lo16 = vminq_s16(vmaxq_s16(out_lo16, v_16), v_235);
        out_hi16 = vminq_s16(vmaxq_s16(out_hi16, v_16), v_235);
        vst1q_u8(ptr, vcombine_u8(vqmovun_s16(out_lo16), vqmovun_s16(out_hi16)));
      };
      process_y16(y_row0 + x);
      process_y16(y_row1 + x);
    }
    for (; x < width; x += 2) {
      auto* c = uv_row + x;
      float cb = (c[0] - 128) * fc_scale, cr = (c[1] - 128) * fc_scale;
      float dy = bt709 ? .101579f * cb + .196076f * cr : 0.f;
      c[0] = code(128 + 224 * (bt709 ? (1.8556f * cb - dy) / 1.772f : cb), 240);
      c[1] = code(128 + 224 * (bt709 ? (1.5748f * cr - dy) / 1.402f : cr), 240);
      y_row0[x] = code(y_row0[x] * fy_scale + fy_offset + 219 * dy, 235);
      y_row0[x + 1] = code(y_row0[x + 1] * fy_scale + fy_offset + 219 * dy, 235);
      y_row1[x] = code(y_row1[x] * fy_scale + fy_offset + 219 * dy, 235);
      y_row1[x + 1] = code(y_row1[x + 1] * fy_scale + fy_offset + 219 * dy, 235);
    }
  }
}
#endif

#if defined(_M_X64) || defined(__x86_64__)
inline int16_t RoundQ14(double value) {
  const double scaled = value * 16384.0;
  return static_cast<int16_t>(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
}

inline uint8_t SdrCode(float value, float high) {
  return static_cast<uint8_t>(std::clamp(value, 16.f, high) + .5f);
}

#ifndef _MSC_VER
__attribute__((target("avx2")))
#endif
inline __m256i PackPairAvx2(int16_t a, int16_t b) {
  const uint32_t packed =
      (static_cast<uint32_t>(static_cast<uint16_t>(b)) << 16) |
      static_cast<uint32_t>(static_cast<uint16_t>(a));
  return _mm256_set1_epi32(static_cast<int>(packed));
}

#ifndef _MSC_VER
__attribute__((target("avx2")))
#endif
inline void ProcessSdrY16Avx2(uint8_t* ptr, __m256i v_yq, __m256i dy_lo,
                               __m256i dy_hi, __m256i v_16, __m256i v_235) {
  const __m128i y8 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(ptr));
  const __m256i y_a = _mm256_cvtepu8_epi32(y8);
  const __m256i y_b = _mm256_cvtepu8_epi32(_mm_srli_si128(y8, 8));
  const __m256i out_a = _mm256_srai_epi32(
      _mm256_add_epi32(_mm256_mullo_epi32(y_a, v_yq), dy_lo), 14);
  const __m256i out_b = _mm256_srai_epi32(
      _mm256_add_epi32(_mm256_mullo_epi32(y_b, v_yq), dy_hi), 14);
  __m256i out16 = _mm256_permute4x64_epi64(
      _mm256_packs_epi32(out_a, out_b), 0xD8);
  out16 = _mm256_max_epi16(out16, v_16);
  out16 = _mm256_min_epi16(out16, v_235);
  const __m256i out8 = _mm256_permute4x64_epi64(
      _mm256_packus_epi16(out16, out16), 0xD8);
  _mm_storeu_si128(reinterpret_cast<__m128i*>(ptr),
                    _mm256_castsi256_si128(out8));
}

#ifndef _MSC_VER
__attribute__((target("avx2")))
#endif
inline void NormalizeSdrAvx2(uint8_t* nv12, int width, int height,
                             bool full_range, bool bt709) {
  auto* uv = nv12 + size_t(width) * height;
  const double y_scale = full_range ? 219.0 / 255.0 : 1.0;
  const double c_scale = full_range ? 1.0 / 255.0 : 1.0 / 224.0;
  const double y_offset = full_range ? 16.0 : 0.0;

  // Compute Q14 coefficients using _mm256_madd_epi16 on (cb, cr) int16 pairs.
  const double dy_cb = bt709 ? 219.0 * 0.101579 * c_scale : 0.0;
  const double dy_cr = bt709 ? 219.0 * 0.196076 * c_scale : 0.0;
  const double cb_cb =
      224.0 * c_scale * (bt709 ? (1.8556 - 0.101579) / 1.772 : 1.0);
  const double cb_cr =
      224.0 * c_scale * (bt709 ? (-0.196076) / 1.772 : 0.0);
  const double cr_cb =
      224.0 * c_scale * (bt709 ? (-0.101579) / 1.402 : 0.0);
  const double cr_cr =
      224.0 * c_scale * (bt709 ? (1.5748 - 0.196076) / 1.402 : 1.0);

  const __m256i c_dy = PackPairAvx2(RoundQ14(dy_cb), RoundQ14(dy_cr));
  const __m256i c_cb = PackPairAvx2(RoundQ14(cb_cb), RoundQ14(cb_cr));
  const __m256i c_cr = PackPairAvx2(RoundQ14(cr_cb), RoundQ14(cr_cr));

  const __m256i v_128_16 = _mm256_set1_epi16(128);
  const __m256i v_uv_bias = _mm256_set1_epi32((128 << 14) + 8192);
  const __m256i v_yq = _mm256_set1_epi32(static_cast<int>(y_scale * 16384.0 + 0.5));
  const __m256i v_yoff = _mm256_set1_epi32(static_cast<int>(y_offset * 16384.0 + 8192));
  const __m256i v_16 = _mm256_set1_epi16(16);
  const __m256i v_235 = _mm256_set1_epi16(235);
  const __m256i v_240 = _mm256_set1_epi16(240);
  const __m256i idx_lo = _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3);
  const __m256i idx_hi = _mm256_setr_epi32(4, 4, 5, 5, 6, 6, 7, 7);

  const float fy_scale = static_cast<float>(y_scale);
  const float fc_scale = static_cast<float>(c_scale);
  const float fy_offset = static_cast<float>(y_offset);

  for (int row = 0; row < height; row += 2) {
    auto* uv_row = uv + size_t(row / 2) * width;
    auto* y_row0 = nv12 + size_t(row) * width;
    auto* y_row1 = y_row0 + width;
    int x = 0;
    for (; x + 16 <= width; x += 16) {
      const __m128i uv8 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(uv_row + x));
      const __m256i uv16 = _mm256_sub_epi16(_mm256_cvtepu8_epi16(uv8), v_128_16);

      const __m256i dy32 = _mm256_madd_epi16(uv16, c_dy);
      const __m256i ncb32 = _mm256_srai_epi32(
          _mm256_add_epi32(_mm256_madd_epi16(uv16, c_cb), v_uv_bias), 14);
      const __m256i ncr32 = _mm256_srai_epi32(
          _mm256_add_epi32(_mm256_madd_epi16(uv16, c_cr), v_uv_bias), 14);

      const __m256i uv_lo32 = _mm256_unpacklo_epi32(ncb32, ncr32);
      const __m256i uv_hi32 = _mm256_unpackhi_epi32(ncb32, ncr32);
      __m256i uv_out16 = _mm256_packs_epi32(uv_lo32, uv_hi32);
      uv_out16 = _mm256_max_epi16(uv_out16, v_16);
      uv_out16 = _mm256_min_epi16(uv_out16, v_240);
      const __m256i uv_out8 = _mm256_permute4x64_epi64(
          _mm256_packus_epi16(uv_out16, uv_out16), 0xD8);
      _mm_storeu_si128(reinterpret_cast<__m128i*>(uv_row + x),
                       _mm256_castsi256_si128(uv_out8));

      const __m256i dy_plus_off = _mm256_add_epi32(dy32, v_yoff);
      const __m256i dy_lo = _mm256_permutevar8x32_epi32(dy_plus_off, idx_lo);
      const __m256i dy_hi = _mm256_permutevar8x32_epi32(dy_plus_off, idx_hi);

      ProcessSdrY16Avx2(y_row0 + x, v_yq, dy_lo, dy_hi, v_16, v_235);
      ProcessSdrY16Avx2(y_row1 + x, v_yq, dy_lo, dy_hi, v_16, v_235);
    }
    for (; x < width; x += 2) {
      auto* c = uv_row + x;
      float cb = (c[0] - 128) * fc_scale, cr = (c[1] - 128) * fc_scale;
      float dy = bt709 ? .101579f * cb + .196076f * cr : 0.f;
      c[0] = SdrCode(128 + 224 * (bt709 ? (1.8556f * cb - dy) / 1.772f : cb), 240);
      c[1] = SdrCode(128 + 224 * (bt709 ? (1.5748f * cr - dy) / 1.402f : cr), 240);
      y_row0[x] = SdrCode(y_row0[x] * fy_scale + fy_offset + 219 * dy, 235);
      y_row0[x + 1] = SdrCode(y_row0[x + 1] * fy_scale + fy_offset + 219 * dy, 235);
      y_row1[x] = SdrCode(y_row1[x] * fy_scale + fy_offset + 219 * dy, 235);
      y_row1[x + 1] = SdrCode(y_row1[x + 1] * fy_scale + fy_offset + 219 * dy, 235);
    }
  }
}

inline bool HasAvx2() {
  static const bool detected = []() -> bool {
#ifdef _MSC_VER
    int info[4]{};
    __cpuid(info, 0);
    if (info[0] < 7) return false;
    __cpuid(info, 1);
    const bool osxsave = (info[2] & (1 << 27)) != 0;
    const bool avx = (info[2] & (1 << 28)) != 0;
    if (!osxsave || !avx) return false;
    const uint64_t xcr0 = _xgetbv(0);
    if ((xcr0 & 0x6) != 0x6) return false;
    __cpuidex(info, 7, 0);
    return (info[1] & (1 << 5)) != 0;
#else
    return __builtin_cpu_supports("avx2");
#endif
  }();
  return detected;
}
#endif

inline void NormalizeFullRange601Lut(uint8_t* nv12, int width, int height) {
  struct Tables {
    std::array<uint8_t, 256> y{};
    std::array<uint8_t, 256> uv{};
    Tables() {
      auto code = [](float x, float hi) {
        return static_cast<uint8_t>(std::clamp(x, 16.f, hi) + .5f);
      };
      for (int v = 0; v < 256; ++v) {
        y[v] = code(v * (219.f / 255.f) + 16.f, 235.f);
        uv[v] = code(128.f + 224.f * ((v - 128) * (1.f / 255.f)), 240.f);
      }
    }
  };
  static const Tables lut;
  const size_t y_bytes = size_t(width) * height;
  const size_t uv_bytes = y_bytes / 2;
  for (size_t i = 0; i < y_bytes; ++i) nv12[i] = lut.y[nv12[i]];
  uint8_t* uv = nv12 + y_bytes;
  for (size_t i = 0; i < uv_bytes; ++i) uv[i] = lut.uv[uv[i]];
}

}  // namespace detail

// The untagged NV12 API uses the same BT.601 limited-range matrix as libyuv.
// Convert tagged SDR at the decoder boundary, including snapshots and native
// CPU uploads. Chroma is shared by each 2x2 block, so no RGB buffer is needed.
struct SdrColor {
  bool full_range = false;
  bool bt709 = false;
  bool hdr10 = false;

  bool NeedsConversion() const { return full_range || bt709; }

  void Normalize(uint8_t* nv12, int width, int height) const {
    if (!NeedsConversion() || !nv12 || width <= 0 || height <= 0 || ((width | height) & 1)) {
      return;
    }
#if defined(__aarch64__)
    detail::NormalizeSdrNeon(nv12, width, height, full_range, bt709);
    return;
#elif defined(_M_X64) || defined(__x86_64__)
    if (detail::HasAvx2()) {
      detail::NormalizeSdrAvx2(nv12, width, height, full_range, bt709);
      return;
    }
#endif
    if (full_range && !bt709) {
      detail::NormalizeFullRange601Lut(nv12, width, height);
      return;
    }
    auto* uv = nv12 + size_t(width) * height;
    const float y_scale = full_range ? 219.f / 255 : 1.f;
    const float c_scale = full_range ? 1.f / 255 : 1.f / 224;
    const float y_offset = full_range ? 16.f : 0.f;
    auto code = [](float x, float hi) {
      return static_cast<uint8_t>(std::clamp(x, 16.f, hi) + .5f);
    };
    for (int row = 0; row < height; row += 2) {
      for (int x = 0; x < width; x += 2) {
        auto* c = uv + size_t(row / 2) * width + x;
        float cb = (c[0] - 128) * c_scale, cr = (c[1] - 128) * c_scale;
        // Substitute BT.709 R',G',B' into the BT.601 luma equation.
        float dy = bt709 ? .101579f * cb + .196076f * cr : 0.f;
        c[0] = code(128 + 224 * (bt709 ? (1.8556f * cb - dy) / 1.772f : cb), 240);
        c[1] = code(128 + 224 * (bt709 ? (1.5748f * cr - dy) / 1.402f : cr), 240);
        for (int j = 0; j < 2; ++j) {
          auto* y = nv12 + size_t(row + j) * width + x;
          y[0] = code(y[0] * y_scale + y_offset + 219 * dy, 235);
          y[1] = code(y[1] * y_scale + y_offset + 219 * dy, 235);
        }
      }
    }
  }
};

}  // namespace minirtc

#endif
