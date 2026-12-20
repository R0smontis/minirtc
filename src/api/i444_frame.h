#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#if defined(__APPLE__)
#include <dispatch/dispatch.h>
#elif defined(_MSC_VER)
#include <execution>
#else
#include <condition_variable>
#include <mutex>
#include <system_error>
#include <thread>
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#if defined(_MSC_VER) && !defined(__clang__)
#include <arm64_neon.h>
#else
#include <arm_neon.h>
#endif
#elif defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#if defined(_MSC_VER)
#include <intrin.h>
#endif
#endif

#include "minirtc.h"

namespace minirtc {

inline bool ValidI444(const MiniRtcNativeVideoFrame& frame) {
  if (frame.type != MiniRtcNativeVideoFrameCpuI444 || !frame.width || !frame.height ||
      frame.width > 16384 || frame.height > 16384 || ((frame.width | frame.height) & 1))
    return false;
  const auto& p = frame.payload.cpu_i444;
  if (p.bit_depth != 8 && p.bit_depth != 10) return false;
  if ((p.hdr10 || p.msb_aligned) && p.bit_depth != 10) return false;
  for (int i = 0; i < 3; ++i)
    if (!p.planes[i] || p.strides[i] < frame.width * (p.bit_depth == 10 ? 2u : 1u))
      return false;
  return true;
}

inline size_t I444Size(const MiniRtcNativeVideoFrame& frame) {
  return static_cast<size_t>(frame.width) * frame.height *
         (frame.payload.cpu_i444.bit_depth == 10 ? 6 : 3);
}

namespace i444_detail {

#if !defined(__APPLE__) && !defined(_MSC_VER)
// A shared, bounded set of helpers. A concurrent caller can still work on
// its own rows without queueing behind a different capture or encoder.
class RowWorkers {
 public:
  RowWorkers() {
    const unsigned count = (std::min)(8u, std::thread::hardware_concurrency());
    for (unsigned i = 1; i < count; ++i) {
      try {
        workers_[i - 1] = std::thread([this, i] {
          std::unique_lock<std::mutex> lock(mutex_);
          unsigned previous = 0;
          for (;;) {
            start_.wait(lock, [&] { return stopping_ || generation_ != previous; });
            if (stopping_) return;
            previous = generation_;
            lock.unlock();
            run_(task_, i, count_ + 1);
            lock.lock();
            if (--pending_ == 0) done_.notify_one();
          }
        });
        ++count_;
      } catch (const std::system_error&) {
        break;  // Use the workers we were able to start.
      }
    }
  }
  ~RowWorkers() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    start_.notify_all();
    for (unsigned i = 0; i < count_; ++i) workers_[i].join();
  }
  template <class Task>
  void Apply(Task& task) {
    std::unique_lock<std::mutex> owner(owner_, std::try_to_lock);
    if (!owner || !count_) return task(0, 1);
    std::unique_lock<std::mutex> lock(mutex_);
    task_ = &task;
    run_ = [](void* ptr, int i, int count) { (*static_cast<Task*>(ptr))(i, count); };
    pending_ = count_;
    ++generation_;
    lock.unlock();
    start_.notify_all();
    task(0, count_ + 1);
    lock.lock();
    done_.wait(lock, [&] { return pending_ == 0; });
  }
 private:
  std::array<std::thread, 7> workers_;
  std::mutex owner_, mutex_;
  std::condition_variable start_, done_;
  unsigned count_ = 0, pending_ = 0, generation_ = 0;
  bool stopping_ = false;
  void* task_ = nullptr;
  void (*run_)(void*, int, int) = nullptr;
};
inline RowWorkers& Workers() {
  static RowWorkers workers;
  return workers;
}
#endif

// Each stripe begins on an even row, so both luma rows and the associated
// interleaved chroma row belong to exactly one writer. All calls join here.
template <class Rows>
inline void ForRows(int width, int height, Rows rows) {
  if (width * height < 1920 * 1080) return rows(0, height);
  auto task = [&](int i, int count) {
    rows((height / 2 * i / count) * 2, (height / 2 * (i + 1) / count) * 2);
  };
#if defined(__APPLE__)
  dispatch_apply_f(16, DISPATCH_APPLY_AUTO, &task, [](void* ptr, size_t i) {
    (*static_cast<decltype(task)*>(ptr))(static_cast<int>(i), 16);
  });
#elif defined(_MSC_VER)
  constexpr int stripes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
  std::for_each(std::execution::par, stripes, stripes + 16, [&](int i) { task(i, 16); });
#else
  Workers().Apply(task);
#endif
}

#if defined(__aarch64__) || defined(_M_ARM64)
inline int16x8_t Load8(const uint8_t* p) {
  return vreinterpretq_s16_u16(vmovl_u8(vld1_u8(p)));
}

// All fixed-point products and sums are signed 32-bit. Round only once,
// including for negative chroma, just like the scalar matrix below.
inline int16x8_t Matrix(int16x8_t a, int16x8_t b, int16x8_t c,
                        int16_t ka, int16_t kb, int16_t kc) {
  auto lo = vmull_n_s16(vget_low_s16(a), ka);
  auto hi = vmull_n_s16(vget_high_s16(a), ka);
  lo = vmlal_n_s16(lo, vget_low_s16(b), kb);
  hi = vmlal_n_s16(hi, vget_high_s16(b), kb);
  lo = vmlal_n_s16(lo, vget_low_s16(c), kc);
  hi = vmlal_n_s16(hi, vget_high_s16(c), kc);
  return vcombine_s16(vrshrn_n_s32(lo, 14), vrshrn_n_s32(hi, 14));
}

inline int RgbRow(const uint8_t* src, uint8_t* y, uint8_t* u, uint8_t* v, int width, bool rgba) {
  const auto center = vdupq_n_s16(128);
  int x = 0;
  for (; x + 8 <= width; x += 8) {
    const auto rgb = vld4_u8(src + x * 4);
    const auto r = vreinterpretq_s16_u16(vmovl_u8(rgb.val[rgba ? 0 : 2]));
    const auto g = vreinterpretq_s16_u16(vmovl_u8(rgb.val[1]));
    const auto b = vreinterpretq_s16_u16(vmovl_u8(rgb.val[rgba ? 2 : 0]));
    vst1_u8(y + x, vmovn_u16(vreinterpretq_u16_s16(Matrix(r, g, b, 3483, 11718, 1183))));
    vst1_u8(u + x, vqmovun_s16(vaddq_s16(center, Matrix(r, g, b, -1877, -6315, 8192))));
    vst1_u8(v + x, vqmovun_s16(vaddq_s16(center, Matrix(r, g, b, 8192, -7441, -751))));
  }
  return x;
}

inline int Nv12Rows(const MiniRtcCpuI444Frame& p, int row, int width, uint8_t* dst, uint8_t* uv) {
  const auto center = vdupq_n_s16(128);
  int x = 0;
  for (; x + 8 <= width; x += 8) {
    int16x8_t us = vdupq_n_s16(0), vs = vdupq_n_s16(0);
    for (int j = 0; j < 2; ++j) {
      const auto y = Load8(p.planes[0] + (row + j) * p.strides[0] + x);
      const auto u = vsubq_s16(Load8(p.planes[1] + (row + j) * p.strides[1] + x), center);
      const auto v = vsubq_s16(Load8(p.planes[2] + (row + j) * p.strides[2] + x), center);
      auto luma = Matrix(y, u, v, 14071, 1429, 2759);
      luma = vminq_s16(vmaxq_s16(luma, vdupq_n_s16(0)), vdupq_n_s16(219));
      vst1_u8(dst + j * width + x, vadd_u8(vdup_n_u8(16), vqmovun_s16(luma)));
      us = vaddq_s16(us, u);
      vs = vaddq_s16(vs, v);
    }
    const auto su = vpadd_s16(vget_low_s16(us), vget_high_s16(us));
    const auto sv = vpadd_s16(vget_low_s16(vs), vget_high_s16(vs));
    const auto cb = vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(su, 14246), sv, 1593), 16);
    const auto cr = vrshrn_n_s32(vmlsl_n_s16(vmull_n_s16(sv, 14154), su, 1043), 16);
    const auto pairs = vzip_s16(cb, cr);
    const auto result = vqmovun_s16(vaddq_s16(center, vcombine_s16(pairs.val[0], pairs.val[1])));
    vst1_u8(uv + x, vmin_u8(vmax_u8(result, vdup_n_u8(16)), vdup_n_u8(240)));
  }
  return x;
}
#elif defined(__x86_64__) || defined(_M_X64)
inline __m128i Coeff(int16_t a, int16_t b) {
  return _mm_setr_epi16(a, b, a, b, a, b, a, b);
}

inline __m128i Rgb8(__m128i br0, __m128i g0, __m128i br1, __m128i g1,
                    __m128i br, __m128i g, int bias) {
  const auto offset = _mm_set1_epi32(bias * 16384 + 8192);
  const auto lo = _mm_add_epi32(_mm_madd_epi16(br0, br), _mm_madd_epi16(g0, g));
  const auto hi = _mm_add_epi32(_mm_madd_epi16(br1, br), _mm_madd_epi16(g1, g));
  return _mm_packs_epi32(_mm_srai_epi32(_mm_add_epi32(lo, offset), 14),
                         _mm_srai_epi32(_mm_add_epi32(hi, offset), 14));
}

inline int RgbRowSse2(const uint8_t* src, uint8_t* y, uint8_t* u, uint8_t* v, int width, bool rgba) {
  const auto cy = rgba ? Coeff(3483, 1183) : Coeff(1183, 3483);
  const auto cu = rgba ? Coeff(-1877, 8192) : Coeff(8192, -1877);
  const auto cv = rgba ? Coeff(8192, -751) : Coeff(-751, 8192);
  const auto mask = _mm_set1_epi16(255);
  int x = 0;
  for (; x + 8 <= width; x += 8) {
    const auto a = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + x * 4));
    const auto b = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + x * 4 + 16));
    const auto br0 = _mm_and_si128(a, mask), br1 = _mm_and_si128(b, mask);
    const auto g0 = _mm_srli_epi16(a, 8), g1 = _mm_srli_epi16(b, 8);
    const auto yy = Rgb8(br0, g0, br1, g1, cy, Coeff(11718, 0), 0);
    const auto uu = Rgb8(br0, g0, br1, g1, cu, Coeff(-6315, 0), 128);
    const auto vv = Rgb8(br0, g0, br1, g1, cv, Coeff(-7441, 0), 128);
    _mm_storel_epi64(reinterpret_cast<__m128i*>(y + x), _mm_packus_epi16(yy, yy));
    _mm_storel_epi64(reinterpret_cast<__m128i*>(u + x), _mm_packus_epi16(uu, uu));
    _mm_storel_epi64(reinterpret_cast<__m128i*>(v + x), _mm_packus_epi16(vv, vv));
  }
  return x;
}

#if defined(__GNUC__) || defined(__clang__)
#define MINIRTC_I444_AVX2 __attribute__((target("avx2")))
#else
#define MINIRTC_I444_AVX2
#endif
MINIRTC_I444_AVX2 inline __m128i Rgb16(__m256i br0, __m256i g0, __m256i br1, __m256i g1,
                                      __m256i br, __m256i g, int bias) {
  const auto offset = _mm256_set1_epi32(bias * 16384 + 8192);
  const auto lo = _mm256_add_epi32(_mm256_madd_epi16(br0, br), _mm256_madd_epi16(g0, g));
  const auto hi = _mm256_add_epi32(_mm256_madd_epi16(br1, br), _mm256_madd_epi16(g1, g));
  auto words = _mm256_packs_epi32(_mm256_srai_epi32(_mm256_add_epi32(lo, offset), 14),
                                  _mm256_srai_epi32(_mm256_add_epi32(hi, offset), 14));
  words = _mm256_permute4x64_epi64(words, 0xd8);
  return _mm_packus_epi16(_mm256_castsi256_si128(words), _mm256_extracti128_si256(words, 1));
}

MINIRTC_I444_AVX2 inline int RgbRowAvx2(const uint8_t* src, uint8_t* y, uint8_t* u, uint8_t* v,
                                       int width, bool rgba) {
  const auto cy = _mm256_broadcastsi128_si256(rgba ? Coeff(3483, 1183) : Coeff(1183, 3483));
  const auto cu = _mm256_broadcastsi128_si256(rgba ? Coeff(-1877, 8192) : Coeff(8192, -1877));
  const auto cv = _mm256_broadcastsi128_si256(rgba ? Coeff(8192, -751) : Coeff(-751, 8192));
  const auto mask = _mm256_set1_epi16(255);
  int x = 0;
  for (; x + 16 <= width; x += 16) {
    const auto a = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + x * 4));
    const auto b = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + x * 4 + 32));
    const auto br0 = _mm256_and_si256(a, mask), br1 = _mm256_and_si256(b, mask);
    const auto g0 = _mm256_srli_epi16(a, 8), g1 = _mm256_srli_epi16(b, 8);
    _mm_storeu_si128(reinterpret_cast<__m128i*>(y + x), Rgb16(br0, g0, br1, g1, cy, _mm256_set1_epi32(11718), 0));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(u + x), Rgb16(br0, g0, br1, g1, cu, _mm256_set1_epi32(65536 - 6315), 128));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(v + x), Rgb16(br0, g0, br1, g1, cv, _mm256_set1_epi32(65536 - 7441), 128));
  }
  return x;
}
#undef MINIRTC_I444_AVX2

inline bool HasAvx2() {
#if defined(_MSC_VER) && !defined(__clang__)
  int cpu[4];
  __cpuid(cpu, 0);
  if (cpu[0] < 7) return false;
  __cpuid(cpu, 1);
  if ((cpu[2] & 0x18000000) != 0x18000000 || (_xgetbv(0) & 6) != 6) return false;
  __cpuidex(cpu, 7, 0);
  return (cpu[1] & (1 << 5)) != 0;
#else
  return __builtin_cpu_supports("avx2");
#endif
}
inline int RgbRow(const uint8_t* src, uint8_t* y, uint8_t* u, uint8_t* v, int width, bool rgba) {
  static const auto convert = HasAvx2() ? RgbRowAvx2 : RgbRowSse2;
  return convert(src, y, u, v, width, rgba);
}

inline __m128i Load8(const uint8_t* p) {
  return _mm_unpacklo_epi8(_mm_loadl_epi64(reinterpret_cast<const __m128i*>(p)), _mm_setzero_si128());
}
inline int Nv12Rows(const MiniRtcCpuI444Frame& p, int row, int width, uint8_t* dst, uint8_t* uv) {
  const auto center = _mm_set1_epi16(128), ones = _mm_set1_epi16(1);
  int x = 0;
  for (; x + 8 <= width; x += 8) {
    auto us = _mm_setzero_si128(), vs = _mm_setzero_si128();
    for (int j = 0; j < 2; ++j) {
      const auto y = Load8(p.planes[0] + (row + j) * p.strides[0] + x);
      const auto u = _mm_sub_epi16(Load8(p.planes[1] + (row + j) * p.strides[1] + x), center);
      const auto v = _mm_sub_epi16(Load8(p.planes[2] + (row + j) * p.strides[2] + x), center);
      const auto lo = _mm_add_epi32(_mm_madd_epi16(_mm_unpacklo_epi16(y, u), Coeff(14071, 1429)),
                                    _mm_madd_epi16(_mm_unpacklo_epi16(v, ones), Coeff(2759, 8192)));
      const auto hi = _mm_add_epi32(_mm_madd_epi16(_mm_unpackhi_epi16(y, u), Coeff(14071, 1429)),
                                    _mm_madd_epi16(_mm_unpackhi_epi16(v, ones), Coeff(2759, 8192)));
      auto luma = _mm_packs_epi32(_mm_srai_epi32(lo, 14), _mm_srai_epi32(hi, 14));
      luma = _mm_min_epi16(_mm_max_epi16(luma, _mm_setzero_si128()), _mm_set1_epi16(219));
      const auto bytes = _mm_add_epi8(_mm_packus_epi16(luma, luma), _mm_set1_epi8(16));
      _mm_storel_epi64(reinterpret_cast<__m128i*>(dst + j * width + x), bytes);
      us = _mm_add_epi16(us, u);
      vs = _mm_add_epi16(vs, v);
    }
    const auto sums = _mm_packs_epi32(_mm_madd_epi16(us, ones), _mm_madd_epi16(vs, ones));
    const auto pairs = _mm_unpacklo_epi16(sums, _mm_srli_si128(sums, 8));
    const auto bias = _mm_set1_epi32(128 * 65536 + 32768);
    const auto cb = _mm_srai_epi32(_mm_add_epi32(_mm_madd_epi16(pairs, Coeff(14246, -1593)), bias), 16);
    const auto cr = _mm_srai_epi32(_mm_add_epi32(_mm_madd_epi16(pairs, Coeff(-1043, 14154)), bias), 16);
    auto out = _mm_packs_epi32(_mm_unpacklo_epi32(cb, cr), _mm_unpackhi_epi32(cb, cr));
    out = _mm_min_epi16(_mm_max_epi16(out, _mm_set1_epi16(16)), _mm_set1_epi16(240));
    _mm_storel_epi64(reinterpret_cast<__m128i*>(uv + x), _mm_packus_epi16(out, out));
  }
  return x;
}
#else
inline int RgbRow(const uint8_t*, uint8_t*, uint8_t*, uint8_t*, int, bool) { return 0; }
inline int Nv12Rows(const MiniRtcCpuI444Frame&, int, int, uint8_t*, uint8_t*) { return 0; }
#endif
}  // namespace i444_detail

// Convert only on explicit 4:2:0 output (a legacy peer or a screenshot).
// The input functor returns full-range BT.709 Y, Cb, Cr at one pixel. Convert
// to limited BT.601 before averaging the four chroma samples in each block.
template <typename Source>
inline void WriteNv12(int width, int height, uint8_t* dst, Source sample,
                      const MiniRtcCpuI444Frame* planar = nullptr) {
  i444_detail::ForRows(width, height, [&](int begin, int end) {
    for (int y = begin; y < end; y += 2) {
      auto* uv = dst + static_cast<size_t>(width) * (height + y / 2);
      const int first = planar ? i444_detail::Nv12Rows(*planar, y, width, dst + y * width, uv) : 0;
      uv += first;
      for (int x = first; x < width; x += 2) {
        int us = 0, vs = 0;
        for (int j = y; j < y + 2; ++j) {
          for (int i = x; i < x + 2; ++i) {
            const auto p = sample(i, j);
            const int u = p[1] - 128, v = p[2] - 128;
            const int luma = (14071 * p[0] + 1429 * u + 2759 * v + 8192) >> 14;
            dst[static_cast<size_t>(j) * width + i] =
                static_cast<uint8_t>(std::clamp(luma + 16, 16, 235));
            us += u;
            vs += v;
          }
        }
        *uv++ = static_cast<uint8_t>(std::clamp(128 + ((14246 * us - 1593 * vs + 32768) >> 16), 16, 240));
        *uv++ = static_cast<uint8_t>(std::clamp(128 + ((14154 * vs - 1043 * us + 32768) >> 16), 16, 240));
      }
    }
  });
}

// Full-range, MSB-aligned BT.2020 PQ -> limited-range HEVC Main10.
// Average chroma before quantizing, preserving neutral 512. A null V plane
// selects interleaved P010 (NVENC); x265 takes independent I010 planes.
inline void WriteMain10(const MiniRtcNativeVideoFrame& frame, uint8_t* y, int ys,
                        uint8_t* u, uint8_t* v, int cs) {
  const auto& p = frame.payload.cpu_i444;
  const int width = static_cast<int>(frame.width);
  i444_detail::ForRows(width, frame.height, [&](int first, int end) {
    for (int row = first; row < end; row += 2) {
      for (int r = row; r < row + 2; ++r) {
        const auto* src = reinterpret_cast<const uint16_t*>(p.planes[0] + r * p.strides[0]);
        auto* dst = reinterpret_cast<uint16_t*>(y + r * ys);
        for (int x = 0; x < width; ++x)
          dst[x] = static_cast<uint16_t>((64 + ((src[x] >> 6) * 876 + 511) / 1023) << 6);
      }
      for (int k = 1; k <= 2; ++k) {
        const auto* a = reinterpret_cast<const uint16_t*>(p.planes[k] + row * p.strides[k]);
        const auto* b = reinterpret_cast<const uint16_t*>(p.planes[k] + (row + 1) * p.strides[k]);
        auto* out = reinterpret_cast<uint16_t*>((k == 2 && v ? v : u) + (row / 2) * cs);
        for (int x = 0; x < width; x += 2) {
          const unsigned sum = (a[x] >> 6) + (a[x + 1] >> 6) + (b[x] >> 6) + (b[x + 1] >> 6);
          out[v ? x / 2 : x + k - 1] = static_cast<uint16_t>((64 + (sum * 224 + 511) / 1023) << 6);
        }
      }
    }
  });
}

inline bool I444ToNv12(const MiniRtcNativeVideoFrame& frame, uint8_t* dst, size_t size) {
  const auto& p = frame.payload.cpu_i444;
  if (!ValidI444(frame) || p.bit_depth != 8 || p.video_range || !dst ||
      size < static_cast<size_t>(frame.width) * frame.height * 3 / 2) return false;
  WriteNv12(static_cast<int>(frame.width), static_cast<int>(frame.height), dst,
      [&](int x, int y) {
        return std::array<uint8_t, 3>{p.planes[0][y * p.strides[0] + x],
                                      p.planes[1][y * p.strides[1] + x],
                                      p.planes[2][y * p.strides[2] + x]};
      }, &p);
  return true;
}

// Fixed-point BT.709 full range. libyuv's ARGBToI444 uses limited BT.601.
inline std::array<uint8_t, 3> RgbToI444(int r, int g, int b) {
  const int y = (3483 * r + 11718 * g + 1183 * b + 8192) >> 14;
  const int u = (8192 * b - 1877 * r - 6315 * g + (128 << 14) + 8192) >> 14;
  const int v = (8192 * r - 7441 * g - 751 * b + (128 << 14) + 8192) >> 14;
  return {static_cast<uint8_t>(y), static_cast<uint8_t>((std::min)(u, 255)),
          static_cast<uint8_t>((std::min)(v, 255))};
}

// Single producer. A slot is writable again only after the last asynchronous
// encoder has released it. Retained descriptors can outlive the capturer.
class I444FramePool {
 public:
  class Buffer {
   public:
    uint8_t* Plane(int index) {
      return pixels_.get() + static_cast<size_t>(index) * frame_.payload.cpu_i444.strides[0] * frame_.height;
    }
    const MiniRtcNativeVideoFrame* Descriptor() const { return &frame_; }

   private:
    friend class I444FramePool;
    static void Release(void* owner) {
      auto* self = static_cast<Buffer*>(owner);
      if (self->refs_.fetch_sub(1, std::memory_order_acq_rel) == 1) delete self;
    }
    std::atomic<unsigned> refs_{1};
    std::unique_ptr<uint8_t[]> pixels_;
    MiniRtcNativeVideoFrame frame_{};
  };

  I444FramePool() = default;
  I444FramePool(const I444FramePool&) = delete;
  I444FramePool& operator=(const I444FramePool&) = delete;
  ~I444FramePool() {
    for (auto* buffer : slots_) if (buffer) Buffer::Release(buffer);
  }

  Buffer* Acquire(int width, int height, bool hdr10 = false) {
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        ((width | height) & 1)) return nullptr;
    for (auto*& slot : slots_) {
      if (!slot) slot = new Buffer;
      if (slot->refs_.load(std::memory_order_acquire) != 1) continue;
      auto& f = slot->frame_;
      if (f.width != static_cast<uint32_t>(width) || f.height != static_cast<uint32_t>(height) ||
          (f.payload.cpu_i444.hdr10 != 0) != hdr10) {
        const auto stride = static_cast<uint16_t>(width * (hdr10 ? 2 : 1));
        slot->pixels_.reset(new uint8_t[static_cast<size_t>(stride) * height * 3]);
        f.struct_size = sizeof(f);
        f.type = MiniRtcNativeVideoFrameCpuI444;
        f.width = static_cast<uint32_t>(width);
        f.height = static_cast<uint32_t>(height);
        auto& p = f.payload.cpu_i444;
        p.bit_depth = hdr10 ? 10 : 8;
        p.hdr10 = p.msb_aligned = hdr10;
        for (int i = 0; i < 3; ++i) {
          p.strides[i] = stride;
          p.planes[i] = slot->Plane(i);
        }
        f.owner = slot;
        f.retain = [](void* p) { static_cast<Buffer*>(p)->refs_.fetch_add(1, std::memory_order_relaxed); };
        f.release = &Buffer::Release;
        f.copy_to_nv12 = [](void* p, uint8_t* dst, size_t bytes) {
          return I444ToNv12(static_cast<Buffer*>(p)->frame_, dst, bytes) ? 0 : -1;
        };
      }
      return slot;
    }
    return nullptr;
  }

  // R10G10B10A2 with Y, Cb and Cr written directly by the capture shader.
  const MiniRtcNativeVideoFrame* UnpackPq(const uint8_t* data, int pitch, int width, int height) {
    if (!data || width <= 0 || width > 16384 || pitch < width * 4) return nullptr;
    auto* buffer = Acquire(width, height, true);
    if (!buffer) return nullptr;
    i444_detail::ForRows(width, height, [&](int first, int end) {
      for (int row = first; row < end; ++row) {
        const auto* src = reinterpret_cast<const uint32_t*>(data + size_t(row) * pitch);
        auto* y = reinterpret_cast<uint16_t*>(buffer->Plane(0)) + row * width;
        auto* u = reinterpret_cast<uint16_t*>(buffer->Plane(1)) + row * width;
        auto* v = reinterpret_cast<uint16_t*>(buffer->Plane(2)) + row * width;
        for (int x = 0; x < width; ++x) {
          const uint32_t word = src[x];
          y[x] = static_cast<uint16_t>(word << 6);
          u[x] = static_cast<uint16_t>((word >> 4) & 0xffc0);
          v[x] = static_cast<uint16_t>((word >> 14) & 0xffc0);
        }
      }
    });
    return buffer->Descriptor();
  }

  const MiniRtcNativeVideoFrame* Convert(const uint8_t* bgra, int pitch, int width,
                                         int height, bool rgba = false) {
    if (!bgra || width <= 0 || width > 16384 || pitch < width * 4) return nullptr;
    auto* buffer = Acquire(width, height);
    if (!buffer) return nullptr;
    const int red = rgba ? 0 : 2, blue = rgba ? 2 : 0;
    i444_detail::ForRows(width, height, [&](int begin, int end) {
      for (int row = begin; row < end; ++row) {
        auto* y = buffer->Plane(0) + row * width;
        auto* u = buffer->Plane(1) + row * width;
        auto* v = buffer->Plane(2) + row * width;
        const auto* src = bgra + static_cast<size_t>(row) * pitch;
        const int first = i444_detail::RgbRow(src, y, u, v, width, rgba);
        for (int x = first; x < width; ++x) {
          const auto p = RgbToI444(src[x * 4 + red], src[x * 4 + 1], src[x * 4 + blue]);
          y[x] = p[0];
          u[x] = p[1];
          v[x] = p[2];
        }
      }
    });
    return buffer->Descriptor();
  }

 private:
  // Bound capture memory even if an encoder stalls with retained inputs.
  std::array<Buffer*, 6> slots_{};
};

}  // namespace minirtc
