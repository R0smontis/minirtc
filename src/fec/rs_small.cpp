#include "rs_small.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>

#include "openfec_session.h"

#if defined(__aarch64__) && !defined(MINIRTC_FEC_FORCE_SCALAR)
#include <arm_neon.h>
#define MINIRTC_RS_NEON 1
#elif (defined(_M_X64) || defined(__x86_64__)) && !defined(MINIRTC_FEC_FORCE_SCALAR)
#include <immintrin.h>
#ifdef _MSC_VER
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#define MINIRTC_RS_X86 1
#endif

#if defined(MINIRTC_RS_X86) && !defined(_MSC_VER)
#define MINIRTC_TARGET_AVX2 __attribute__((target("avx2")))
#define MINIRTC_TARGET_SSSE3 __attribute__((target("ssse3")))
#else
#define MINIRTC_TARGET_AVX2
#define MINIRTC_TARGET_SSSE3
#endif

extern "C" {
#include "lib_common/of_openfec_api.h"
}

namespace minirtc {
namespace {
// OpenFEC's m=8 code uses GF(256) with primitive polynomial 0x11d.
// Immutable after C++ thread-safe initialization; there is no per-stream table.
struct Field {
  std::array<std::array<uint8_t, 256>, 256> multiply{};
  std::array<uint8_t, 256> inverse{};
  alignas(16) std::array<std::array<uint8_t, 16>, 256> low{}, high{};
  Field() {
    for (unsigned a = 0; a < 256; ++a) {
      for (unsigned b = 0; b < 256; ++b) {
        unsigned x = a, y = b, product = 0;
        for (int bit = 0; bit < 8; ++bit) {
          if (y & 1) product ^= x;
          x <<= 1;
          if (x & 256) x ^= 0x11d;
          y >>= 1;
        }
        multiply[a][b] = uint8_t(product);
        if (product == 1) inverse[a] = uint8_t(b);
      }
      for (unsigned nibble = 0; nibble < 16; ++nibble) {
        low[a][nibble] = multiply[a][nibble];
        high[a][nibble] = multiply[a][nibble << 4];
      }
    }
  }
};
const Field& Gf() {
  static const Field field;
  return field;
}

#if defined(MINIRTC_RS_X86)
enum class SimdKind { kScalar, kSsse3, kAvx2 };

inline bool EnvEnabled(const char* name) {
#ifdef _MSC_VER
  char* buf = nullptr;
  size_t len = 0;
  if (_dupenv_s(&buf, &len, name) != 0 || !buf) return false;
  const bool on = buf[0] == '1' || buf[0] == 't' || buf[0] == 'T';
  std::free(buf);
  return on;
#else
  const char* v = std::getenv(name);
  return v && (v[0] == '1' || v[0] == 't' || v[0] == 'T');
#endif
}

inline SimdKind DetectSimdKind() {
  if (EnvEnabled("MINIRTC_FEC_FORCE_SCALAR")) return SimdKind::kScalar;
#ifdef _MSC_VER
  int info[4]{};
  __cpuid(info, 0);
  const int max_leaf = info[0];
  if (max_leaf < 1) return SimdKind::kScalar;
  __cpuid(info, 1);
  const bool has_ssse3 = (info[2] & (1 << 9)) != 0;
  const bool has_osxsave = (info[2] & (1 << 27)) != 0;
  const bool has_avx = (info[2] & (1 << 28)) != 0;
  if (max_leaf >= 7 && has_osxsave && has_avx && (_xgetbv(0) & 0x6) == 0x6) {
    __cpuidex(info, 7, 0);
    if ((info[1] & (1 << 5)) != 0) return SimdKind::kAvx2;
  }
  return has_ssse3 ? SimdKind::kSsse3 : SimdKind::kScalar;
#else
  if (__builtin_cpu_supports("avx2")) return SimdKind::kAvx2;
  if (__builtin_cpu_supports("ssse3")) return SimdKind::kSsse3;
  return SimdKind::kScalar;
#endif
}

inline SimdKind CpuSimd() {
  static const SimdKind kind = DetectSimdKind();
  return kind;
}

MINIRTC_TARGET_AVX2 inline size_t XorIntoAvx2(uint8_t* dst, const uint8_t* src,
                                              size_t size) {
  size_t i = 0;
  for (; i + 32 <= size; i += 32) {
    const __m256i d = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(dst + i));
    const __m256i s = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i));
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + i),
                        _mm256_xor_si256(d, s));
  }
  return i;
}

MINIRTC_TARGET_SSSE3 inline size_t XorIntoSsse3(uint8_t* dst, const uint8_t* src,
                                                size_t size) {
  size_t i = 0;
  for (; i + 16 <= size; i += 16) {
    const __m128i d = _mm_loadu_si128(reinterpret_cast<const __m128i*>(dst + i));
    const __m128i s = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + i));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + i), _mm_xor_si128(d, s));
  }
  return i;
}

MINIRTC_TARGET_AVX2 inline size_t MultiplyAddAvx2(uint8_t* dst,
                                                  const uint8_t* src,
                                                  size_t size,
                                                  uint8_t coefficient,
                                                  const Field& gf) {
  const __m256i low = _mm256_broadcastsi128_si256(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.low[coefficient].data())));
  const __m256i high = _mm256_broadcastsi128_si256(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.high[coefficient].data())));
  const __m256i mask = _mm256_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 32 <= size; i += 32) {
    const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i));
    const __m256i lo = _mm256_and_si256(v, mask);
    const __m256i hi = _mm256_and_si256(_mm256_srli_epi16(v, 4), mask);
    const __m256i prod = _mm256_xor_si256(_mm256_shuffle_epi8(low, lo),
                                          _mm256_shuffle_epi8(high, hi));
    const __m256i d = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(dst + i));
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + i),
                        _mm256_xor_si256(d, prod));
  }
  return i;
}

MINIRTC_TARGET_SSSE3 inline size_t MultiplyAddSsse3(uint8_t* dst,
                                                    const uint8_t* src,
                                                    size_t size,
                                                    uint8_t coefficient,
                                                    const Field& gf) {
  const __m128i low =
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.low[coefficient].data()));
  const __m128i high =
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.high[coefficient].data()));
  const __m128i mask = _mm_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 16 <= size; i += 16) {
    const __m128i v = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + i));
    const __m128i lo = _mm_and_si128(v, mask);
    const __m128i hi = _mm_and_si128(_mm_srli_epi16(v, 4), mask);
    const __m128i prod =
        _mm_xor_si128(_mm_shuffle_epi8(low, lo), _mm_shuffle_epi8(high, hi));
    const __m128i d = _mm_loadu_si128(reinterpret_cast<const __m128i*>(dst + i));
    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + i),
                     _mm_xor_si128(d, prod));
  }
  return i;
}

MINIRTC_TARGET_AVX2 inline __m256i BroadcastTableAvx2(const uint8_t* p) {
  return _mm256_broadcastsi128_si256(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(p)));
}

MINIRTC_TARGET_AVX2 inline void AccumRowAvx2(uint8_t* dst, size_t offset,
                                             const __m256i l, const __m256i h,
                                             const __m256i lo,
                                             const __m256i hi) {
  const __m256i prod =
      _mm256_xor_si256(_mm256_shuffle_epi8(l, lo), _mm256_shuffle_epi8(h, hi));
  const __m256i d =
      _mm256_loadu_si256(reinterpret_cast<const __m256i*>(dst + offset));
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + offset),
                      _mm256_xor_si256(d, prod));
}

MINIRTC_TARGET_AVX2 inline size_t MultiplyAdd4Avx2(
    uint8_t* dst0, uint8_t* dst1, uint8_t* dst2, uint8_t* dst3,
    const uint8_t* src, size_t size, const uint8_t c[4], const Field& gf) {
  const __m256i l0 = BroadcastTableAvx2(gf.low[c[0]].data());
  const __m256i h0 = BroadcastTableAvx2(gf.high[c[0]].data());
  const __m256i l1 = BroadcastTableAvx2(gf.low[c[1]].data());
  const __m256i h1 = BroadcastTableAvx2(gf.high[c[1]].data());
  const __m256i l2 = BroadcastTableAvx2(gf.low[c[2]].data());
  const __m256i h2 = BroadcastTableAvx2(gf.high[c[2]].data());
  const __m256i l3 = BroadcastTableAvx2(gf.low[c[3]].data());
  const __m256i h3 = BroadcastTableAvx2(gf.high[c[3]].data());
  const __m256i mask = _mm256_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 32 <= size; i += 32) {
    const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i));
    const __m256i lo = _mm256_and_si256(v, mask);
    const __m256i hi = _mm256_and_si256(_mm256_srli_epi16(v, 4), mask);
    AccumRowAvx2(dst0, i, l0, h0, lo, hi);
    AccumRowAvx2(dst1, i, l1, h1, lo, hi);
    AccumRowAvx2(dst2, i, l2, h2, lo, hi);
    AccumRowAvx2(dst3, i, l3, h3, lo, hi);
  }
  return i;
}

MINIRTC_TARGET_AVX2 inline size_t ScaleAvx2(uint8_t* dst, size_t size,
                                            uint8_t coefficient,
                                            const Field& gf) {
  const __m256i low = _mm256_broadcastsi128_si256(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.low[coefficient].data())));
  const __m256i high = _mm256_broadcastsi128_si256(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.high[coefficient].data())));
  const __m256i mask = _mm256_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 32 <= size; i += 32) {
    const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(dst + i));
    const __m256i lo = _mm256_and_si256(v, mask);
    const __m256i hi = _mm256_and_si256(_mm256_srli_epi16(v, 4), mask);
    _mm256_storeu_si256(
        reinterpret_cast<__m256i*>(dst + i),
        _mm256_xor_si256(_mm256_shuffle_epi8(low, lo),
                         _mm256_shuffle_epi8(high, hi)));
  }
  return i;
}

MINIRTC_TARGET_SSSE3 inline size_t ScaleSsse3(uint8_t* dst, size_t size,
                                              uint8_t coefficient,
                                              const Field& gf) {
  const __m128i low =
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.low[coefficient].data()));
  const __m128i high =
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(gf.high[coefficient].data()));
  const __m128i mask = _mm_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 16 <= size; i += 16) {
    const __m128i v = _mm_loadu_si128(reinterpret_cast<const __m128i*>(dst + i));
    const __m128i lo = _mm_and_si128(v, mask);
    const __m128i hi = _mm_and_si128(_mm_srli_epi16(v, 4), mask);
    _mm_storeu_si128(reinterpret_cast<__m128i*>(dst + i),
                     _mm_xor_si128(_mm_shuffle_epi8(low, lo),
                                   _mm_shuffle_epi8(high, hi)));
  }
  return i;
}

MINIRTC_TARGET_AVX2 inline size_t ScaleCopy4Avx2(
    uint8_t* dst0, uint8_t* dst1, uint8_t* dst2, uint8_t* dst3,
    const uint8_t* src, size_t size, const uint8_t c[4], const Field& gf) {
  const __m256i l0 = BroadcastTableAvx2(gf.low[c[0]].data());
  const __m256i h0 = BroadcastTableAvx2(gf.high[c[0]].data());
  const __m256i l1 = BroadcastTableAvx2(gf.low[c[1]].data());
  const __m256i h1 = BroadcastTableAvx2(gf.high[c[1]].data());
  const __m256i l2 = BroadcastTableAvx2(gf.low[c[2]].data());
  const __m256i h2 = BroadcastTableAvx2(gf.high[c[2]].data());
  const __m256i l3 = BroadcastTableAvx2(gf.low[c[3]].data());
  const __m256i h3 = BroadcastTableAvx2(gf.high[c[3]].data());
  const __m256i mask = _mm256_set1_epi8(0x0f);
  size_t i = 0;
  for (; i + 32 <= size; i += 32) {
    const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + i));
    const __m256i lo = _mm256_and_si256(v, mask);
    const __m256i hi = _mm256_and_si256(_mm256_srli_epi16(v, 4), mask);
    _mm256_storeu_si256(
        reinterpret_cast<__m256i*>(dst0 + i),
        _mm256_xor_si256(_mm256_shuffle_epi8(l0, lo), _mm256_shuffle_epi8(h0, hi)));
    _mm256_storeu_si256(
        reinterpret_cast<__m256i*>(dst1 + i),
        _mm256_xor_si256(_mm256_shuffle_epi8(l1, lo), _mm256_shuffle_epi8(h1, hi)));
    _mm256_storeu_si256(
        reinterpret_cast<__m256i*>(dst2 + i),
        _mm256_xor_si256(_mm256_shuffle_epi8(l2, lo), _mm256_shuffle_epi8(h2, hi)));
    _mm256_storeu_si256(
        reinterpret_cast<__m256i*>(dst3 + i),
        _mm256_xor_si256(_mm256_shuffle_epi8(l3, lo), _mm256_shuffle_epi8(h3, hi)));
  }
  return i;
}
#elif defined(MINIRTC_RS_NEON)
inline size_t MultiplyAdd4Neon(uint8_t* dst0, uint8_t* dst1, uint8_t* dst2,
                               uint8_t* dst3, const uint8_t* src, size_t size,
                               const uint8_t c[4], const Field& gf) {
  const uint8x16_t l0 = vld1q_u8(gf.low[c[0]].data());
  const uint8x16_t h0 = vld1q_u8(gf.high[c[0]].data());
  const uint8x16_t l1 = vld1q_u8(gf.low[c[1]].data());
  const uint8x16_t h1 = vld1q_u8(gf.high[c[1]].data());
  const uint8x16_t l2 = vld1q_u8(gf.low[c[2]].data());
  const uint8x16_t h2 = vld1q_u8(gf.high[c[2]].data());
  const uint8x16_t l3 = vld1q_u8(gf.low[c[3]].data());
  const uint8x16_t h3 = vld1q_u8(gf.high[c[3]].data());
  const uint8x16_t mask = vdupq_n_u8(0x0f);
  size_t i = 0;
  for (; i + 16 <= size; i += 16) {
    const uint8x16_t v = vld1q_u8(src + i);
    const uint8x16_t lo = vandq_u8(v, mask);
    const uint8x16_t hi = vshrq_n_u8(v, 4);
    auto accum = [&](uint8_t* dst, uint8x16_t l, uint8x16_t h) {
      const uint8x16_t prod = veorq_u8(vqtbl1q_u8(l, lo), vqtbl1q_u8(h, hi));
      vst1q_u8(dst + i, veorq_u8(vld1q_u8(dst + i), prod));
    };
    accum(dst0, l0, h0);
    accum(dst1, l1, h1);
    accum(dst2, l2, h2);
    accum(dst3, l3, h3);
  }
  return i;
}

inline size_t ScaleCopy4Neon(uint8_t* dst0, uint8_t* dst1, uint8_t* dst2,
                             uint8_t* dst3, const uint8_t* src, size_t size,
                             const uint8_t c[4], const Field& gf) {
  const uint8x16_t l0 = vld1q_u8(gf.low[c[0]].data());
  const uint8x16_t h0 = vld1q_u8(gf.high[c[0]].data());
  const uint8x16_t l1 = vld1q_u8(gf.low[c[1]].data());
  const uint8x16_t h1 = vld1q_u8(gf.high[c[1]].data());
  const uint8x16_t l2 = vld1q_u8(gf.low[c[2]].data());
  const uint8x16_t h2 = vld1q_u8(gf.high[c[2]].data());
  const uint8x16_t l3 = vld1q_u8(gf.low[c[3]].data());
  const uint8x16_t h3 = vld1q_u8(gf.high[c[3]].data());
  const uint8x16_t mask = vdupq_n_u8(0x0f);
  size_t i = 0;
  for (; i + 16 <= size; i += 16) {
    const uint8x16_t v = vld1q_u8(src + i);
    const uint8x16_t lo = vandq_u8(v, mask);
    const uint8x16_t hi = vshrq_n_u8(v, 4);
    vst1q_u8(dst0 + i, veorq_u8(vqtbl1q_u8(l0, lo), vqtbl1q_u8(h0, hi)));
    vst1q_u8(dst1 + i, veorq_u8(vqtbl1q_u8(l1, lo), vqtbl1q_u8(h1, hi)));
    vst1q_u8(dst2 + i, veorq_u8(vqtbl1q_u8(l2, lo), vqtbl1q_u8(h2, hi)));
    vst1q_u8(dst3 + i, veorq_u8(vqtbl1q_u8(l3, lo), vqtbl1q_u8(h3, hi)));
  }
  return i;
}
#endif

// dst ^= coefficient * src. Unaligned loads are supported; the scalar tail
// handles short/odd lengths without reading past the authenticated packet.
void MultiplyAdd(uint8_t* dst, const uint8_t* src, size_t size,
                 uint8_t coefficient, const Field& gf) {
  if (!coefficient) return;
  size_t i = 0;
  if (coefficient == 1) {
#if defined(MINIRTC_RS_NEON)
    for (; i + 16 <= size; i += 16)
      vst1q_u8(dst + i, veorq_u8(vld1q_u8(dst + i), vld1q_u8(src + i)));
#elif defined(MINIRTC_RS_X86)
    const SimdKind simd = CpuSimd();
    if (simd == SimdKind::kAvx2) {
      i = XorIntoAvx2(dst, src, size);
    } else if (simd == SimdKind::kSsse3) {
      i = XorIntoSsse3(dst, src, size);
    }
#endif
    for (; i < size; ++i) dst[i] ^= src[i];
    return;
  }
#if defined(MINIRTC_RS_NEON)
  const auto low = vld1q_u8(gf.low[coefficient].data());
  const auto high = vld1q_u8(gf.high[coefficient].data());
  const auto mask = vdupq_n_u8(15);
  for (; i + 16 <= size; i += 16) {
    const auto value = vld1q_u8(src + i);
    const auto product = veorq_u8(vqtbl1q_u8(low, vandq_u8(value, mask)),
                                  vqtbl1q_u8(high, vshrq_n_u8(value, 4)));
    vst1q_u8(dst + i, veorq_u8(vld1q_u8(dst + i), product));
  }
#elif defined(MINIRTC_RS_X86)
  const SimdKind simd = CpuSimd();
  if (simd == SimdKind::kAvx2) {
    i = MultiplyAddAvx2(dst, src, size, coefficient, gf);
  } else if (simd == SimdKind::kSsse3) {
    i = MultiplyAddSsse3(dst, src, size, coefficient, gf);
  }
#endif
  const auto& table = gf.multiply[coefficient];
  // Group independent lookups and XOR a word at a time on scalar targets.
  // memcpy keeps unaligned accesses and strict aliasing valid; constructing
  // the product as bytes also works on either host byte order.
  for (; i + 8 <= size; i += 8) {
    const uint8_t products[8] = {table[src[i]],     table[src[i + 1]],
                                 table[src[i + 2]], table[src[i + 3]],
                                 table[src[i + 4]], table[src[i + 5]],
                                 table[src[i + 6]], table[src[i + 7]]};
    uint64_t value, product;
    std::memcpy(&value, dst + i, sizeof(value));
    std::memcpy(&product, products, sizeof(product));
    value ^= product;
    std::memcpy(dst + i, &value, sizeof(value));
  }
  for (; i < size; ++i) dst[i] ^= table[src[i]];
}

void Scale(uint8_t* dst, size_t size, uint8_t coefficient, const Field& gf) {
  if (coefficient == 1) return;
  size_t i = 0;
#if defined(MINIRTC_RS_NEON)
  const auto low = vld1q_u8(gf.low[coefficient].data());
  const auto high = vld1q_u8(gf.high[coefficient].data());
  const auto mask = vdupq_n_u8(15);
  for (; i + 16 <= size; i += 16) {
    const auto value = vld1q_u8(dst + i);
    vst1q_u8(dst + i, veorq_u8(vqtbl1q_u8(low, vandq_u8(value, mask)),
                               vqtbl1q_u8(high, vshrq_n_u8(value, 4))));
  }
#elif defined(MINIRTC_RS_X86)
  const SimdKind simd = CpuSimd();
  if (simd == SimdKind::kAvx2) {
    i = ScaleAvx2(dst, size, coefficient, gf);
  } else if (simd == SimdKind::kSsse3) {
    i = ScaleSsse3(dst, size, coefficient, gf);
  }
#endif
  const auto& table = gf.multiply[coefficient];
  for (; i + 8 <= size; i += 8) {
    const uint8_t products[8] = {table[dst[i]],     table[dst[i + 1]],
                                 table[dst[i + 2]], table[dst[i + 3]],
                                 table[dst[i + 4]], table[dst[i + 5]],
                                 table[dst[i + 6]], table[dst[i + 7]]};
    std::memcpy(dst + i, products, sizeof(products));
  }
  for (; i < size; ++i) dst[i] = table[dst[i]];
}

inline void ScaleCopy(uint8_t* dst, const uint8_t* src, size_t size,
                      uint8_t coefficient, const Field& gf) {
  std::memcpy(dst, src, size);
  Scale(dst, size, coefficient, gf);
}

#if defined(MINIRTC_RS_X86) || defined(MINIRTC_RS_NEON)
inline void MultiplyAddTail(uint8_t* dst, const uint8_t* src, size_t offset,
                            size_t size, uint8_t coefficient, const Field& gf) {
  if (!coefficient || offset >= size) return;
  const auto& table = gf.multiply[coefficient];
  for (size_t i = offset; i < size; ++i) dst[i] ^= table[src[i]];
}

inline void ScaleCopyTail(uint8_t* dst, const uint8_t* src, size_t offset,
                          size_t size, uint8_t coefficient, const Field& gf) {
  if (offset >= size) return;
  const auto& table = gf.multiply[coefficient];
  for (size_t i = offset; i < size; ++i) dst[i] = table[src[i]];
}
#endif

void MultiplyAdd4(uint8_t* dst0, uint8_t* dst1, uint8_t* dst2, uint8_t* dst3,
                  const uint8_t* src, size_t size, const uint8_t c[4],
                  const Field& gf) {
#if defined(MINIRTC_RS_NEON)
  const size_t done =
      MultiplyAdd4Neon(dst0, dst1, dst2, dst3, src, size, c, gf);
  MultiplyAddTail(dst0, src, done, size, c[0], gf);
  MultiplyAddTail(dst1, src, done, size, c[1], gf);
  MultiplyAddTail(dst2, src, done, size, c[2], gf);
  MultiplyAddTail(dst3, src, done, size, c[3], gf);
  return;
#elif defined(MINIRTC_RS_X86)
  if (CpuSimd() == SimdKind::kAvx2) {
    const size_t done =
        MultiplyAdd4Avx2(dst0, dst1, dst2, dst3, src, size, c, gf);
    MultiplyAddTail(dst0, src, done, size, c[0], gf);
    MultiplyAddTail(dst1, src, done, size, c[1], gf);
    MultiplyAddTail(dst2, src, done, size, c[2], gf);
    MultiplyAddTail(dst3, src, done, size, c[3], gf);
    return;
  }
#endif
  MultiplyAdd(dst0, src, size, c[0], gf);
  MultiplyAdd(dst1, src, size, c[1], gf);
  MultiplyAdd(dst2, src, size, c[2], gf);
  MultiplyAdd(dst3, src, size, c[3], gf);
}

void ScaleCopy4(uint8_t* dst0, uint8_t* dst1, uint8_t* dst2, uint8_t* dst3,
                const uint8_t* src, size_t size, const uint8_t c[4],
                const Field& gf) {
#if defined(MINIRTC_RS_NEON)
  const size_t done = ScaleCopy4Neon(dst0, dst1, dst2, dst3, src, size, c, gf);
  ScaleCopyTail(dst0, src, done, size, c[0], gf);
  ScaleCopyTail(dst1, src, done, size, c[1], gf);
  ScaleCopyTail(dst2, src, done, size, c[2], gf);
  ScaleCopyTail(dst3, src, done, size, c[3], gf);
  return;
#elif defined(MINIRTC_RS_X86)
  if (CpuSimd() == SimdKind::kAvx2) {
    const size_t done =
        ScaleCopy4Avx2(dst0, dst1, dst2, dst3, src, size, c, gf);
    ScaleCopyTail(dst0, src, done, size, c[0], gf);
    ScaleCopyTail(dst1, src, done, size, c[1], gf);
    ScaleCopyTail(dst2, src, done, size, c[2], gf);
    ScaleCopyTail(dst3, src, done, size, c[3], gf);
    return;
  }
#endif
  ScaleCopy(dst0, src, size, c[0], gf);
  ScaleCopy(dst1, src, size, c[1], gf);
  ScaleCopy(dst2, src, size, c[2], gf);
  ScaleCopy(dst3, src, size, c[3], gf);
}

struct Coefficients {
  std::mutex initialize;
  std::atomic<bool> valid{false};
  std::array<std::array<uint8_t, kRsSmallMaxSources>, kRsSmallMaxRepairs>
      rows{};
};

const Coefficients* Matrix(size_t k, size_t r) {
  // Fixed 64-entry cache. Neither packet lengths nor attacker-controlled block
  // IDs create cache entries. Warm calls do not enter the OpenFEC mutex.
  static Coefficients cache[kRsSmallMaxSources][kRsSmallMaxRepairs];
  auto& entry = cache[k - 1][r - 1];
  if (entry.valid.load(std::memory_order_acquire)) return &entry;
  std::lock_guard<std::mutex> initialize(entry.initialize);
  if (entry.valid.load(std::memory_order_relaxed)) return &entry;
  {
    std::lock_guard<std::mutex> lock(OpenFecMutex());
    of_session_t* raw = nullptr;
    if (of_create_codec_instance(&raw, OF_CODEC_REED_SOLOMON_GF_2_M_STABLE,
                                 OF_ENCODER, 0) != OF_STATUS_OK) {
      if (raw) of_release_codec_instance(raw);
      return nullptr;
    }
    std::unique_ptr<of_session_t, decltype(&of_release_codec_instance)> session(
        raw, of_release_codec_instance);
    of_rs_2_m_parameters_t params{};
    params.m = 8;
    params.nb_source_symbols = static_cast<uint32_t>(k);
    params.nb_repair_symbols = static_cast<uint32_t>(r);
    params.encoding_symbol_length = kRsSmallMaxSources;
    if (of_set_fec_parameters(
            raw, reinterpret_cast<of_parameters_t*>(&params)) != OF_STATUS_OK)
      return nullptr;
    // Encoding the identity basis exposes G's repair rows without relying on
    // private OpenFEC structures or guessing its Vandermonde construction.
    std::array<std::array<uint8_t, kRsSmallMaxSources>, kRsSmallMaxSources>
        basis{};
    std::array<void*, kRsSmallMaxSources + kRsSmallMaxRepairs> pointers{};
    for (size_t i = 0; i < k; ++i) {
      basis[i][i] = 1;
      pointers[i] = basis[i].data();
    }
    for (size_t i = 0; i < r; ++i) {
      pointers[k + i] = entry.rows[i].data();
      if (of_build_repair_symbol(raw, pointers.data(),
                                 static_cast<uint32_t>(k + i)) != OF_STATUS_OK)
        return nullptr;
    }
  }
  // Publish only a fully built matrix. A transient allocation/library failure
  // above leaves this entry retryable, rather than poisoning it for the
  // process.
  entry.valid.store(true, std::memory_order_release);
  return &entry;
}
}  // namespace

bool SupportsSmallRs(size_t k, size_t r) {
#if defined(MINIRTC_FEC_FORCE_OPENFEC)
  (void)k;
  (void)r;
  return false;  // Reference backend for reproducible tests/benchmarks.
#else
  return k && k <= kRsSmallMaxSources && r && r <= kRsSmallMaxRepairs;
#endif
}

bool EncodeSmallRs(const FecSymbols& sources, size_t r, FecSymbols* repairs) {
  const auto* matrix = Matrix(sources.size(), r);
  if (!matrix) return false;
  const auto& gf = Gf();
  const size_t k = sources.size();
  const size_t size = sources.front().size();
  repairs->resize(r);
  for (size_t row = 0; row < r; ++row) (*repairs)[row].resize(size);

  size_t row = 0;
  for (; row + 4 <= r; row += 4) {
    const uint8_t c0[4] = {matrix->rows[row][0], matrix->rows[row + 1][0],
                           matrix->rows[row + 2][0], matrix->rows[row + 3][0]};
    uint8_t* d0 = (*repairs)[row].data();
    uint8_t* d1 = (*repairs)[row + 1].data();
    uint8_t* d2 = (*repairs)[row + 2].data();
    uint8_t* d3 = (*repairs)[row + 3].data();
    ScaleCopy4(d0, d1, d2, d3, sources[0].data(), size, c0, gf);
    for (size_t col = 1; col < k; ++col) {
      const uint8_t c[4] = {matrix->rows[row][col], matrix->rows[row + 1][col],
                            matrix->rows[row + 2][col],
                            matrix->rows[row + 3][col]};
      MultiplyAdd4(d0, d1, d2, d3, sources[col].data(), size, c, gf);
    }
  }
  for (; row < r; ++row) {
    uint8_t* d = (*repairs)[row].data();
    ScaleCopy(d, sources[0].data(), size, matrix->rows[row][0], gf);
    for (size_t col = 1; col < k; ++col)
      MultiplyAdd(d, sources[col].data(), size, matrix->rows[row][col], gf);
  }
  return true;
}

bool DecodeSmallRs(size_t k, size_t r, size_t size,
                   const std::vector<bool>& seen, FecSymbols* symbols) {
  std::array<size_t, kRsSmallMaxRepairs> missing{}, repair_ids{};
  size_t count = 0, available = 0;
  for (size_t i = 0; i < k; ++i) {
    if (seen[i]) continue;
    if (count == r) return false;
    missing[count++] = i;
  }
  if (!count) return true;
  for (size_t i = 0; i < r && available < count; ++i)
    if (seen[k + i]) repair_ids[available++] = i;
  if (available < count) return false;
  const auto* matrix = Matrix(k, r);
  if (!matrix) return false;
  const auto& gf = Gf();
  std::array<std::array<uint8_t, kRsSmallMaxRepairs>, kRsSmallMaxRepairs>
      reduced{};
  // Subtract known sources. Only the m missing source symbols are unknown,
  // so solve an m*m system (m <= 16), not a k*k system.
  for (size_t row = 0; row < count; ++row) {
    const auto& coefficients = matrix->rows[repair_ids[row]];
    std::memcpy((*symbols)[missing[row]].data(),
                (*symbols)[k + repair_ids[row]].data(), size);
    for (size_t col = 0; col < count; ++col)
      reduced[row][col] = coefficients[missing[col]];
  }
  size_t row = 0;
  for (; row + 4 <= count; row += 4) {
    const auto& r0 = matrix->rows[repair_ids[row]];
    const auto& r1 = matrix->rows[repair_ids[row + 1]];
    const auto& r2 = matrix->rows[repair_ids[row + 2]];
    const auto& r3 = matrix->rows[repair_ids[row + 3]];
    uint8_t* d0 = (*symbols)[missing[row]].data();
    uint8_t* d1 = (*symbols)[missing[row + 1]].data();
    uint8_t* d2 = (*symbols)[missing[row + 2]].data();
    uint8_t* d3 = (*symbols)[missing[row + 3]].data();
    for (size_t col = 0; col < k; ++col) {
      if (!seen[col]) continue;
      const uint8_t c[4] = {r0[col], r1[col], r2[col], r3[col]};
      MultiplyAdd4(d0, d1, d2, d3, (*symbols)[col].data(), size, c, gf);
    }
  }
  for (; row < count; ++row) {
    const auto& coefficients = matrix->rows[repair_ids[row]];
    uint8_t* rhs = (*symbols)[missing[row]].data();
    for (size_t col = 0; col < k; ++col)
      if (seen[col])
        MultiplyAdd(rhs, (*symbols)[col].data(), size, coefficients[col], gf);
  }
  for (size_t col = 0; col < count; ++col) {
    size_t pivot = col;
    while (pivot < count && !reduced[pivot][col]) ++pivot;
    if (pivot == count) return false;
    if (pivot != col) {
      std::swap(reduced[pivot], reduced[col]);
      std::swap((*symbols)[missing[pivot]], (*symbols)[missing[col]]);
    }
    const uint8_t scale = gf.inverse[reduced[col][col]];
    for (size_t j = col; j < count; ++j)
      reduced[col][j] = gf.multiply[scale][reduced[col][j]];
    Scale((*symbols)[missing[col]].data(), size, scale, gf);
    for (size_t row = 0; row < count; ++row) {
      if (row == col) continue;
      const uint8_t factor = reduced[row][col];
      if (!factor) continue;
      for (size_t j = col; j < count; ++j)
        reduced[row][j] ^= gf.multiply[factor][reduced[col][j]];
      MultiplyAdd((*symbols)[missing[row]].data(),
                  (*symbols)[missing[col]].data(), size, factor, gf);
    }
  }
  return true;
}
}  // namespace minirtc
