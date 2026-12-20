#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "i444_frame.h"

namespace {
using namespace minirtc;

void Check(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}

void Fill(std::vector<uint8_t>& pixels) {
  uint32_t state = 0x735a;
  for (auto& byte : pixels) {
    state = state * 1664525u + 1013904223u;
    byte = static_cast<uint8_t>(state >> 24);
  }
}

void CheckNv12(const MiniRtcNativeVideoFrame& frame) {
  const int w = frame.width, h = frame.height;
  const auto& p = frame.payload.cpu_i444;
  std::vector<uint8_t> result(w * h * 3 / 2 + 2, 0xa5);
  auto* dst = result.data() + 1;
  const auto bytes = result.size() - 2;
  Check(!I444ToNv12(frame, dst, bytes - 1), "short NV12 destination rejected");
  Check(I444ToNv12(frame, dst, bytes), "NV12 conversion succeeded");
  Check(result.front() == 0xa5 && result.back() == 0xa5, "NV12 destination boundaries");
  for (int y = 0; y < h; y += 2) {
    for (int x = 0; x < w; x += 2) {
      int us = 0, vs = 0;
      for (int j = y; j < y + 2; ++j) {
        for (int i = x; i < x + 2; ++i) {
          const int l = p.planes[0][j * p.strides[0] + i];
          const int u = p.planes[1][j * p.strides[1] + i] - 128;
          const int v = p.planes[2][j * p.strides[2] + i] - 128;
          int luma = (14071 * l + 1429 * u + 2759 * v + 8192) >> 14;
          Check(dst[j * w + i] == std::clamp(luma + 16, 16, 235), "limited-range luma mismatch");
          us += u;
          vs += v;
        }
      }
      const auto* uv = dst + w * h + (y / 2) * w + x;
      Check(uv[0] == std::clamp(128 + ((14246 * us - 1593 * vs + 32768) >> 16), 16, 240) &&
            uv[1] == std::clamp(128 + ((14154 * vs - 1043 * us + 32768) >> 16), 16, 240),
            "2x2 interleaved chroma mismatch");
    }
  }
}

void CheckRgb(int w, int h, bool rgba) {
  const int pitch = 4 * w + 7;
  std::vector<uint8_t> pixels(1 + pitch * h);
  Fill(pixels);
  auto* src = pixels.data() + 1;
  for (int i = 0; i < (std::min)(w, 8); ++i) {
    for (int c = 0; c < 3; ++c) src[i * 4 + c] = (i & (1 << c)) ? 255 : 0;
  }
  I444FramePool pool;
  const auto* image = pool.Convert(src, pitch, w, h, rgba);
  Check(image && ValidI444(*image), "padded unaligned RGB conversion succeeded");
  const auto& planes = image->payload.cpu_i444;
#if defined(__x86_64__) || defined(_M_X64)
  // Exercise the SSE2 implementation even on a machine that dispatches AVX2.
  if (w >= 8) {
    uint8_t y[8], u[8], v[8];
    i444_detail::RgbRowSse2(src, y, u, v, 8, rgba);
    for (int i = 0; i < 8; ++i) {
      const auto* rgb = src + 4 * i;
      const auto expected = RgbToI444(rgb[rgba ? 0 : 2], rgb[1], rgb[rgba ? 2 : 0]);
      Check(y[i] == expected[0] && u[i] == expected[1] && v[i] == expected[2],
            "SSE2 saturated RGB conversion mismatch");
    }
  }
#endif
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      const auto* rgb = src + j * pitch + 4 * i;
      const auto expected = RgbToI444(rgb[rgba ? 0 : 2], rgb[1], rgb[rgba ? 2 : 0]);
      for (int c = 0; c < 3; ++c)
        Check(planes.planes[c][j * planes.strides[c] + i] == expected[c], "RGB channel mismatch");
    }
  }
  CheckNv12(*image);
  if (w == 3840) {
    using Clock = std::chrono::steady_clock;
    std::array<double, 9> samples{};
    for (double& sample : samples) {
      const auto start = Clock::now();
      Check(pool.Convert(src, pitch, w, h, rgba) != nullptr, "reuse capture buffer");
      sample = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    }
    std::sort(samples.begin(), samples.end());
    std::printf("4K BGRA -> I444 median %.3f ms\n", samples[samples.size() / 2]);
  }
}
}  // namespace

int main() {
  for (int w : {2, 6, 8, 14, 16, 18, 24, 30, 32, 34, 66}) {
    CheckRgb(w, 14, false);
    CheckRgb(w, 18, true);
  }
  CheckRgb(1922, 1082, true);
  CheckRgb(3840, 2160, false);
  MiniRtcNativeVideoFrame frame{};
  frame.type = MiniRtcNativeVideoFrameCpuI444;
  frame.width = 62;
  frame.height = 20;
  std::vector<uint8_t> storage(3 * 80 * frame.height);
  Fill(storage);
  frame.payload.cpu_i444 = {{storage.data() + 1, storage.data() + 1601, storage.data() + 3201},
                            {63, 68, 79}, 8, 0};
  CheckNv12(frame);
  {
    minirtc::I444FramePool pq_pool;
    const uint32_t packed[6] = {0, 512u << 10, 0, 1023u | (66u << 10) | (955u << 20), 3u, 0};
    const auto* pq = pq_pool.UnpackPq(reinterpret_cast<const uint8_t*>(packed), 12, 2, 2);
    if (!pq || !minirtc::ValidI444(*pq) || minirtc::I444Size(*pq) != 24) return 1;
    const auto& codes = pq->payload.cpu_i444;
    if (!codes.hdr10 || !codes.msb_aligned || codes.bit_depth != 10 ||
        reinterpret_cast<const uint16_t*>(codes.planes[0])[2] != (1023 << 6) ||
        reinterpret_cast<const uint16_t*>(codes.planes[1])[2] != (66 << 6) ||
        reinterpret_cast<const uint16_t*>(codes.planes[2])[2] != (955 << 6)) return 1;
    uint16_t limited[8] = {0, 0, 7, 0, 0, 7, 0, 0};
    minirtc::WriteMain10(*pq, reinterpret_cast<uint8_t*>(limited), 6,
                         reinterpret_cast<uint8_t*>(limited + 6), nullptr, 4);
    Check(limited[0] == 64 * 64 && limited[3] == 940 * 64 && limited[2] == 7 && limited[5] == 7,
          "P010 black, white and stride padding");
    Check(limited[6] == 191 * 64 && limited[7] == 273 * 64, "P010 box filter before rounding");
    const uint32_t grey[4] = {512u << 10 | 512u << 20, 512u << 10 | 512u << 20,
                              512u << 10 | 512u << 20, 512u << 10 | 512u << 20};
    pq = pq_pool.UnpackPq(reinterpret_cast<const uint8_t*>(grey), 8, 2, 2);
    minirtc::WriteMain10(*pq, reinterpret_cast<uint8_t*>(limited), 6,
                         reinterpret_cast<uint8_t*>(limited + 6), reinterpret_cast<uint8_t*>(limited + 7), 2);
    Check(limited[6] == 512 * 64 && limited[7] == 512 * 64, "Main10 neutral chroma");
    const auto* sdr = pq_pool.Acquire(2, 2)->Descriptor();
    if (sdr->payload.cpu_i444.hdr10 || minirtc::I444Size(*sdr) != 12) return 1;
  }
  std::puts("i444_conversion_test passed");
}
