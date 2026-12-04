#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "api/sdr_color.h"
#include "libyuv/planar_functions.h"
#include "libyuv/scale.h"
#include "media/resolution_adapter/nv12_scaler.h"

namespace {

void ScalarReferenceNormalize(uint8_t* nv12, int width, int height,
                              bool full_range, bool bt709) {
  if ((!full_range && !bt709) || !nv12 || width <= 0 || height <= 0 ||
      ((width | height) & 1)) {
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

int ScaleNv12ViaI420Legacy(const uint8_t* src_y, int src_stride_y,
                           const uint8_t* src_uv, int src_stride_uv,
                           int src_width, int src_height, uint8_t* dst_y,
                           int dst_stride_y, uint8_t* dst_uv, int dst_stride_uv,
                           int dst_width, int dst_height,
                           libyuv::FilterMode filtering,
                           std::vector<uint8_t>* scratch_buffer) {
  const int scw = src_width / 2, sch = src_height / 2;
  const int dcw = dst_width / 2, dch = dst_height / 2;
  const size_t scsz = size_t(scw) * sch, dcsz = size_t(dcw) * dch;
  scratch_buffer->resize(2 * scsz + 2 * dcsz);
  uint8_t* su = scratch_buffer->data();
  uint8_t* sv = su + scsz;
  uint8_t* du = sv + scsz;
  uint8_t* dv = du + dcsz;
  libyuv::SplitUVPlane(src_uv, src_stride_uv, su, scw, sv, scw, scw, sch);
  int r = libyuv::I420Scale(src_y, src_stride_y, su, scw, sv, scw, src_width,
                            src_height, dst_y, dst_stride_y, du, dcw, dv, dcw,
                            dst_width, dst_height, filtering);
  if (r != 0) return r;
  libyuv::MergeUVPlane(du, dcw, dv, dcw, dst_uv, dst_stride_uv, dcw, dch);
  return 0;
}

}  // namespace

int main() {
  // 1. Exhaustive parity test across all 256x256 chroma pairs + sampled luma
  //    for all three conversion modes and odd widths (e.g. 514 = 16*32 + 2).
  const int w = 514;
  const int h = 512;
  const size_t nv12_sz = size_t(w) * h * 3 / 2;
  std::vector<uint8_t> base(nv12_sz);
  for (int row = 0; row < h; ++row) {
    for (int col = 0; col < w; ++col) {
      base[size_t(row) * w + col] = static_cast<uint8_t>((row * 7 + col * 13) & 0xFF);
    }
  }
  uint8_t* uv = base.data() + size_t(w) * h;
  for (int r = 0; r < h / 2; ++r) {
    for (int c = 0; c < w; c += 2) {
      const int idx = r * (w / 2) + (c / 2);
      uv[size_t(r) * w + c] = static_cast<uint8_t>(idx & 0xFF);
      uv[size_t(r) * w + c + 1] = static_cast<uint8_t>((idx >> 8) & 0xFF);
    }
  }

  for (int mode = 0; mode < 3; ++mode) {
    const bool full_range = (mode == 0 || mode == 2);
    const bool bt709 = (mode == 1 || mode == 2);
    std::vector<uint8_t> simd = base;
    std::vector<uint8_t> ref = base;
    minirtc::SdrColor color{full_range, bt709};
    color.Normalize(simd.data(), w, h);
    ScalarReferenceNormalize(ref.data(), w, h, full_range, bt709);

    int max_diff = 0;
    for (size_t i = 0; i < nv12_sz; ++i) {
      const int d = std::abs(int(simd[i]) - int(ref[i]));
      if (d > max_diff) max_diff = d;
    }
    std::printf("SdrColor parity full=%d bt709=%d: max_diff=%d LSB\n",
                full_range ? 1 : 0, bt709 ? 1 : 0, max_diff);
    if (max_diff > 1) {
      std::fprintf(stderr, "FAIL: max_diff=%d > 1\n", max_diff);
      return 1;
    }
  }

  // 2. Benchmark 4K (3840x2160) SdrColor scalar vs SIMD.
  const int w4k = 3840, h4k = 2160;
  std::vector<uint8_t> buf4k(size_t(w4k) * h4k * 3 / 2, 128);
  for (size_t i = 0; i < buf4k.size(); ++i) buf4k[i] = static_cast<uint8_t>(i & 0xFF);
  constexpr int kIters = 10;
  auto bench_sdr = [&](bool use_simd, bool full_range, bool bt709) {
    std::vector<uint8_t> work = buf4k;
    minirtc::SdrColor color{full_range, bt709};
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) {
      if (use_simd) {
        color.Normalize(work.data(), w4k, h4k);
      } else {
        ScalarReferenceNormalize(work.data(), w4k, h4k, full_range, bt709);
      }
    }
    auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count() / kIters;
  };
  std::printf("BENCH 4K SdrColor full+bt709: scalar=%.2f ms/frame, simd=%.2f ms/frame\n",
              bench_sdr(false, true, true), bench_sdr(true, true, true));
  std::printf("BENCH 4K SdrColor full-only:  scalar=%.2f ms/frame, simd=%.2f ms/frame\n",
              bench_sdr(false, true, false), bench_sdr(true, true, false));

  // 3. Test neutral chroma preservation + benchmark 4K->1080p NV12 scaling.
  std::vector<uint8_t> neutral_src(size_t(w4k) * h4k * 3 / 2, 128);
  const int dw = 1920, dh = 1080;
  std::vector<uint8_t> dst_new(size_t(dw) * dh * 3 / 2, 0);
  std::vector<uint8_t> dst_old(size_t(dw) * dh * 3 / 2, 0);
  std::vector<uint8_t> scratch;
  minirtc::ScaleNv12ViaI420(neutral_src.data(), w4k, neutral_src.data() + size_t(w4k) * h4k,
                            w4k, w4k, h4k, dst_new.data(), dw,
                            dst_new.data() + size_t(dw) * dh, dw, dw, dh,
                            libyuv::kFilterBox, &scratch);
  int neutral_max_err = 0;
  for (size_t i = 0; i < dst_new.size(); ++i) {
    neutral_max_err = std::max(neutral_max_err, std::abs(int(dst_new[i]) - 128));
  }
  std::printf("NV12Scale neutral chroma (128) max_err=%d, scratch_cap=%zu\n",
              neutral_max_err, scratch.capacity());
  if (neutral_max_err != 0) {
    std::fprintf(stderr, "FAIL: NV12Scale neutral chroma error=%d != 0\n",
                 neutral_max_err);
    return 1;
  }

  auto bench_scale = [&](bool legacy) {
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) {
      if (legacy) {
        ScaleNv12ViaI420Legacy(buf4k.data(), w4k, buf4k.data() + size_t(w4k) * h4k, w4k,
                               w4k, h4k, dst_old.data(), dw,
                               dst_old.data() + size_t(dw) * dh, dw, dw, dh,
                               libyuv::kFilterBox, &scratch);
      } else {
        minirtc::ScaleNv12ViaI420(buf4k.data(), w4k, buf4k.data() + size_t(w4k) * h4k, w4k,
                                  w4k, h4k, dst_new.data(), dw,
                                  dst_new.data() + size_t(dw) * dh, dw, dw, dh,
                                  libyuv::kFilterBox, &scratch);
      }
    }
    auto t1 = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::milli>(t1 - t0).count() / kIters;
  };
  std::printf("BENCH 4K->1080p NV12 kFilterBox: via_i420=%.2f ms/frame, direct_nv12=%.2f ms/frame\n",
              bench_scale(true), bench_scale(false));

  std::printf("sdr_color_simd_test: PASS\n");
  return 0;
}
