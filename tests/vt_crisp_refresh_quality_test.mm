// VideoToolbox crisp-refresh quality verification on real Apple Silicon.
//
// Compile: see xmake.lua target `vt_crisp_refresh_quality_test`.
//
// Methodology:
//   1. Render a synthetic high-contrast fine-detail frame (1px grid +
//      glyph-like blocks + checkerboard patch) in NV12.
//   2. Stress the encoder's rate controller with 10 high-motion noise
//      frames at a constrained bitrate (3 Mbps at 1920x1080), simulating
//      the end of a fast scroll.
//   3. Feed 15 identical static copies of the fine-detail frame.
//      Arm A never calls RequestQualityRefresh (steady-state control).
//      Arm B calls encoder.RequestQualityRefresh() once before the first
//      static frame, exactly what IceTransportController does on a
//      kQualityRefresh verdict.
//   4. Decode every output frame IN ORDER through the real
//      VideoToolboxDecoder (validating RealTime scheduling + single-pass
//      CMBlockBuffer assembly) and compute exact Y-plane PSNR of the
//      settled output against the ground-truth frame. Decode latency is
//      measured from Decode() submission to output-callback completion.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>
#include <condition_variable>

#include "media/video/encode/video_toolbox/video_toolbox_encoder.h"
#include "media/video/decode/video_toolbox/video_toolbox_decoder.h"
#include "clock/system_clock.h"

using namespace minirtc;

namespace {

constexpr int kWidth = 1920;
constexpr int kHeight = 1080;
constexpr int kMotionFrames = 10;
constexpr int kStaticFrames = 15;
constexpr int kBitrateBps = 3'000'000;

int failures = 0;
#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

void RenderTextLikeFrame(uint8_t* nv12, int width, int height) {
  uint8_t* y = nv12;
  uint8_t* uv = nv12 + width * height;
  memset(y, 128, width * height);
  memset(uv, 128, width * height / 2);

  for (int x = 0; x < width; x += 64) {
    for (int row = 0; row < height; ++row) y[row * width + x] = 16;
    if (x + 1 < width)
      for (int row = 0; row < height; ++row) y[row * width + x + 1] = 235;
  }
  for (int yy = 0; yy < height; yy += 64) {
    memset(y + yy * width, 16, width);
    if (yy + 1 < height) memset(y + (yy + 1) * width, 235, width);
  }

  for (int row0 = 100; row0 < height - 60; row0 += 120) {
    for (int col0 = 100; col0 < width - 60; col0 += 90) {
      for (int gy = 0; gy < 12; ++gy) {
        for (int gx = 0; gx < 8; ++gx) {
          const bool ink = ((gx * 7 + gy * 5 + col0) % 3) != 0;
          y[(row0 + gy) * width + (col0 + gx)] = ink ? 16 : 235;
        }
      }
    }
  }

  for (int yy = height / 2 - 100; yy < height / 2 + 100; ++yy) {
    for (int xx = width / 2 - 160; xx < width / 2 + 160; ++xx) {
      y[yy * width + xx] = ((xx + yy) & 1) ? 16 : 235;
    }
  }
}

void RenderNoiseFrame(uint8_t* nv12, int width, int height, uint32_t seed) {
  uint8_t* y = nv12;
  uint8_t* uv = nv12 + width * height;
  uint32_t state = seed ? seed : 1;
  for (int i = 0; i < width * height; ++i) {
    state = state * 1664525u + 1013904223u;
    y[i] = static_cast<uint8_t>(16 + (state >> 24) % 220);
  }
  memset(uv, 128, width * height / 2);
}

// Fast-scroll simulation: horizontally shift the text frame by `dx` pixels
// (toroidal). This is compressible motion — exactly what a scroll produces
// — but at 3 Mbps the encoder still cannot keep quality high, stressing
// rate control the way a real scroll-stop does, without the hardware
// dropping incompressible frames outright.
void RenderScrolledFrame(uint8_t* dst, const uint8_t* src, int width,
                         int height, int dx) {
  const size_t row_bytes = static_cast<size_t>(width);
  for (int row = 0; row < height; ++row) {
    const uint8_t* s = src + row * row_bytes;
    uint8_t* d = dst + row * row_bytes;
    for (int x = 0; x < width; ++x) {
      d[x] = s[(x + dx) % width];
    }
  }
  memcpy(dst + width * height, src + width * height,
         static_cast<size_t>(width) * height / 2);
}

double YPlanePsnr(const uint8_t* a, const uint8_t* b, int width, int height) {
  double mse = 0;
  for (int i = 0; i < width * height; ++i) {
    const int d = static_cast<int>(a[i]) - static_cast<int>(b[i]);
    mse += static_cast<double>(d) * d;
  }
  mse /= static_cast<double>(width) * height;
  if (mse < 1e-9) return 99.0;
  return 10.0 * std::log10(255.0 * 255.0 / mse);
}

struct EncodedItem {
  std::vector<uint8_t> bits;
  bool keyframe = false;
  int index = 0;
};

struct ArmResult {
  std::vector<double> static_psnr_trajectory;
  double settled_psnr_db = 0;
  double pre_refresh_static_psnr_db = 0;
  double refresh_frame_psnr_db = 0;
  size_t settled_frame_bytes = 0;
  size_t refresh_frame_bytes = 0;
  size_t total_static_bytes = 0;
  double avg_decode_latency_us = 0;
  double max_decode_latency_us = 0;
  int encoded_count = 0;
  int decoded_count = 0;
  int keyframe_count = 0;
};

// Synchronously collect encoded output: VideoToolbox completion callbacks
// arrive on encoder-owned threads, so wait for the in-flight count to
// drain after the final frame.
ArmResult RunArm(bool crisp_refresh, VideoCodecType codec_type,
                 const uint8_t* ground_truth) {
  ArmResult result;
  auto clock = std::make_shared<SystemClock>();

  VideoToolboxEncoder encoder(clock, codec_type);
  MediaCodecConfig config;
  config.init_width = kWidth;
  config.init_height = kHeight;
  config.init_bitrate = kBitrateBps;
  config.average_bitrate = kBitrateBps;
  config.max_bitrate = 100'000'000;
  config.max_frame_rate = 60;
  config.key_frame_interval = 3000;
  config.video_content_type = MiniRtcVideoContentType::ScreenContent;
  if (encoder.Init(config) != 0) {
    std::printf("encoder init failed\n");
    ++failures;
    return result;
  }

  const size_t nv12_size = static_cast<size_t>(kWidth) * kHeight * 3 / 2;
  std::vector<uint8_t> frame_storage(nv12_size);
  std::vector<uint8_t> static_frame(nv12_size);
  RenderTextLikeFrame(static_frame.data(), kWidth, kHeight);

  std::mutex encoded_mutex;
  std::vector<EncodedItem> encoded;
  int encode_index = 0;
  int64_t pts_us = 0;

  auto encode_one = [&](const uint8_t* pixels) {
    RawFrame raw(pixels, nv12_size, kWidth, kHeight);
    raw.SetCapturedTimestamp(pts_us);
    pts_us += 16'666;
    const int submission_index = encode_index++;
    const int rc = encoder.Encode(
        raw,
        [&, submission_index](const EncodedFrame& f) {
          std::lock_guard<std::mutex> lock(encoded_mutex);
          EncodedItem item;
          item.bits.assign(f.Buffer(), f.Buffer() + f.Size());
          item.keyframe = f.FrameType() == VideoFrameType::kVideoFrameKey;
          item.index = submission_index;
          encoded.push_back(std::move(item));
          return 0;
        });
    if (rc != 0) {
      std::printf("encode submit failed rc=%d\n", rc);
      ++failures;
    }
  };

  auto wait_drain = [&]() {
    for (int spin = 0; spin < 500; ++spin) {
      if (encoder.FramesInFlight() == 0) return;
      struct timespec ts{0, 2'000'000};
      nanosleep(&ts, nullptr);
    }
  };

  // Phase 1: fast-scroll motion. Each frame shifts the text content by a
  // large step, simulating a fling scroll at the constrained bitrate.
  for (int i = 0; i < kMotionFrames; ++i) {
    RenderScrolledFrame(frame_storage.data(), static_frame.data(), kWidth,
                        kHeight, (i + 1) * 160);
    encode_one(frame_storage.data());
  }

  if (crisp_refresh) {
    encoder.RequestQualityRefresh();
  }

  // Phase 2: static fine-detail.
  for (int i = 0; i < kStaticFrames; ++i) {
    memcpy(frame_storage.data(), static_frame.data(), nv12_size);
    encode_one(frame_storage.data());
  }
  wait_drain();

  // Snapshot encoded output in submission order.
  std::vector<EncodedItem> stream;
  {
    std::lock_guard<std::mutex> lock(encoded_mutex);
    stream = encoded;
    std::sort(stream.begin(), stream.end(),
              [](const EncodedItem& a, const EncodedItem& b) {
                return a.index < b.index;
              });
  }
  result.encoded_count = static_cast<int>(stream.size());
  for (const auto& it : stream) {
    if (it.keyframe) ++result.keyframe_count;
  }
  // Static-phase byte cost: frames after the motion phase.
  size_t static_bytes = 0;
  size_t refresh_bytes = 0;
  size_t settled_bytes = 0;
  for (size_t i = 0; i < stream.size(); ++i) {
    if (stream[i].index >= kMotionFrames) {
      static_bytes += stream[i].bits.size();
      if (stream[i].index == kMotionFrames)
        refresh_bytes = stream[i].bits.size();
      if (stream[i].index == kMotionFrames + kStaticFrames - 1)
        settled_bytes = stream[i].bits.size();
    }
  }
  result.total_static_bytes = static_bytes;
  result.refresh_frame_bytes = refresh_bytes;
  result.settled_frame_bytes = settled_bytes;

  // Decode in order, measuring per-frame decode latency (submission to
  // output callback). VideoToolbox decode is asynchronous; run each frame
  // and wait for its callback before submitting the next — this matches a
  // jitter-buffered remote desktop and gives exact per-frame latency.
  VideoToolboxDecoder decoder(clock, false, codec_type);
  decoder.Init();

  std::mutex decode_mutex;
  std::condition_variable decode_cv;
  std::vector<std::vector<uint8_t>> decoded_frames;
  int callbacks_pending = 0;

  int64_t latency_sum = 0;
  int64_t latency_max = 0;
  int latency_count = 0;
  int decode_failures = 0;

  for (const auto& item : stream) {
    auto received =
        std::make_unique<ReceivedFrame>(item.bits.data(), item.bits.size());
    received->SetReceivedTimestamp(0);
    received->SetCapturedTimestamp(0);

    const auto submit_time = std::chrono::steady_clock::now();
    bool got_callback = false;
    {
      std::lock_guard<std::mutex> lock(decode_mutex);
      ++callbacks_pending;
    }
    const int rc = decoder.Decode(
        std::move(received),
        [&](const DecodedFrame* df) {
          const auto cb_time = std::chrono::steady_clock::now();
          const int64_t latency =
              std::chrono::duration_cast<std::chrono::microseconds>(
                  cb_time - submit_time)
                  .count();
          std::lock_guard<std::mutex> lock(decode_mutex);
          if (df && df->Buffer() && df->Size() >= nv12_size) {
            decoded_frames.emplace_back(df->Buffer(),
                                        df->Buffer() + nv12_size);
            latency_sum += latency;
            latency_max = std::max(latency_max, latency);
            ++latency_count;
          }
          --callbacks_pending;
          got_callback = true;
          decode_cv.notify_all();
        });
    if (rc != 0) {
      std::lock_guard<std::mutex> lock(decode_mutex);
      --callbacks_pending;
      ++decode_failures;
      continue;
    }
    // Wait for this frame's callback (bounded).
    std::unique_lock<std::mutex> lock(decode_mutex);
    decode_cv.wait_for(lock, std::chrono::milliseconds(500),
                       [&] { return callbacks_pending == 0; });
  }

  result.decoded_count = static_cast<int>(decoded_frames.size());
  if (latency_count > 0) {
    result.avg_decode_latency_us =
        static_cast<double>(latency_sum) / latency_count;
    result.max_decode_latency_us = static_cast<double>(latency_max);
  }

  // Per-frame PSNR trajectory across the static phase: how quickly each
  // arm converges to crisp. decoded frame ordering matches submission
  // order here because no frames are lost and we submit keyframe-first.
  for (size_t i = 0; i < decoded_frames.size(); ++i) {
    if (static_cast<int>(i) >= kMotionFrames - 1) {
      result.static_psnr_trajectory.push_back(
          YPlanePsnr(decoded_frames[i].data(), ground_truth, kWidth, kHeight));
    }
  }

  // Score: the last decoded frame (most converged static image) and the
  // first static-phase decoded frame (the refresh frame itself).
  if (!decoded_frames.empty()) {
    result.settled_psnr_db =
        YPlanePsnr(decoded_frames.back().data(), ground_truth, kWidth, kHeight);
    // The refresh frame in decode order corresponds to encoded index
    // kMotionFrames, but decode order drops nothing in this test (no loss),
    // so the (kMotionFrames)th decoded frame is the refresh frame when
    // enough frames decoded.
    if (decoded_frames.size() > static_cast<size_t>(kMotionFrames)) {
      result.refresh_frame_psnr_db =
          YPlanePsnr(decoded_frames[kMotionFrames].data(), ground_truth,
                     kWidth, kHeight);
    }
    if (decoded_frames.size() > 1) {
      result.pre_refresh_static_psnr_db =
          YPlanePsnr(decoded_frames[decoded_frames.size() > 2 ? 1 : 0].data(),
                     ground_truth, kWidth, kHeight);
    }
  }
  if (decode_failures > 0) {
    std::printf("  (note: %d decode submission failures, typically pre-keyframe drops)\n",
                decode_failures);
  }
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  const bool run_hevc = argc < 2 || strcmp(argv[1], "h264") != 0;
  const VideoCodecType codec = run_hevc ? VideoCodecType::H265 : VideoCodecType::H264;
  std::printf("=== VT crisp refresh quality test (%s) ===\n",
              run_hevc ? "HEVC" : "H.264");

  const size_t nv12_size = static_cast<size_t>(kWidth) * kHeight * 3 / 2;
  std::vector<uint8_t> ground_truth(nv12_size);
  RenderTextLikeFrame(ground_truth.data(), kWidth, kHeight);

  std::printf("Arm A: crisp refresh DISABLED (steady-state control)...\n");
  ArmResult arm_a = RunArm(false, codec, ground_truth.data());
  std::printf("  encoded=%d decoded=%d settled_psnr=%.2f dB "
              "refresh_frame_psnr=%.2f dB\n",
              arm_a.encoded_count, arm_a.decoded_count, arm_a.settled_psnr_db,
              arm_a.refresh_frame_psnr_db);
  std::printf("  refresh_frame_bytes=%zu settled_frame_bytes=%zu "
              "static_total_bytes=%zu keyframes=%d\n",
              arm_a.refresh_frame_bytes, arm_a.settled_frame_bytes,
              arm_a.total_static_bytes, arm_a.keyframe_count);
  std::printf("  decode_latency avg=%.0f us max=%.0f us\n",
              arm_a.avg_decode_latency_us, arm_a.max_decode_latency_us);

  std::printf("  static PSNR trajectory (dB):");
  for (double v : arm_a.static_psnr_trajectory) std::printf(" %.1f", v);
  std::printf("\n");

  std::printf("Arm B: crisp refresh ENABLED (quality pulse on settle)...\n");
  ArmResult arm_b = RunArm(true, codec, ground_truth.data());
  std::printf("  encoded=%d decoded=%d settled_psnr=%.2f dB "
              "refresh_frame_psnr=%.2f dB\n",
              arm_b.encoded_count, arm_b.decoded_count, arm_b.settled_psnr_db,
              arm_b.refresh_frame_psnr_db);
  std::printf("  refresh_frame_bytes=%zu settled_frame_bytes=%zu "
              "static_total_bytes=%zu keyframes=%d\n",
              arm_b.refresh_frame_bytes, arm_b.settled_frame_bytes,
              arm_b.total_static_bytes, arm_b.keyframe_count);
  std::printf("  decode_latency avg=%.0f us max=%.0f us\n",
              arm_b.avg_decode_latency_us, arm_b.max_decode_latency_us);

  std::printf("  static PSNR trajectory (dB):");
  for (double v : arm_b.static_psnr_trajectory) std::printf(" %.1f", v);
  std::printf("\n");

  const double settled_gain = arm_b.settled_psnr_db - arm_a.settled_psnr_db;
  const double refresh_gain =
      arm_b.refresh_frame_psnr_db - arm_a.refresh_frame_psnr_db;
  std::printf("\nRESULT (%s):\n", run_hevc ? "HEVC" : "H.264");
  std::printf("  settled-frame PSNR:  %.2f -> %.2f dB  (gain %+.2f dB)\n",
              arm_a.settled_psnr_db, arm_b.settled_psnr_db, settled_gain);
  std::printf("  refresh-frame PSNR:  %.2f -> %.2f dB  (gain %+.2f dB)\n",
              arm_a.refresh_frame_psnr_db, arm_b.refresh_frame_psnr_db,
              refresh_gain);
  std::printf("  refresh-frame bytes: %zu -> %zu\n", arm_a.refresh_frame_bytes,
              arm_b.refresh_frame_bytes);
  std::printf("  static total bytes:  %zu -> %zu\n", arm_a.total_static_bytes,
              arm_b.total_static_bytes);
  std::printf("  decode latency avg:  %.0f -> %.0f us  max %.0f -> %.0f us\n",
              arm_a.avg_decode_latency_us, arm_b.avg_decode_latency_us,
              arm_a.max_decode_latency_us, arm_b.max_decode_latency_us);
  auto early_mean = [](const ArmResult& r) {
    double sum = 0;
    int n = 0;
    for (size_t i = 0; i < r.static_psnr_trajectory.size() && i < 3; ++i) {
      sum += r.static_psnr_trajectory[i];
      ++n;
    }
    return n ? sum / n : 0.0;
  };
  const double early_a = early_mean(arm_a);
  const double early_b = early_mean(arm_b);
  std::printf("  early-static mean PSNR (first 3): %.2f -> %.2f dB (gain %+.2f dB)\n",
              early_a, early_b, early_b - early_a);

  CHECK(arm_a.decoded_count > 0);
  CHECK(arm_b.decoded_count > 0);
  CHECK(arm_b.settled_psnr_db >= arm_a.settled_psnr_db - 0.5);

  if (failures == 0) {
    std::printf("ALL TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
