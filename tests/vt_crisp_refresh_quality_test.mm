// VideoToolbox crisp-refresh quality verification on real Apple Silicon.
//
// Compile: see xmake.lua target `vt_crisp_refresh_quality_test`.
//
// Methodology:
//   1. Render a synthetic high-contrast fine-detail frame (1px grid +
//      glyph-like blocks + checkerboard patch) in NV12.
//   2. Submit 10 scrolling frames at 60 Hz, with a budget of 3 Mbps at
//      1920x1080 or 12 Mbps at 3840x2160.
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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <condition_variable>

#include "media/video/encode/video_toolbox/video_toolbox_encoder.h"
#include "media/video/decode/video_toolbox/video_toolbox_decoder.h"
#include "clock/system_clock.h"

using namespace minirtc;

namespace {

constexpr int kMotionFrames = 10;
constexpr int kStaticFrames = 15;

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

// Fast-scroll simulation: horizontally shift the text frame by `dx` pixels
// (toroidal). This is compressible motion — exactly what a scroll produces
// — but at 3 Mbps the encoder still cannot keep quality high, stressing
// rate control the way a real scroll-stop does, without the hardware
// dropping incompressible frames outright.
void RenderScrolledFrame(uint8_t* dst, const uint8_t* src, int width,
                         int height, int dx) {
  const size_t row_bytes = static_cast<size_t>(width);
  const size_t offset = static_cast<size_t>(dx) % row_bytes;
  for (int row = 0; row < height; ++row) {
    const uint8_t* s = src + row * row_bytes;
    uint8_t* d = dst + row * row_bytes;
    memcpy(d, s + offset, row_bytes - offset);
    memcpy(d + row_bytes - offset, s, offset);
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
                 const MediaCodecConfig& config, bool throughput,
                 const uint8_t* ground_truth) {
  ArmResult result;
  auto clock = std::make_shared<SystemClock>();

  const int width = config.init_width;
  const int height = config.init_height;
  std::mutex encoded_mutex;
  std::condition_variable encoded_cv;
  bool last_encoded = false;
  std::vector<EncodedItem> encoded;
  VideoToolboxEncoder encoder(clock, codec_type);
  if (encoder.Init(config) != 0) {
    std::printf("encoder init failed\n");
    ++failures;
    return result;
  }
  if (throughput) encoder.NotifyEncoderOverload();

  const size_t nv12_size = static_cast<size_t>(width) * height * 3 / 2;
  std::vector<uint8_t> frame_storage(nv12_size);

  int encode_index = 0;
  const auto start = std::chrono::steady_clock::now();

  auto encode_one = [&](const uint8_t* pixels) {
    const int submission_index = encode_index++;
    const int64_t pts_us = int64_t{submission_index} * 1'000'000 / config.max_frame_rate;
    std::this_thread::sleep_until(start + std::chrono::microseconds(pts_us));
    RawFrame raw(pixels, nv12_size, width, height);
    raw.SetCapturedTimestamp(pts_us);
    const int rc = encoder.Encode(
        raw,
        [&, submission_index](const EncodedFrame& f) {
          std::lock_guard<std::mutex> lock(encoded_mutex);
          EncodedItem item;
          item.bits.assign(f.Buffer(), f.Buffer() + f.Size());
          item.keyframe = f.FrameType() == VideoFrameType::kVideoFrameKey;
          item.index = submission_index;
          encoded.push_back(std::move(item));
          if (submission_index == kMotionFrames + kStaticFrames - 1) {
            last_encoded = true;
            encoded_cv.notify_one();
          }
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
    std::printf("Timed out draining the encoder\n");
    ++failures;
  };

  // Phase 1: fast-scroll motion. Each frame shifts the text content by a
  // large step, simulating a fling scroll at the constrained bitrate.
  for (int i = 0; i < kMotionFrames; ++i) {
    RenderScrolledFrame(frame_storage.data(), ground_truth, width, height, (i + 1) * 160);
    encode_one(frame_storage.data());
  }

  if (crisp_refresh) {
    encoder.RequestQualityRefresh();
  }

  // Phase 2: static fine-detail.
  for (int i = 0; i < kStaticFrames; ++i) {
    encode_one(ground_truth);
  }
  wait_drain();

  // Snapshot encoded output in submission order.
  std::vector<EncodedItem> stream;
  {
    std::unique_lock<std::mutex> lock(encoded_mutex);
    // FramesInFlight drops when a callback starts, before it stores the bits.
    if (!encoded_cv.wait_for(lock, std::chrono::seconds(1), [&] { return last_encoded; })) {
      std::printf("Last source frame was not encoded\n");
      ++failures;
    }
    stream.swap(encoded);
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

  std::mutex decode_mutex;
  std::condition_variable decode_cv;
  result.static_psnr_trajectory.assign(kStaticFrames, -1.0);
  int callbacks_pending = 0;

  int64_t latency_sum = 0;
  int64_t latency_max = 0;
  int latency_count = 0;
  int decode_failures = 0;
  std::array<bool, kMotionFrames + kStaticFrames> decoded{};
  auto decoder = std::make_unique<VideoToolboxDecoder>(clock, false, codec_type);
  decoder->Init();

  for (const auto& item : stream) {
    auto received =
        std::make_unique<ReceivedFrame>(item.bits.data(), item.bits.size());
    received->SetReceivedTimestamp(0);
    received->SetCapturedTimestamp(0);

    const auto submit_time = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(decode_mutex);
      ++callbacks_pending;
    }
    const int rc = decoder->Decode(
        std::move(received),
        [&, index = item.index, submit_time](const DecodedFrame* df) {
          const auto cb_time = std::chrono::steady_clock::now();
          const int64_t latency =
              std::chrono::duration_cast<std::chrono::microseconds>(
                  cb_time - submit_time)
                  .count();
          std::lock_guard<std::mutex> lock(decode_mutex);
          if (df && df->Buffer() && df->Size() >= nv12_size) {
            decoded[index] = true;
            if (index >= kMotionFrames) {
              result.static_psnr_trajectory[index - kMotionFrames] =
                  YPlanePsnr(df->Buffer(), ground_truth, width, height);
            }
            latency_sum += latency;
            latency_max = std::max(latency_max, latency);
            ++latency_count;
          }
          --callbacks_pending;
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
    if (!decode_cv.wait_for(lock, std::chrono::milliseconds(500),
                            [&] { return callbacks_pending == 0; })) {
      std::printf("Decode timed out at source frame %d\n", item.index);
      ++failures;
      break;
    }
  }

  decoder.reset();  // Drain asynchronous callbacks before reading the scores.
  std::printf("  missing source frames (zero-based):");
  for (int i = 0; i < static_cast<int>(decoded.size()); ++i) {
    if (!decoded[i]) std::printf(" %d", i);
  }
  std::printf("\n");
  result.decoded_count = latency_count;
  if (latency_count > 0) {
    result.avg_decode_latency_us =
        static_cast<double>(latency_sum) / latency_count;
    result.max_decode_latency_us = static_cast<double>(latency_max);
  }

  // Keep the frame indices even if an encoder dropped a motion or refresh frame.
  result.refresh_frame_psnr_db = result.static_psnr_trajectory.front();
  result.settled_psnr_db = result.static_psnr_trajectory.back();
  if (decode_failures > 0) {
    std::printf("  (note: %d decode submission failures, typically pre-keyframe drops)\n",
                decode_failures);
  }
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 4 || (argc > 1 && strcmp(argv[1], "h264") && strcmp(argv[1], "hevc")) ||
      (argc > 2 && strcmp(argv[2], "1080p") && strcmp(argv[2], "4k")) ||
      (argc > 3 && strcmp(argv[3], "default") && strcmp(argv[3], "throughput"))) {
    std::fprintf(stderr, "usage: %s [hevc|h264 [1080p|4k [default|throughput]]]\n", argv[0]);
    return 2;
  }
  const bool run_hevc = argc < 2 || strcmp(argv[1], "h264") != 0;
  const VideoCodecType codec = run_hevc ? VideoCodecType::H265 : VideoCodecType::H264;
  const bool four_k = argc > 2 && strcmp(argv[2], "4k") == 0;
  const bool throughput = argc > 3 && strcmp(argv[3], "throughput") == 0;
  MediaCodecConfig config;
  config.init_width = four_k ? 3840 : 1920;
  config.init_height = four_k ? 2160 : 1080;
  config.init_bitrate = config.average_bitrate = four_k ? 12'000'000 : 3'000'000;
  config.max_bitrate = 100'000'000;
  config.max_frame_rate = 60;
  config.key_frame_interval = 3000;
  config.video_content_type = MiniRtcVideoContentType::ScreenContent;
  std::printf("=== VT crisp refresh quality test (%s, %dx%d, %s) ===\n",
              run_hevc ? "HEVC" : "H.264", config.init_width, config.init_height,
              throughput ? "throughput" : "default");

  const size_t nv12_size = static_cast<size_t>(config.init_width) * config.init_height * 3 / 2;
  std::vector<uint8_t> ground_truth(nv12_size);
  RenderTextLikeFrame(ground_truth.data(), config.init_width, config.init_height);

  std::printf("Arm A: crisp refresh DISABLED (steady-state control)...\n");
  ArmResult arm_a = RunArm(false, codec, config, throughput, ground_truth.data());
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
  ArmResult arm_b = RunArm(true, codec, config, throughput, ground_truth.data());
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
      if (r.static_psnr_trajectory[i] < 0) continue;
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
  CHECK(arm_a.encoded_count == arm_a.decoded_count && arm_b.encoded_count == arm_b.decoded_count);
  CHECK(arm_b.decoded_count >= arm_a.decoded_count);
  CHECK(std::all_of(arm_b.static_psnr_trajectory.begin(), arm_b.static_psnr_trajectory.end(),
                    [](double score) { return score >= 0; }));
  CHECK(arm_a.refresh_frame_psnr_db >= 0 && arm_b.refresh_frame_psnr_db >= 0);
  CHECK(arm_a.settled_psnr_db >= 0 && arm_b.settled_psnr_db >= 0);
  CHECK(arm_b.settled_psnr_db >= arm_a.settled_psnr_db - 0.5);

  if (failures == 0) {
    std::printf("ALL TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
