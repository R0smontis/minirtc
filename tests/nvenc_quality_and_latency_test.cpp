#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <vector>

#include "clock/system_clock.h"
#include "frame/native_nv12_frame.h"
#include "frame/raw_frame.h"
#include "media/video/encode/nvcodec/nvidia_video_encoder.h"

using namespace minirtc;

namespace {

void FillTextLikeNv12(uint8_t* pixels, uint32_t width, uint32_t height,
                      unsigned frame_idx, bool scroll) {
  const size_t y_size = static_cast<size_t>(width) * height;
  const uint32_t shift = scroll ? (frame_idx * 17u) : 0u;
  for (uint32_t r = 0; r < height; ++r) {
    uint8_t* row = pixels + static_cast<size_t>(r) * width;
    const uint32_t rr = (r + shift);
    for (uint32_t c = 0; c < width; ++c) {
      const bool checker = (((rr / 8) + ((c + shift) / 8)) & 1u) != 0;
      const bool grid = (rr % 24 == 0) || ((c + shift) % 32 == 0);
      row[c] = grid ? 230 : (checker ? 190 : 32);
    }
  }
  uint8_t* uv = pixels + y_size;
  for (size_t i = 0; i < y_size / 4; ++i) {
    uv[i * 2] = 128;
    uv[i * 2 + 1] = 128;
  }
}

bool RunCodec(VideoCodecType codec, uint32_t width, uint32_t height) {
  auto clock = std::make_shared<SystemClock>();
  NvidiaVideoEncoder encoder(clock, codec);
  MediaCodecConfig cfg{};
  cfg.init_width = static_cast<int>(width);
  cfg.init_height = static_cast<int>(height);
  cfg.init_bitrate = 4'000'000;
  cfg.average_bitrate = 4'000'000;
  cfg.min_bitrate = 1'000'000;
  cfg.max_bitrate = 40'000'000;
  cfg.max_frame_rate = 60;
  cfg.min_frame_rate = 15;
  cfg.key_frame_interval = 300;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;

  if (encoder.Init(cfg) != 0) {
    std::printf("SKIP %s %ux%u (init failed)\n", VideoCodecTypeName(codec), width,
                height);
    return false;
  }
  const std::string name = encoder.GetEncoderName();
  if (name.find("NVENC") == std::string::npos) {
    std::fprintf(stderr, "FAIL: unexpected fallback encoder '%s'\n", name.c_str());
    std::exit(1);
  }

  auto pool = NativeNv12FramePool::Create();
  std::vector<double> encode_us;
  encode_us.reserve(30);
  int keyframes = 0;
  size_t total_bytes = 0;

  // Phase 1: 15 motion frames + measure latency.
  for (unsigned i = 0; i < 15; ++i) {
    NativeNv12Frame* nat = pool->Acquire(width, height);
    FillTextLikeNv12(nat->YPlane(), width, height, i, true);
    RawFrame frame(*nat->Descriptor());
    nat->Release();
    frame.SetCapturedTimestamp(1000000 + i * 16666);
    int cb_count = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const int rc = encoder.Encode(frame, [&](const EncodedFrame& ef) {
      ++cb_count;
      total_bytes += ef.Size();
      if (ef.FrameType() == kVideoFrameKey) ++keyframes;
      return 0;
    });
    const auto t1 = std::chrono::steady_clock::now();
    if (rc != 0 || cb_count == 0) {
      std::fprintf(stderr, "FAIL: encode rc=%d cb=%d at %s %ux%u frame %u\n", rc,
                   cb_count, VideoCodecTypeName(codec), width, height, i);
      std::exit(1);
    }
    encode_us.push_back(
        std::chrono::duration<double, std::micro>(t1 - t0).count());
  }

  // Phase 2: steady delta frames + Crisp Refresh check (must remain delta!).
  std::vector<uint8_t> static_nv12(static_cast<size_t>(width) * height * 3 / 2);
  FillTextLikeNv12(static_nv12.data(), width, height, 99, false);
  RawFrame static_frame(static_nv12.data(), static_nv12.size(), width, height);

  int baseline_qp = -1;
  size_t baseline_delta_bytes = 0;
  for (int i = 0; i < 5; ++i) {
    static_frame.SetCapturedTimestamp(2000000 + i * 16666);
    encoder.Encode(static_frame, [&](const EncodedFrame& ef) {
      baseline_qp = ef.QualityStats().qp;
      baseline_delta_bytes = ef.Size();
      return 0;
    });
  }

  encoder.RequestQualityRefresh();
  VideoFrameType refresh_type = kVideoFrameKey;
  int refresh_qp = -1;
  size_t refresh_bytes = 0;
  static_frame.SetCapturedTimestamp(2100000);
  if (encoder.Encode(static_frame, [&](const EncodedFrame& ef) {
        refresh_type = ef.FrameType();
        refresh_qp = ef.QualityStats().qp;
        refresh_bytes = ef.Size();
        return 0;
      }) != 0) {
    std::fprintf(stderr, "FAIL: crisp refresh encode failed\n");
    std::exit(1);
  }
  if (refresh_type != kVideoFrameDelta) {
    std::fprintf(stderr, "FAIL: RequestQualityRefresh must emit delta, not IDR\n");
    std::exit(1);
  }

  // Encode 3 more frames so refresh restores, then test dynamic bitrate/fps.
  for (int i = 0; i < 3; ++i) {
    static_frame.SetCapturedTimestamp(2200000 + i * 16666);
    encoder.Encode(static_frame, [](const EncodedFrame&) { return 0; });
  }
  if (encoder.SetTargetBitrate(8'000'000) != 0 ||
      encoder.SetTargetFrameRate(30) != 0) {
    std::fprintf(stderr, "FAIL: SetTargetBitrate/SetTargetFrameRate(30) failed\n");
    std::exit(1);
  }
  static_frame.SetCapturedTimestamp(2300000);
  encoder.Encode(static_frame, [](const EncodedFrame&) { return 0; });
  if (encoder.SetTargetFrameRate(60) != 0) {
    std::fprintf(stderr, "FAIL: SetTargetFrameRate(60) failed\n");
    std::exit(1);
  }
  static_frame.SetCapturedTimestamp(2316666);
  encoder.Encode(static_frame, [](const EncodedFrame&) { return 0; });

  std::sort(encode_us.begin(), encode_us.end());
  const double mean =
      std::accumulate(encode_us.begin(), encode_us.end(), 0.0) / encode_us.size();
  const double p50 = encode_us[encode_us.size() / 2];
  const double p95 = encode_us[(encode_us.size() * 95) / 100];
  std::printf(
      "%s %ux%u [%s]: frames=15 kf=%d mean=%.0f us p50=%.0f us p95=%.0f us | "
      "refresh: pre_qp=%d(%zuB) -> post_qp=%d(%zuB) delta_ok=1\n",
      VideoCodecTypeName(codec), width, height, name.c_str(), keyframes, mean,
      p50, p95, baseline_qp, baseline_delta_bytes, refresh_qp, refresh_bytes);
  return true;
}

}  // namespace

int main() {
  if (!NvidiaVideoEncoder::IsSupported(VideoCodecType::H264)) {
    std::printf("nvenc_quality_and_latency_test: SKIP (no NVENC GPU)\n");
    return 77;
  }
  const bool h264_1080 = RunCodec(VideoCodecType::H264, 1920, 1080);
  const bool h264_1440 = RunCodec(VideoCodecType::H264, 2560, 1440);
  const bool hevc_1080 = RunCodec(VideoCodecType::H265, 1920, 1080);
  const bool hevc_1440 = RunCodec(VideoCodecType::H265, 2560, 1440);
  if (!h264_1080 || !h264_1440 || !hevc_1080 || !hevc_1440) {
    return 77;
  }
  std::printf("nvenc_quality_and_latency_test: PASS\n");
  return 0;
}
