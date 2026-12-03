#include <chrono>
#include <cstdio>
#include <vector>

#include "clock/system_clock.h"
#include "frame/raw_frame.h"
#include "frame/received_frame.h"
#include "media/video/decode/dav1d/dav1d_av1_decoder.h"
#include "media/video/encode/avt/svt_av1_encoder.h"

using namespace minirtc;

int main() {
  auto clock = std::make_shared<SystemClock>();
  SvtAv1Encoder encoder(clock);
  MediaCodecConfig cfg{};
  cfg.init_width = 1280;
  cfg.init_height = 720;
  cfg.init_bitrate = 2'500'000;
  cfg.average_bitrate = 2'500'000;
  cfg.min_bitrate = 500'000;
  cfg.max_bitrate = 10'000'000;
  cfg.max_frame_rate = 60;
  cfg.key_frame_interval = 120;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;
  cfg.video_degradation_preference =
      MiniRtcVideoDegradationPreference::MaintainFrameRate;

  if (encoder.Init(cfg) != 0) {
    std::fprintf(stderr, "FAIL: SvtAv1Encoder::Init failed\n");
    return 1;
  }

  Dav1dAv1Decoder decoder(clock, false);
  if (decoder.Init() != 0) {
    std::fprintf(stderr, "FAIL: Dav1dAv1Decoder::Init failed\n");
    return 1;
  }

  const uint32_t w = 1280, h = 720;
  std::vector<uint8_t> nv12(size_t(w) * h * 3 / 2, 128);
  constexpr int kFrames = 12;
  int encoded_count = 0;
  int decoded_count = 0;
  int keyframes = 0;
  double total_encode_ms = 0.0;

  for (int i = 0; i < kFrames; ++i) {
    for (uint32_t r = 0; r < h; ++r) {
      for (uint32_t c = 0; c < w; ++c) {
        nv12[size_t(r) * w + c] =
            static_cast<uint8_t>(((r * 3 + c * 5 + i * 19) & 0xff));
      }
    }
    RawFrame raw(nv12.data(), nv12.size(), w, h);
    const uint64_t expected_ts = 500000ull + i * 16666ull;
    raw.SetCapturedTimestamp(expected_ts);

    int this_frame_packets = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const int rc = encoder.Encode(raw, [&](const EncodedFrame& ef) {
      ++this_frame_packets;
      ++encoded_count;
      if (ef.FrameType() == kVideoFrameKey) ++keyframes;
      if (ef.CapturedTimestamp() != expected_ts) {
        std::fprintf(stderr,
                     "FAIL: PTS mismatch on frame %d: got=%llu want=%llu\n",
                     i, static_cast<unsigned long long>(ef.CapturedTimestamp()),
                     static_cast<unsigned long long>(expected_ts));
        return -1;
      }
      auto rf = std::make_unique<ReceivedFrame>(ef.Buffer(), ef.Size());
      rf->SetCapturedTimestamp(ef.CapturedTimestamp());
      rf->SetReceivedTimestamp(clock->CurrentTime());
      decoder.Decode(std::move(rf), [&](const DecodedFrame* df) {
        if (df && df->DecodedWidth() == w && df->DecodedHeight() == h) {
          ++decoded_count;
        }
      });
      return 0;
    });
    const auto t1 = std::chrono::steady_clock::now();
    total_encode_ms +=
        std::chrono::duration<double, std::milli>(t1 - t0).count();

    if (rc != 0) {
      std::fprintf(stderr, "FAIL: SvtAv1Encoder::Encode returned %d\n", rc);
      return 1;
    }
    if (i == 0 && this_frame_packets == 0) {
      std::fprintf(stderr,
                   "FAIL: frame 0 emitted 0 packets (unexpected lookahead lag)\n");
      return 1;
    }
  }

  if (encoder.SetTargetFrameRate(120) != 0) {
    std::fprintf(stderr, "FAIL: SetTargetFrameRate(120) failed\n");
    return 1;
  }
  if (encoded_count < kFrames || decoded_count == 0 || keyframes == 0) {
    std::fprintf(stderr,
                 "FAIL: encoded=%d decoded=%d keyframes=%d\n",
                 encoded_count, decoded_count, keyframes);
    return 1;
  }

  std::printf(
      "svt_av1_roundtrip_test 1280x720: encoded=%d decoded=%d kf=%d "
      "avg_encode=%.2f ms/frame PASS\n",
      encoded_count, decoded_count, keyframes, total_encode_ms / kFrames);
  return 0;
}
