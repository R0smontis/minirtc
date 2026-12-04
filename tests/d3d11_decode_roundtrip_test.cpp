#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

#include "clock/system_clock.h"
#include "frame/native_nv12_frame.h"
#include "frame/raw_frame.h"
#include "frame/received_frame.h"
#include "media/video/decode/wmf/d3d11_video_decoder.h"
#include "media/video/encode/nvcodec/nvidia_video_encoder.h"
#include "media/wmf/wmf_utils.h"

using namespace minirtc;

namespace {

void FillGradientNv12(uint8_t* pixels, uint32_t width, uint32_t height,
                      unsigned frame_idx) {
  const size_t y_size = static_cast<size_t>(width) * height;
  const uint32_t shift = frame_idx * 13u;
  for (uint32_t r = 0; r < height; ++r) {
    uint8_t* row = pixels + static_cast<size_t>(r) * width;
    for (uint32_t c = 0; c < width; ++c) {
      const uint32_t v =
          ((r * 255u) / height + (c * 255u) / width + shift) & 0xFFu;
      row[c] = static_cast<uint8_t>(24u + (v * 206u) / 255u);
    }
  }
  uint8_t* uv = pixels + y_size;
  const uint8_t u_val = static_cast<uint8_t>(96 + (frame_idx % 32));
  const uint8_t v_val = static_cast<uint8_t>(144 - (frame_idx % 32));
  for (size_t i = 0; i < y_size / 4; ++i) {
    uv[i * 2] = u_val;
    uv[i * 2 + 1] = v_val;
  }
}

void TestAnnexBNalus() {
  std::vector<uint8_t> h264;
  auto push_bytes = [&](std::initializer_list<uint8_t> b) {
    h264.insert(h264.end(), b.begin(), b.end());
  };
  push_bytes({0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E});
  for (int i = 0; i < 64; ++i)
    h264.push_back(static_cast<uint8_t>(0x30 + (i & 15)));
  push_bytes({0, 0, 1, 0x68, 0xCE, 0x3C, 0x80});
  push_bytes({0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21});
  for (int i = 0; i < 128; ++i)
    h264.push_back(static_cast<uint8_t>(0x55 + (i & 7)));

  const auto nalus = wmf::AnnexBNalus(h264.data(), h264.size(), false);
  if (nalus.size() != 3 || nalus[0].type != 7 || nalus[1].type != 8 ||
      nalus[2].type != 5 || !nalus[2].IsKeySlice(false) ||
      nalus[0].IsKeySlice(false)) {
    std::fprintf(stderr, "FAIL: AnnexBNalus H.264 parse mismatch (count=%zu)\n",
                 nalus.size());
    std::exit(1);
  }

  std::vector<uint8_t> hevc;
  auto push_hevc = [&](std::initializer_list<uint8_t> b) {
    hevc.insert(hevc.end(), b.begin(), b.end());
  };
  push_hevc({0, 0, 0, 1, (35 << 1), 0x01, 0x50});
  push_hevc({0, 0, 1, (32 << 1), 0x01, 0x0C, 0x01, 0xFF});
  push_hevc({0, 0, 0, 1, (19 << 1), 0x01, 0xAF, 0x11, 0x22, 0x33});
  const auto hevc_nalus = wmf::AnnexBNalus(hevc.data(), hevc.size(), true);
  if (hevc_nalus.size() != 3 || hevc_nalus[0].type != 35 ||
      hevc_nalus[1].type != 32 || hevc_nalus[2].type != 19 ||
      !hevc_nalus[2].IsKeySlice(true) || hevc_nalus[0].IsKeySlice(true)) {
    std::fprintf(stderr, "FAIL: AnnexBNalus HEVC parse mismatch (count=%zu)\n",
                 hevc_nalus.size());
    std::exit(1);
  }
  std::printf("AnnexBNalus check: PASS (h264=%zu hevc=%zu)\n", nalus.size(),
              hevc_nalus.size());
}

bool RunRoundtrip(VideoCodecType codec, uint32_t width, uint32_t height,
                  bool native_output) {
  if (!D3D11VideoDecoder::IsSupported(codec)) {
    std::printf("SKIP D3D11VA %s %ux%u native=%d (unsupported)\n",
                VideoCodecTypeName(codec), width, height,
                native_output ? 1 : 0);
    return false;
  }

  auto clock = std::make_shared<SystemClock>();
  NvidiaVideoEncoder encoder(clock, codec);
  MediaCodecConfig cfg{};
  cfg.init_width = static_cast<int>(width);
  cfg.init_height = static_cast<int>(height);
  cfg.init_bitrate = 12'000'000;
  cfg.average_bitrate = 12'000'000;
  cfg.min_bitrate = 2'000'000;
  cfg.max_bitrate = 40'000'000;
  cfg.max_frame_rate = 60;
  cfg.min_frame_rate = 15;
  cfg.key_frame_interval = 300;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;

  if (encoder.Init(cfg) != 0) {
    std::printf("SKIP NVENC %s %ux%u (encoder init failed)\n",
                VideoCodecTypeName(codec), width, height);
    return false;
  }

  D3D11VideoDecoder decoder(clock, native_output, codec);
  if (decoder.Init() != 0) {
    std::fprintf(stderr, "FAIL: D3D11VideoDecoder::Init failed for %s\n",
                 VideoCodecTypeName(codec));
    std::exit(1);
  }
  const std::string dec_name = decoder.GetDecoderName();
  if (dec_name.rfind("D3D11VA", 0) != 0) {
    std::fprintf(stderr, "FAIL: unexpected decoder fallback '%s'\n",
                 dec_name.c_str());
    std::exit(1);
  }

  constexpr unsigned kTotalFrames = 60;
  const size_t nv12_size = static_cast<size_t>(width) * height * 3 / 2;
  std::vector<std::vector<uint8_t>> src_frames(kTotalFrames);
  std::vector<std::vector<uint8_t>> encoded_packets;
  std::vector<int64_t> captured_ts;
  encoded_packets.reserve(kTotalFrames);
  captured_ts.reserve(kTotalFrames);

  for (unsigned i = 0; i < kTotalFrames; ++i) {
    src_frames[i].resize(nv12_size);
    FillGradientNv12(src_frames[i].data(), width, height, i);
    RawFrame raw(src_frames[i].data(), nv12_size, width, height);
    const int64_t cap_us = 1'000'000 + static_cast<int64_t>(i) * 16667;
    raw.SetCapturedTimestamp(cap_us);
    int emitted = 0;
    const int rc = encoder.Encode(raw, [&](const EncodedFrame& ef) {
      encoded_packets.emplace_back(ef.Buffer(), ef.Buffer() + ef.Size());
      captured_ts.push_back(ef.CapturedTimestamp());
      ++emitted;
      return 0;
    });
    if (rc != 0 || emitted != 1) {
      std::fprintf(stderr, "FAIL: encode failed rc=%d emitted=%d at frame %u\n",
                   rc, emitted, i);
      std::exit(1);
    }
  }

  std::vector<double> decode_us;
  decode_us.reserve(kTotalFrames);
  unsigned decoded_count = 0;
  double max_y_mad = 0.0;
  std::vector<uint8_t> readback_buf(nv12_size);

  for (unsigned i = 0; i < kTotalFrames; ++i) {
    auto recv = std::make_unique<ReceivedFrame>(encoded_packets[i].data(),
                                                encoded_packets[i].size());
    recv->SetWidth(width);
    recv->SetHeight(height);
    recv->SetCapturedTimestamp(captured_ts[i]);
    const int64_t rx_us = captured_ts[i] + 5000;
    recv->SetReceivedTimestamp(rx_us);

    const auto t0 = std::chrono::steady_clock::now();
    const int rc = decoder.Decode(std::move(recv), [&](const DecodedFrame* df) {
      if (!df) return;
      if (df->DecodedWidth() != width || df->DecodedHeight() != height) {
        std::fprintf(stderr, "FAIL: decoded dims %ux%u != %ux%u\n",
                     df->DecodedWidth(), df->DecodedHeight(), width, height);
        std::exit(1);
      }
      const unsigned idx = decoded_count;
      if (idx < kTotalFrames) {
        if (df->CapturedTimestamp() != captured_ts[idx] ||
            df->ReceivedTimestamp() != captured_ts[idx] + 5000) {
          std::fprintf(stderr, "FAIL: timestamp mismatch at frame %u\n", idx);
          std::exit(1);
        }
        const uint8_t* y_ptr = nullptr;
        if (native_output) {
          const auto* nat = df->NativeFrame();
          if (!nat || nat->copy_to_nv12(nat->owner, readback_buf.data(),
                                        readback_buf.size()) != 0) {
            std::fprintf(stderr, "FAIL: native copy_to_nv12 failed\n");
            std::exit(1);
          }
          y_ptr = readback_buf.data();
        } else {
          if (!df->Buffer() || df->Size() != nv12_size) {
            std::fprintf(stderr, "FAIL: cpu DecodedFrame size=%zu != %zu\n",
                         df->Size(), nv12_size);
            std::exit(1);
          }
          y_ptr = df->Buffer();
        }
        uint64_t diff_sum = 0;
        uint64_t samples = 0;
        const size_t y_bytes = static_cast<size_t>(width) * height;
        for (size_t p = 0; p < y_bytes; p += 16) {
          const int d = static_cast<int>(y_ptr[p]) -
                        static_cast<int>(src_frames[idx][p]);
          diff_sum += static_cast<uint64_t>(d < 0 ? -d : d);
          ++samples;
        }
        const double mad =
            static_cast<double>(diff_sum) / static_cast<double>(samples);
        if (mad > max_y_mad) max_y_mad = mad;
      }
      ++decoded_count;
    });
    const auto t1 = std::chrono::steady_clock::now();
    if (rc != 0) {
      std::fprintf(stderr, "FAIL: Decode returned %d at frame %u\n", rc, i);
      std::exit(1);
    }
    if (i >= 3) {
      decode_us.push_back(
          std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
  }

  if (decoded_count < kTotalFrames - 2) {
    std::fprintf(stderr, "FAIL: decoded %u/%u frames for %s %ux%u\n",
                 decoded_count, kTotalFrames, VideoCodecTypeName(codec), width,
                 height);
    std::exit(1);
  }
  if (max_y_mad > 12.0) {
    std::fprintf(stderr, "FAIL: excessive luma MAD=%.2f for %s %ux%u\n",
                 max_y_mad, VideoCodecTypeName(codec), width, height);
    std::exit(1);
  }

  std::sort(decode_us.begin(), decode_us.end());
  const double mean_ms =
      std::accumulate(decode_us.begin(), decode_us.end(), 0.0) /
      static_cast<double>(decode_us.size()) / 1000.0;
  const double p50_ms = decode_us[decode_us.size() / 2] / 1000.0;
  const double p95_ms = decode_us[(decode_us.size() * 95) / 100] / 1000.0;
  std::printf(
      "%s %ux%u native=%d: decoded=%u/%u max_y_mad=%.2f "
      "mean=%.3f ms p50=%.3f ms p95=%.3f ms\n",
      dec_name.c_str(), width, height, native_output ? 1 : 0, decoded_count,
      kTotalFrames, max_y_mad, mean_ms, p50_ms, p95_ms);
  return true;
}

}  // namespace

int main() {
  TestAnnexBNalus();
  int ran = 0;
  ran += RunRoundtrip(VideoCodecType::H264, 1920, 1080, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H264, 1920, 1080, false) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H265, 1920, 1080, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H264, 2560, 1440, true) ? 1 : 0;
  if (ran == 0) {
    std::printf("d3d11_decode_roundtrip_test: SKIP (0/4 roundtrips ran)\n");
    return 77;
  }
  std::printf("d3d11_decode_roundtrip_test: PASS (%d/4 roundtrips)\n", ran);
  return 0;
}
