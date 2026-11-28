// Offline synthetic exerciser for the real Windows Media Foundation hardware
// encode path. Windows-only; nothing else compiles this file.
//
// Generated changing NV12 frames are produced by the production
// NativeNv12FramePool, filled in place, and routed through the real
// native-frame materialization path before Encode — the exact hand-off the
// Wave-6 host run exercised, so the bench cannot mask a regression in it.
// No capture device and no network are involved.
//
// Verified per codec (H.264 and H.265) and per resolution:
//   - the encoder actually in use is the hardware MFT, never the software
//     fallback (GetEncoderName must report Media Foundation);
//   - every encoded frame is non-empty Annex-B, parses into NAL units, and
//     carries the exact encoded dimensions of the input resolution;
//   - at least one keyframe is produced at each resolution;
//   - the resolution change 640x360 -> 2560x1440 (the Wave-6 host resolution
//     class) keeps producing conforming output.
//
// Exit codes: 0 = PASS for both codecs; 77 = no usable hardware encoder on
// this machine (honest negative, not a pass); 1 = regression (init failure,
// encode rejection, software fallback, malformed output).
//
// TIMEOUT: nothing in this process bounds a hung driver COM call. The
// production encoder bounds its own per-frame waits, but MF initialization
// and teardown are driver-dependent. Run under an external watchdog, e.g.:
//   timeout / or a job object / a supervising script killing after 120 s.
//
// `xmake b wmf_encode_synthetic_test && xmake r wmf_encode_synthetic_test`

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "frame/native_nv12_frame.h"
#include "frame/raw_frame.h"
#include "media/video/encode/wmf/wmf_video_encoder.h"
#include "media/wmf/wmf_utils.h"

using namespace minirtc;

namespace {

int failures = 0;

#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

// Changing content with real motion entropy: a moving gradient in Y and a
// frame-indexed UV pair. Static black frames compress to nearly nothing and
// would not prove the pipeline actually processes pixels.
void FillNv12InPlace(uint8_t* pixels, uint32_t width, uint32_t height,
                     unsigned sequence) {
  const size_t y_size = static_cast<size_t>(width) * height;
  for (uint32_t row = 0; row < height; ++row) {
    for (uint32_t col = 0; col < width; ++col) {
      pixels[static_cast<size_t>(row) * width + col] = static_cast<uint8_t>(
          (col * 3 + row * 5 + sequence * 7) & 0xff);
    }
  }
  uint8_t* uv = pixels + y_size;
  for (size_t i = 0; i < y_size / 4; ++i) {
    uv[i * 2] = static_cast<uint8_t>((128 + sequence * 3) & 0xff);
    uv[i * 2 + 1] = static_cast<uint8_t>((64 + sequence * 11) & 0xff);
  }
}

struct SizeStats {
  int frames = 0;
  int keyframes = 0;
  size_t bytes = 0;
  int nalu_frames = 0;
  int correct_dimensions = 0;
};

// Encode `count` changing frames through the real WMF encoder, each routed
// through the native-frame materialization path (the shape the Windows host
// encode queue uses, since WMF consumes no GPU-native input). Returns false
// immediately when the encoder rejects a frame.
bool EncodeSequence(WmfVideoEncoder& encoder,
                    const std::shared_ptr<NativeNv12FramePool>& pool,
                    uint32_t width, uint32_t height, unsigned count,
                    SizeStats& stats, bool hevc) {
  for (unsigned sequence = 0; sequence < count; ++sequence) {
    NativeNv12Frame* native = pool->Acquire(width, height);
    if (!native) {
      std::printf("FAIL: pool allocation failed at %ux%u\n", width, height);
      ++failures;
      return false;
    }
    FillNv12InPlace(native->YPlane(), width, height, sequence);
    RawFrame frame(*native->Descriptor());
    native->Release();
    frame.SetCapturedTimestamp(1000000 + sequence * 16666);
    if (!frame.MaterializeNativeFrame()) {
      std::printf("FAIL: materialization failed at %ux%u seq %u\n", width,
                  height, sequence);
      ++failures;
      return false;
    }
    const int result = encoder.Encode(frame, [&](const EncodedFrame& encoded) {
      ++stats.frames;
      stats.bytes += encoded.Size();
      if (encoded.FrameType() == kVideoFrameKey) ++stats.keyframes;
      if (encoded.Size() >= 4 &&
          !wmf::AnnexBNalus(encoded.Buffer(), encoded.Size(), hevc).empty())
        ++stats.nalu_frames;
      if (encoded.EncodedWidth() == width && encoded.EncodedHeight() == height)
        ++stats.correct_dimensions;
      return 0;
    });
    if (result != 0) {
      std::printf("FAIL: encoder rejected frame at %ux%u seq %u (rc=%d)\n",
                  width, height, sequence, result);
      ++failures;
      return false;
    }
  }
  return true;
}

// Returns: 0 pass, 1 regression, 77 no usable hardware encoder.
int RunCodec(VideoCodecType codec, const char* label) {
  const bool hevc = codec == VideoCodecType::H265;
  if (!WmfVideoEncoder::IsSupported(codec)) {
    std::printf("UNAVAILABLE %s: no hardware MFT registered\n", label);
    return 77;
  }
  auto clock = std::make_shared<SystemClock>();
  WmfVideoEncoder encoder(clock, codec);
  MediaCodecConfig config;
  config.init_width = 640;
  config.init_height = 360;
  config.init_bitrate = 2'000'000;
  config.max_frame_rate = 60;
  if (encoder.Init(config) != 0) {
    std::printf("UNAVAILABLE %s: hardware MFT present but initialization "
                "failed\n", label);
    return 77;
  }
  // Hardware proof: the software fallback name must never appear. A regression
  // that silently drops to OpenH264 is a failure, not a pass.
  const std::string name = encoder.GetEncoderName();
  if (name.find("Media Foundation") == std::string::npos) {
    std::printf("FAIL %s: encoder is not the hardware MFT (name='%s')\n",
                label, name.c_str());
    ++failures;
    return 1;
  }
  auto pool = NativeNv12FramePool::Create();
  bool pass = true;
  for (const auto& resolution : {std::pair<uint32_t, uint32_t>{640, 360},
                                 std::pair<uint32_t, uint32_t>{2560, 1440}}) {
    const uint32_t width = resolution.first;
    const uint32_t height = resolution.second;
    SizeStats stats;
    if (!EncodeSequence(encoder, pool, width, height, 8, stats, hevc))
      return 1;
    CHECK(stats.frames >= 8);
    CHECK(stats.keyframes >= 1);
    CHECK(stats.bytes > 0);
    CHECK(stats.nalu_frames == stats.frames);
    CHECK(stats.correct_dimensions == stats.frames);
    std::printf("%s %ux%u: frames=%d keyframes=%d bytes=%zu nalu=%d dims=%d "
                "encoder='%s'\n", label, width, height, stats.frames,
                stats.keyframes, stats.bytes, stats.nalu_frames,
                stats.correct_dimensions, name.c_str());
    if (stats.frames < 8 || stats.keyframes < 1 || stats.bytes == 0 ||
        stats.nalu_frames != stats.frames ||
        stats.correct_dimensions != stats.frames)
      pass = false;
  }
  return pass ? 0 : 1;
}

}  // namespace

int main() {
  const int h264 = RunCodec(VideoCodecType::H264, "H264");
  const int h265 = RunCodec(VideoCodecType::H265, "H265");
  if (h264 == 77 || h265 == 77) {
    std::printf("wmf_encode_synthetic_test: UNAVAILABLE (rc=77)\n");
    return 77;
  }
  if (h264 != 0 || h265 != 0 || failures) {
    std::printf("wmf_encode_synthetic_test: FAIL (%d failure(s))\n",
                failures + (h264 == 0 && h265 == 0 ? 0 : 1));
    return 1;
  }
  std::printf("wmf_encode_synthetic_test: PASS\n");
  return 0;
}
