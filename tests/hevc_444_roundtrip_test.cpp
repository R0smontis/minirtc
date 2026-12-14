#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#include "desktop_hevc.h"
#include "hevc_sps_chroma.h"
#include "i444_frame.h"
#if defined(__APPLE__)
#include "video_toolbox/video_toolbox_decoder.h"
#include <CoreVideo/CoreVideo.h>
#endif

namespace {
using namespace minirtc;

void Check(bool ok, const char* message) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    std::exit(1);
  }
}

constexpr int kWidth = 320;
constexpr int kHeight = 192;

MediaCodecConfig Configuration() {
  MediaCodecConfig config;
  config.video_chroma_format = MiniRtcVideoChromaFormat::Yuv444;
  config.init_width = kWidth;
  config.init_height = kHeight;
  config.average_bitrate = config.init_bitrate = 20'000'000;
  config.max_frame_rate = 30;
  return config;
}

std::unique_ptr<ReceivedFrame> Receive(const EncodedFrame& encoded) {
  auto frame = std::make_unique<ReceivedFrame>(encoded.Buffer(), encoded.Size());
  frame->SetCapturedTimestamp(encoded.CapturedTimestamp());
  frame->SetReceivedTimestamp(23000);
  frame->SetDecodeStartTimestamp(23100);
  frame->SetKeyFrame(encoded.FrameType() == kVideoFrameKey);
  return frame;
}

void CheckCheckerboard(const MiniRtcNativeVideoFrame& f, bool inverted) {
  const auto& p = f.payload.cpu_i444;
  Check(ValidI444(f) && f.width == kWidth && f.height == kHeight &&
        p.bit_depth == 8 && !p.video_range, "expected full-range planar 4:4:4");
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x) {
      const int cb = p.planes[1][y * p.strides[1] + x];
      const int cr = p.planes[2][y * p.strides[2] + x];
      const bool blue = ((x + y) & 1) != inverted;
      Check(blue ? cb > 180 && cr < 170 : cb < 170 && cr > 180,
            "every decoded pixel retains the correct red or blue chroma");
    }
  }
}

void TestSoftware() {
  auto clock = std::make_shared<SystemClock>();
  auto encoder = CreateDesktopHevcEncoder(clock, false);
  auto decoder = CreateDesktopHevcDecoder(clock, nullptr);
  Check(encoder->Init(Configuration()) == 0 && decoder->Init() == 0, "open x265 and FFmpeg");
  I444FramePool capture;
  constexpr int pitch = kWidth * 4 + 8;
  std::vector<uint8_t> bgra(pitch * kHeight);
  NativeVideoFrameRef pinned;
  for (int n = 0; n < 3; ++n) {
    const bool reversed = n == 1;
    for (int y = 0; y < kHeight; ++y) {
      for (int x = 0; x < kWidth; ++x) {
        const bool blue = ((x + y) & 1) != reversed;
        auto* px = bgra.data() + y * pitch + 4 * x;
        px[0] = blue ? 255 : 0;
        px[2] = blue ? 0 : 255;
        px[3] = 255;
      }
    }
    const auto* descriptor = capture.Convert(bgra.data(), pitch, kWidth, kHeight);
    Check(descriptor != nullptr, "convert padded BGRA capture");
    RawFrame frame(*descriptor);
    Check(frame.Size() == kWidth * kHeight * 3 && frame.NativeFrame(), "retain native capture");
    frame.SetCapturedTimestamp(10000 + n);
    if (n == 0) {
      const auto& p = descriptor->payload.cpu_i444;
      Check(p.planes[0][0] == 54 && p.planes[0][1] == 18 &&
            p.planes[1][1] == 255 && p.planes[2][0] == 255, "BT.709 full-range conversion");
      RawFrame legacy(frame);
      Check(legacy.MaterializeNativeFrame() && legacy.Buffer() &&
            legacy.Size() == kWidth * kHeight * 3 / 2 && frame.NativeFrame(),
            "a second 4:2:0 subscriber cannot mutate the retained 4:4:4 source");
    }
    if (n == 2) {
      Check(encoder->SetTargetBitrate(18'000'000) == 0, "change realtime bitrate");
      Check(encoder->ForceIdr() == 0, "request fresh parameter sets");
    }
    int outputs = 0;
    const int status = encoder->Encode(frame, [&](const EncodedFrame& encoded) {
      if (n != 1) {
        const auto sps = HevcAccessUnitChroma(encoded.Buffer(), encoded.Size());
        Check(encoded.FrameType() == kVideoFrameKey && sps && sps->chroma_format_idc == 3 &&
              sps->bit_depth_luma_minus8 == 0, "HEVC SPS signals 8-bit RExt on every IDR");
      }
      return decoder->Decode(Receive(encoded), [&](const DecodedFrame* decoded) {
        Check(decoded->NativeFrame() && !decoded->Buffer() && decoded->CapturedTimestamp() == 10000 + n &&
              decoded->ReceivedTimestamp() == 23000 && decoded->DecodeStartTimestamp() == 23100,
              "native decode preserves frame timing");
        CheckCheckerboard(*decoded->NativeFrame(), reversed);
        if (!n) pinned = NativeVideoFrameRef(decoded->NativeFrame());
        ++outputs;
      });
    });
    Check(status == 0 && outputs == 1, "one synchronous decoded frame per input");
    Check(pinned.Get() != nullptr, "retain decoded picture across decoder reuse");
    CheckCheckerboard(*pinned.Get(), false);
  }
  decoder.reset();
  CheckCheckerboard(*pinned.Get(), false);
}

#if defined(__APPLE__)
void TestAppleCapture(bool hardware) {
  auto clock = std::make_shared<SystemClock>();
  auto encoder = CreateDesktopHevcEncoder(clock, hardware);
  auto software = CreateDesktopHevcDecoder(clock, nullptr);
  auto native = std::make_unique<VideoToolboxDecoder>(clock, true, VideoCodecType::H265);
  Check(native->Init() == 0, "initialize Apple decoder");
  auto apple = CreateDesktopHevcDecoder(clock, std::move(native));
  Check(encoder->Init(Configuration()) == 0 && software->Init() == 0 && apple->Init() == 0,
        "initialize Apple source and desktop decoders");
  CVPixelBufferRef pb = nullptr;
  Check(CVPixelBufferCreate(nullptr, kWidth, kHeight, kCVPixelFormatType_444YpCbCr10BiPlanarFullRange,
                            nullptr, &pb) == kCVReturnSuccess &&
        CVPixelBufferLockBaseAddress(pb, 0) == kCVReturnSuccess, "create xf44 input");
  for (size_t plane = 0; plane < 2; ++plane)
    std::memset(CVPixelBufferGetBaseAddressOfPlane(pb, plane), 0x80,
                CVPixelBufferGetBytesPerRowOfPlane(pb, plane) * kHeight);
  CVPixelBufferUnlockBaseAddress(pb, 0);
  MiniRtcNativeVideoFrame desc{};
  desc.struct_size = sizeof(desc);
  desc.width = kWidth;
  desc.height = kHeight;
  desc.type = MiniRtcNativeVideoFrameCVPixelBuffer;
  desc.payload.cv_pixel_buffer = desc.owner = pb;
  desc.retain = [](void* owner) { CVPixelBufferRetain(static_cast<CVPixelBufferRef>(owner)); };
  desc.release = [](void* owner) { CVPixelBufferRelease(static_cast<CVPixelBufferRef>(owner)); };
  desc.copy_to_nv12 = [](void*, uint8_t*, size_t) -> int {
    Check(false, "4:4:4 capture must never materialize as NV12");
    return -1;
  };
  RawFrame input(desc);
  CVPixelBufferRelease(pb);
  input.SetCapturedTimestamp(67000);
  EncodedFrame idr;
  Check(encoder->Encode(input, [&](const EncodedFrame& frame) { idr = frame; return 0; }) == 0,
        "encode xf44 with requested backend");
  const auto sps = HevcAccessUnitChroma(idr.Buffer(), idr.Size());
  Check(sps && sps->chroma_format_idc == 3, "Apple source produced a 4:4:4 IDR");
  for (auto* decoder : {software.get(), apple.get()}) {
    std::atomic<bool> delivered{false};
    Check(decoder->Decode(Receive(idr), [&](const DecodedFrame* frame) {
      const auto* image = frame->NativeFrame();
      Check(image && image->width == kWidth && image->height == kHeight, "decoded Apple source");
      if (image->type == MiniRtcNativeVideoFrameCVPixelBuffer) {
        const auto format = CVPixelBufferGetPixelFormatType(
            static_cast<CVPixelBufferRef>(image->payload.cv_pixel_buffer));
        Check(format == (sps->bit_depth_luma_minus8 == 2 ? kCVPixelFormatType_444YpCbCr10BiPlanarFullRange
                                                         : kCVPixelFormatType_444YpCbCr8BiPlanarFullRange),
              "native Apple decode preserves SPS chroma and depth");
      } else {
        Check(ValidI444(*image) && image->payload.cpu_i444.bit_depth == 8 + sps->bit_depth_luma_minus8,
              "software decode preserves Apple SPS chroma and depth");
      }
      delivered.store(true);
    }) == 0 && delivered.load(), "decode the first IDR without losing a rejected hardware frame");
    std::printf("%s to %s, 4:4:4 %d-bit\n", encoder->GetEncoderName().c_str(),
                decoder->GetDecoderName().c_str(), 8 + sps->bit_depth_luma_minus8);
  }
}
#endif
}  // namespace

int main() {
  Check(MiniRtcCanEncodeHevc444() && MiniRtcCanDecodeHevc444(), "desktop HEVC capability");
  TestSoftware();
#if defined(__APPLE__)
  TestAppleCapture(false);
  TestAppleCapture(true);
#endif
  std::puts("hevc_444_roundtrip_test passed");
}
