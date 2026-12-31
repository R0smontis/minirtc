#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#include "desktop_hevc.h"
#include "hevc_sps_chroma.h"
#include "i444_frame.h"
#if defined(_WIN32)
#include "video_decoder_factory.h"
#endif
#if defined(__APPLE__)
#include "video_toolbox/video_toolbox_decoder.h"
#include "video_toolbox/video_toolbox_encoder.h"
#include "mac_i444_frame.h"
#include <future>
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
  auto decoder = CreateDesktopHevcDecoder(clock, nullptr, false);
  Check(encoder->Init(Configuration()) == 0 && decoder->Init() == 0, "open x265 and FFmpeg");
  Check(encoder->GetEncoderName() == "x265 (H.265 4:4:4)", "report software 4:4:4 encoder");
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
    Check(decoder->GetDecoderName() == "FFmpeg (H.265 4:4:4)", "report software 4:4:4 decoder");
    Check(pinned.Get() != nullptr, "retain decoded picture across decoder reuse");
    CheckCheckerboard(*pinned.Get(), false);
  }
  decoder.reset();
  CheckCheckerboard(*pinned.Get(), false);
}


#if defined(_WIN32) && !USE_CUDA
void TestNvencDesktopVbv() {
  auto clock = std::make_shared<SystemClock>();
  auto encoder = CreateDesktopHevcEncoder(clock, true);
  auto config = Configuration();
  config.init_width = 3840;
  config.init_height = 2160;
  config.max_frame_rate = 120;
  config.average_bitrate = config.init_bitrate = config.max_bitrate = 60'000'000;
  config.limit_desktop_hevc_bursts = true;
  Check(encoder->Init(config) == 0, "open 4K HEVC encoder");
  if (encoder->GetEncoderName().find("NVENC") == std::string::npos) {
    std::puts("SKIP: compatible 4K NVENC RExt encoder unavailable");
    return;
  }
  auto decoder = CreateDesktopHevcDecoder(clock, nullptr, false);
  Check(decoder->Init() == 0, "open HEVC decoder for NVENC VBV test");
  I444FramePool capture;
  std::vector<uint8_t> bgra(static_cast<size_t>(config.init_width) * config.init_height * 4);
  for (int n = 0; n < 12; ++n) {
    // A whole-screen change with fine edges. Switch route profiles and the
    // target rate in both directions without asking for a keyframe.
    const bool limit = n < 4 || n >= 8;
    encoder->SetDesktopHevcBurstLimit(limit);
    Check(encoder->SetTargetBitrate(limit ? 60'000'000 : 40'000'000) == 0,
          "update NVENC target bitrate");
    for (int y = 0; y < config.init_height; ++y) {
      for (int x = 0; x < config.init_width; ++x) {
        const bool blue = ((x / 64 + y / 64 + n) & 1) != 0;
        uint8_t* pixel = bgra.data() + (y * config.init_width + x) * 4;
        pixel[0] = blue ? 220 : 32;
        pixel[1] = ((x + n * 7) & 31) + 32;
        pixel[2] = blue ? 32 : 220;
        pixel[3] = 255;
      }
    }
    const auto* image = capture.Convert(bgra.data(), config.init_width * 4,
                                        config.init_width, config.init_height);
    Check(image != nullptr, "convert 4K screen test pattern");
    RawFrame input(*image);
    input.SetCapturedTimestamp(100'000 + n * 8'333);
    bool delivered = false;
    const auto status = encoder->Encode(input, [&](const EncodedFrame& encoded) {
      Check(encoded.FrameType() == (n == 0 ? kVideoFrameKey : kVideoFrameDelta),
            "NVENC VBV and bitrate changes do not request additional keyframes");
      return decoder->Decode(Receive(encoded), [&](const DecodedFrame* decoded) {
        const auto* frame = decoded->NativeFrame();
        delivered = frame && ValidI444(*frame) && frame->width == config.init_width &&
                    frame->height == config.init_height && frame->payload.cpu_i444.bit_depth == 8 &&
                    decoded->CapturedTimestamp() == input.CapturedTimestamp();
      });
    });
    Check(status == 0 && delivered && encoder->GetEncoderName().find("NVENC") != std::string::npos,
          "NVENC keeps producing valid 4K 4:4:4 frames across VBV changes");
  }
  std::puts("NVENC desktop VBV round trip passed");
}
#endif

void TestChromaSwitch() {
  auto clock = std::make_shared<SystemClock>();
  auto encoder = CreateDesktopHevcEncoder(clock, false);
  Check(encoder->Init(Configuration()) == 0, "open switching encoder");
#if defined(_WIN32)
  auto decoder = VideoDecoderFactory::CreateInitializedVideoDecoder(clock, true, VideoCodecType::H265);
  Check(decoder != nullptr, "open Windows desktop decoder");
#else
  auto decoder = CreateDesktopHevcDecoder(clock, nullptr, false);
  Check(decoder->Init() == 0, "open switching decoder");
#endif
  const auto main_name = decoder->GetDecoderName();
  I444FramePool capture;
  std::vector<uint8_t> bgra(kWidth * kHeight * 4);
  for (int y = 0; y < kHeight; ++y) {
    for (int x = 0; x < kWidth; ++x)
      bgra[4 * (y * kWidth + x) + (((x + y) & 1) ? 0 : 2)] = 255;
  }
  const auto* image = capture.Convert(bgra.data(), kWidth * 4, kWidth, kHeight);
  Check(image != nullptr, "capture switch source");
  for (int i = 0; i < 3; ++i) {
    const bool full = i != 1;
    RawFrame input(*image);
    input.SetCapturedTimestamp(20000 + i);
    if (!full) Check(input.MaterializeNativeFrame(), "switch source to NV12");
    bool delivered = false;
    const int rc = encoder->Encode(input, [&](const EncodedFrame& encoded) {
      auto sps = HevcAccessUnitChroma(encoded.Buffer(), encoded.Size());
      Check(encoded.FrameType() == kVideoFrameKey && sps && sps->chroma_format_idc == (full ? 3 : 1),
            "each chroma transition emits new SPS and IDR");
      return decoder->Decode(Receive(encoded), [&](const DecodedFrame* decoded) {
        Check(decoded->CapturedTimestamp() == input.CapturedTimestamp(), "transition frame timestamp");
        if (full) {
          Check(decoded->NativeFrame() != nullptr, "4:4:4 output after transition");
          CheckCheckerboard(*decoded->NativeFrame(), false);
        } else {
          Check(decoded->DecodedWidth() == kWidth && decoded->DecodedHeight() == kHeight,
                "4:2:0 output after transition");
        }
        delivered = true;
      });
    });
    Check(rc == 0 && delivered, "first picture survives each decoder change");
    if (full) {
      const auto name = decoder->GetDecoderName();
      Check(name == "D3D11VA (H.265 4:4:4)" || name == "FFmpeg (H.265 4:4:4)",
            "report active full-chroma decoder");
    } else {
      Check(decoder->GetDecoderName() == main_name, "resume original Main decoder");
      Check(encoder->GetEncoderName() == "x265 (H.265)", "report Main encoder");
    }
  }
}

#if defined(__APPLE__)
void TestApplePqSwitch(bool full_chroma) {
  auto clock = std::make_shared<SystemClock>();
  auto settings = Configuration();
  if (!full_chroma) settings.video_chroma_format = MiniRtcVideoChromaFormat::Yuv420;
  std::unique_ptr<MediaCodec> encoder;
  if (full_chroma) encoder = CreateDesktopHevcEncoder(clock, true);
  else encoder = std::make_unique<VideoToolboxEncoder>(clock, VideoCodecType::H265);
  Check(encoder->Init(settings) == 0, "create HEVC encoder for live PQ switch");
  I444FramePool conversions;
  auto decoder = CreateDesktopHevcDecoder(clock, nullptr, false);
  Check(decoder->Init() == 0, "create PQ verification decoder");
  for (int i = 0; i < 3; ++i) {
    const bool pq = i == 1;
    CVPixelBufferRef pb = nullptr;
    Check(CVPixelBufferCreate(nullptr, kWidth, kHeight, kCVPixelFormatType_444YpCbCr10BiPlanarFullRange,
                              nullptr, &pb) == kCVReturnSuccess, "allocate native xf44 ramp");
    CVPixelBufferLockBaseAddress(pb, 0);
    for (size_t plane = 0; plane < 2; ++plane) {
      auto* data = static_cast<uint16_t*>(CVPixelBufferGetBaseAddressOfPlane(pb, plane));
      std::fill_n(data, CVPixelBufferGetBytesPerRowOfPlane(pb, plane) * kHeight / 2,
                  static_cast<uint16_t>((plane ? 512 : 591) << 6));
    }
    CVPixelBufferUnlockBaseAddress(pb, 0);
    CVBufferSetAttachment(pb, kCVImageBufferTransferFunctionKey, pq ?
        kCVImageBufferTransferFunction_SMPTE_ST_2084_PQ : kCVImageBufferTransferFunction_ITU_R_709_2,
        kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferColorPrimariesKey, pq ?
        kCVImageBufferColorPrimaries_ITU_R_2020 : kCVImageBufferColorPrimaries_ITU_R_709_2,
        kCVAttachmentMode_ShouldPropagate);
    CVBufferSetAttachment(pb, kCVImageBufferYCbCrMatrixKey, pq ?
        kCVImageBufferYCbCrMatrix_ITU_R_2020 : kCVImageBufferYCbCrMatrix_ITU_R_709_2,
        kCVAttachmentMode_ShouldPropagate);
    MiniRtcNativeVideoFrame desc{};
    desc.struct_size = sizeof(desc);
    Check(Mac444IsPq(pb) == pq, "10-bit SDR is not PQ");
    auto* planes = conversions.Acquire(kWidth, kHeight, pq);
    Check(planes && Mac444ToPlanar(pb, *planes), "deinterleave Apple fallback");
    if (pq) {
      Check(reinterpret_cast<const uint16_t*>(planes->Plane(0))[kWidth * kHeight - 1] == (591 << 6) &&
            reinterpret_cast<const uint16_t*>(planes->Plane(2))[kWidth - 1] == (512 << 6),
            "software scaling must not truncate 10-bit samples");
    } else {
      Check(planes->Plane(0)[kWidth * kHeight - 1] == (591 >> 2), "restore SDR byte stride");
    }
    desc.width = kWidth; desc.height = kHeight;
    desc.type = MiniRtcNativeVideoFrameCVPixelBuffer;
    desc.payload.cv_pixel_buffer = desc.owner = pb;
    desc.retain = [](void* p) { CVPixelBufferRetain(static_cast<CVPixelBufferRef>(p)); };
    desc.release = [](void* p) { CVPixelBufferRelease(static_cast<CVPixelBufferRef>(p)); };
    desc.copy_to_nv12 = [](void*, uint8_t*, size_t) -> int {
      Check(false, "10-bit Apple input must stay native during a transfer change");
      return -1;
    };
    RawFrame input(desc);
    CVPixelBufferRelease(pb);
    input.SetCapturedTimestamp(100000 + 33333 * i);
    auto output = std::make_shared<std::promise<EncodedFrame>>();
    auto result = output->get_future();
    Check(encoder->Encode(input, [output](const EncodedFrame& frame) {
      output->set_value(frame); return 0;
    }) == 0 && result.wait_for(std::chrono::seconds(2)) == std::future_status::ready,
          "same-resolution transfer change must produce a fresh frame");
    const auto idr = result.get();
    auto sps = HevcAccessUnitChroma(idr.Buffer(), idr.Size());
    Check(idr.FrameType() == kVideoFrameKey && sps && sps->chroma_format_idc == (full_chroma ? 3 : 1) &&
          (!pq || (sps->bit_depth_luma_minus8 == 2 && sps->bit_depth_chroma_minus8 == 2)),
          "Mac PQ profile or depth not preserved");
    if (full_chroma) {
      bool seen = false;
      Check(decoder->Decode(Receive(idr), [&](const DecodedFrame* frame) {
        const auto* image = frame->NativeFrame();
        seen = image && ValidI444(*image) && !!image->payload.cpu_i444.hdr10 == pq;
      }) == 0 && seen, "PQ VUI must track the live switch in both directions");
    }
  }
}

void TestAppleCapture(bool hardware) {
  auto clock = std::make_shared<SystemClock>();
  auto encoder = CreateDesktopHevcEncoder(clock, hardware);
  auto software = CreateDesktopHevcDecoder(clock, nullptr, false);
  auto native = std::make_unique<VideoToolboxDecoder>(clock, true, VideoCodecType::H265);
  Check(native->Init() == 0, "initialize Apple decoder");
  auto apple = CreateDesktopHevcDecoder(clock, std::move(native), true);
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
  TestChromaSwitch();
#if defined(_WIN32) && !USE_CUDA
  TestNvencDesktopVbv();
#endif
#if defined(__APPLE__)
  TestAppleCapture(false);
  TestAppleCapture(true);
  TestApplePqSwitch(true);
  TestApplePqSwitch(false);
#endif
  std::puts("hevc_444_roundtrip_test passed");
}
