// Inline-decode capability probing and zero-copy reassembly contract
// verification on real Apple Silicon. Compile: see xmake.lua target
// `inline_decode_and_reassembly_test`.
//
// Methodology, in four parts, all against the real hardware-backed
// VideoToolboxEncoder + VideoToolboxDecoder. No mocks, no sleeps, no
// polling: every wait is a bounded condition-variable predicate wait, and
// every codec callback owns a shared_ptr to its result state, so a callback
// that outlives a timed-out wait can never touch dead memory.
//
//   1. ReceivedFrame(capacity) zero-copy reassembly contract: the explicit
//      capacity constructor allocates the writable payload once with
//      logical Size() == 0, MutableBuffer() addresses that storage
//      directly, contiguous writes plus SetSize(actual) seal the frame
//      without relocating, copying, or changing ownership, and the sealed
//      bytes are byte-exact.
//   2. Full-range BT.709 native pipeline: encode flat 4:2:0 bands at
//      Y = 0, 2, 253, 255 with neutral chroma from a CVPixelBuffer
//      carrying the BT.709 matrix attachment, decode with
//      native_video_output enabled, and assert the output is a full-range
//      420f CVPixelBuffer. The bitstream SPS/VUI is parsed as ground truth
//      (production H264BitstreamParser for H.264, a spec-exact HEVC parser
//      in this file): the encoded stream must signal full-range BT.709,
//      and the decoded output matrix attachment is asserted conditional on
//      what the bitstream actually signaled — a pipeline cannot propagate
//      color information the encoder never wrote. Luma statistics sampled
//      from flat band interiors prove the dark and bright extremes beyond
//      the video-range [16,235] window were NOT clamped away. Tolerances
//      are tight for a lossy codec; every measurement is printed.
//   3. MediaCodec::CanDecodeInline classification on a fresh decoder, a
//      warmed steady-state decoder, same-parameter-set IDRs, changed-SPS/
//      PPS IDRs, and the recovery path — for both H.264 and H.265. The
//      contract under test: a fresh decoder must refuse every frame
//      (false); steady-state P-frames and same-parameter IDRs are
//      inline-decodable (true); parameter-set changes and recovery are
//      never inline-decodable (false).
//   4. Queue/cold compatibility: a frame classified false still decodes
//      correctly through the ordinary asynchronous Decode() path.

#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

#include "media/video/decode/video_toolbox/video_toolbox_decoder.h"
#include "media/video/encode/video_toolbox/video_toolbox_encoder.h"
#include "media/video/encode/h264_bitstream_parser.h"
#include "media/hevc_sps_chroma.h"
#include "clock/system_clock.h"

using namespace minirtc;

namespace {

constexpr int kWidth = 320;
constexpr int kHeight = 192;
constexpr uint8_t kBandValues[4] = {0, 2, 253, 255};
constexpr int kBandCount = 4;
constexpr uint8_t kVideoRangeBandValues[kBandCount] = {16, 71, 180, 235};
constexpr uint8_t kVideoRangeCb = 100;
constexpr uint8_t kVideoRangeCr = 152;
constexpr int64_t kDecodeCaptureUs = 1'000'000;
constexpr int64_t kDecodeReceiveUs = 1'017'000;
// Tolerances for the lossy round trip. Flat interiors compress almost
// exactly at a generous bitrate, so the spread inside one band and the
// deviation of the two interior bands from their input level stay in low
// single digits. The extremes are asserted structurally: they must sit
// outside the video-range window a clipping pipeline would collapse onto.
constexpr int kMaxSpread = 6;
constexpr int kMaxInteriorError = 4;
constexpr int kMaxChromaDeviation = 10;
constexpr double kMinExtremeMargin = 4.0;

int failures = 0;
#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

const char* CodecName(VideoCodecType codec) {
  return codec == VideoCodecType::H265 ? "H.265" : "H.264";
}

void PrintFourcc(OSType format, char out[5]) {
  out[0] = static_cast<char>((format >> 24) & 0xff);
  out[1] = static_cast<char>((format >> 16) & 0xff);
  out[2] = static_cast<char>((format >> 8) & 0xff);
  out[3] = static_cast<char>(format & 0xff);
  out[4] = '\0';
}

// ---------------------------------------------------------------------------
// Native CVPixelBuffer input: full-range 420f, BT.709 matrix, planar test
// bands. Horizontal bands of equal height; chroma neutral everywhere.
// ---------------------------------------------------------------------------
struct NativeInput {
  CVPixelBufferRef pixel_buffer = nullptr;
  MiniRtcNativeVideoFrame descriptor{};

  ~NativeInput() {
    if (pixel_buffer) CFRelease(pixel_buffer);
  }
};

void RetainOwner(void* owner) {
  if (owner) CVPixelBufferRetain(static_cast<CVPixelBufferRef>(owner));
}

void ReleaseOwner(void* owner) {
  if (owner) CVPixelBufferRelease(static_cast<CVPixelBufferRef>(owner));
}

// copy_to_nv12 for the input descriptor: straight plane copy honoring
// strides, no color conversion — the test measures the encoded result, not
// a normalized CPU frame.
int CopyOwnerToNv12(void* owner, uint8_t* destination, size_t destination_size) {
  auto pixel_buffer = static_cast<CVPixelBufferRef>(owner);
  if (!pixel_buffer || !destination) return -1;
  const size_t width = CVPixelBufferGetWidth(pixel_buffer);
  const size_t height = CVPixelBufferGetHeight(pixel_buffer);
  const size_t required = width * height * 3 / 2;
  if (destination_size < required ||
      CVPixelBufferLockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly) !=
          kCVReturnSuccess) {
    return -1;
  }
  const auto* y_plane = static_cast<const uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 0));
  const auto* uv_plane = static_cast<const uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 1));
  const size_t y_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 0);
  const size_t uv_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 1);
  int result = 0;
  if (!y_plane || !uv_plane) {
    result = -1;
  } else {
    for (size_t row = 0; row < height; ++row) {
      memcpy(destination + row * width, y_plane + row * y_stride, width);
    }
    uint8_t* uv_destination = destination + width * height;
    for (size_t row = 0; row < height / 2; ++row) {
      memcpy(uv_destination + row * width, uv_plane + row * uv_stride, width);
    }
  }
  CVPixelBufferUnlockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly);
  return result;
}

bool CreateNativeInput(int width, int height, NativeInput* out,
                       bool full_range = true) {
  CVPixelBufferRef pixel_buffer = nullptr;
  NSDictionary* attributes = @{
    (id)kCVPixelBufferIOSurfacePropertiesKey : @{},
    (id)kCVPixelBufferMetalCompatibilityKey : @YES,
  };
  const OSType format = full_range ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
                                   : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
  if (CVPixelBufferCreate(
          nullptr, width, height, format,
          (__bridge CFDictionaryRef)attributes, &pixel_buffer) != kCVReturnSuccess ||
      !pixel_buffer) {
    std::printf("FAIL: could not create input CVPixelBuffer\n");
    return false;
  }
  // The matrix attachment is the propagation under test: it must survive
  // the encode/decode round trip and reappear on the decoded output.
  CVBufferSetAttachment(pixel_buffer, kCVImageBufferYCbCrMatrixKey,
                        kCVImageBufferYCbCrMatrix_ITU_R_709_2,
                        kCVAttachmentMode_ShouldPropagate);
  CVBufferSetAttachment(pixel_buffer, kCVImageBufferColorPrimariesKey,
                        kCVImageBufferColorPrimaries_ITU_R_709_2,
                        kCVAttachmentMode_ShouldPropagate);
  CVBufferSetAttachment(pixel_buffer, kCVImageBufferTransferFunctionKey,
                        kCVImageBufferTransferFunction_ITU_R_709_2,
                        kCVAttachmentMode_ShouldPropagate);

  if (CVPixelBufferLockBaseAddress(pixel_buffer, 0) != kCVReturnSuccess) {
    CFRelease(pixel_buffer);
    return false;
  }
  auto* y_plane = static_cast<uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 0));
  auto* uv_plane = static_cast<uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 1));
  const size_t y_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 0);
  const size_t uv_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 1);
  const int band_height = height / kBandCount;
  const uint8_t* bands = full_range ? kBandValues : kVideoRangeBandValues;
  for (int band = 0; band < kBandCount; ++band) {
    const int row_begin = band * band_height;
    const int row_end = (band == kBandCount - 1) ? height : row_begin + band_height;
    for (int row = row_begin; row < row_end; ++row) {
      memset(y_plane + row * y_stride, bands[band], width);
    }
  }
  for (int row = 0; row < height / 2; ++row) {
    auto* uv = uv_plane + row * uv_stride;
    const int band = row * 2 / band_height;
    if (full_range || band == 0 || band == kBandCount - 1) {
      memset(uv, 128, width);
    } else {
      for (int x = 0; x < width; x += 2) {
        uv[x] = kVideoRangeCb;
        uv[x + 1] = kVideoRangeCr;
      }
    }
  }
  CVPixelBufferUnlockBaseAddress(pixel_buffer, 0);

  out->pixel_buffer = pixel_buffer;
  out->descriptor.struct_size = sizeof(out->descriptor);
  out->descriptor.type = MiniRtcNativeVideoFrameCVPixelBuffer;
  out->descriptor.width = static_cast<uint32_t>(width);
  out->descriptor.height = static_cast<uint32_t>(height);
  out->descriptor.payload.cv_pixel_buffer = pixel_buffer;
  out->descriptor.owner = pixel_buffer;
  out->descriptor.retain = &RetainOwner;
  out->descriptor.release = &ReleaseOwner;
  out->descriptor.copy_to_nv12 = &CopyOwnerToNv12;
  return true;
}

// ---------------------------------------------------------------------------
// Synchronous one-shot codec harness. Each frame is submitted and then we
// block on a condition variable until exactly one output callback arrives.
// The callback lambda captures a shared_ptr to the result state, so the
// callback is self-owning: even if the bounded wait times out and the
// caller walks away, a late callback writes into live memory and releases
// the state when the codec drops its copy of the closure.
// ---------------------------------------------------------------------------
struct EncodeResult {
  std::mutex mutex;
  std::condition_variable cv;
  std::vector<uint8_t> bits;
  bool keyframe = false;
  bool fired = false;
};

struct EncodedOutput {
  std::vector<uint8_t> bits;
  bool keyframe = false;
  bool fired = false;
};

EncodedOutput EncodeOneFrame(VideoToolboxEncoder* encoder,
                             const MiniRtcNativeVideoFrame& descriptor,
                             int64_t pts_us) {
  auto state = std::make_shared<EncodeResult>();
  RawFrame raw(descriptor);
  raw.SetCapturedTimestamp(pts_us);
  const int rc = encoder->Encode(raw, [state](const EncodedFrame& frame) {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->bits.assign(frame.Buffer(), frame.Buffer() + frame.Size());
    state->keyframe = frame.FrameType() == VideoFrameType::kVideoFrameKey;
    state->fired = true;
    state->cv.notify_all();
    return 0;
  });
  EncodedOutput output;
  if (rc != 0) {
    std::printf("FAIL line %d: encode submission rc=%d\n", __LINE__, rc);
    ++failures;
    return output;
  }

  std::unique_lock<std::mutex> lock(state->mutex);
  const bool completed = state->cv.wait_for(lock, std::chrono::seconds(5),
                                            [&] { return state->fired; });
  CHECK(completed);
  output.bits = state->bits;
  output.keyframe = state->keyframe;
  output.fired = state->fired;
  return output;
}

struct DecodedOutput {
  // Deep copy of the decoded pixel payload: the planes are copied inside
  // the callback while the borrowed native descriptor is still valid, so
  // no decoder or pixel-buffer lifetime propagates into the measurements.
  std::vector<uint8_t> y_plane;
  std::vector<uint8_t> uv_plane;
  int width = 0;
  int height = 0;
  size_t y_stride = 0;
  size_t uv_stride = 0;
  OSType pixel_format = 0;
  int64_t captured_us = 0;
  int64_t received_us = 0;
  bool bt709 = false;
  bool had_matrix_attachment = false;
  bool native_descriptor = false;
  bool fired = false;
};

struct DecodeResult {
  std::mutex mutex;
  std::condition_variable cv;
  DecodedOutput output;
};

// Decode one frame through the real asynchronous decoder and wait for its
// output. With native_video_output=true the decoded frame carries the
// borrowed CVPixelBuffer descriptor; the planes are copied inside the
// callback, which is the only scope where the descriptor is valid.
DecodedOutput DecodeOneFrame(VideoToolboxDecoder* decoder,
                             const uint8_t* bits, size_t size,
                             bool inline_decode = false) {
  auto state = std::make_shared<DecodeResult>();

  auto received = std::make_unique<ReceivedFrame>(bits, size);
  received->SetCapturedTimestamp(kDecodeCaptureUs);
  received->SetReceivedTimestamp(kDecodeReceiveUs);
  std::function<void(const DecodedFrame*)> on_decoded =
      [state](const DecodedFrame* decoded) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->output.fired = true;
        if (decoded) {
          state->output.captured_us = decoded->CapturedTimestamp();
          state->output.received_us = decoded->ReceivedTimestamp();
        }
        const MiniRtcNativeVideoFrame* native =
            decoded ? decoded->NativeFrame() : nullptr;
        if (native && native->type == MiniRtcNativeVideoFrameCVPixelBuffer &&
            native->payload.cv_pixel_buffer) {
          state->output.native_descriptor = true;
          auto pixel_buffer =
              static_cast<CVPixelBufferRef>(native->payload.cv_pixel_buffer);
          state->output.pixel_format = CVPixelBufferGetPixelFormatType(pixel_buffer);
          state->output.width = static_cast<int>(CVPixelBufferGetWidth(pixel_buffer));
          state->output.height = static_cast<int>(CVPixelBufferGetHeight(pixel_buffer));
          if (CFTypeRef matrix = CVBufferCopyAttachment(
                  pixel_buffer, kCVImageBufferYCbCrMatrixKey, nullptr)) {
            state->output.had_matrix_attachment = true;
            state->output.bt709 = CFEqual(matrix, kCVImageBufferYCbCrMatrix_ITU_R_709_2);
            CFRelease(matrix);
          }
          if (CVPixelBufferLockBaseAddress(
                  pixel_buffer, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess) {
            state->output.y_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 0);
            state->output.uv_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 1);
            const auto* y_plane = static_cast<const uint8_t*>(
                CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 0));
            const auto* uv_plane = static_cast<const uint8_t*>(
                CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 1));
            if (y_plane && uv_plane) {
              state->output.y_plane.assign(y_plane,
                                    y_plane + state->output.y_stride * state->output.height);
              state->output.uv_plane.assign(
                  uv_plane, uv_plane + state->output.uv_stride * (state->output.height / 2));
            }
            CVPixelBufferUnlockBaseAddress(pixel_buffer,
                                           kCVPixelBufferLock_ReadOnly);
          }
        }
        state->cv.notify_all();
      };
  const int rc = inline_decode
      ? decoder->TryDecodeInline(*received, on_decoded).value_or(-1)
      : decoder->Decode(std::move(received), std::move(on_decoded));
  // Inline submission may return before VideoToolbox consumes its sample.
  received.reset();
  DecodedOutput output;
  if (rc != 0) {
    return output;  // submission rejected — fired stays false
  }
  std::unique_lock<std::mutex> lock(state->mutex);
  state->cv.wait_for(lock, std::chrono::seconds(5), [&] { return state->output.fired; });
  // Snapshot under the lock: the planes are already deep copies, so the
  // returned object is fully detached from the callback machinery.
  output = state->output;
  return output;
}

// Sample the interior of horizontal band `band`: middle rows, horizontally
// inset, so codec edge transients never pollute the statistic.
struct BandStats {
  int mean_x1000 = 0;
  int min_value = 0;
  int max_value = 0;
  int samples = 0;
};

BandStats SampleBand(const DecodedOutput& frame, int band, int band_height) {
  BandStats stats;
  const int row_begin = band * band_height + band_height / 4;
  const int row_end = band * band_height + (3 * band_height) / 4;
  const int inset = frame.width / 8;
  long long sum = 0;
  stats.min_value = 255;
  stats.max_value = 0;
  for (int row = row_begin; row < row_end; ++row) {
    for (int x = inset; x < frame.width - inset; ++x) {
      const int v = frame.y_plane[static_cast<size_t>(row) * frame.y_stride + x];
      sum += v;
      stats.min_value = std::min(stats.min_value, v);
      stats.max_value = std::max(stats.max_value, v);
      ++stats.samples;
    }
  }
  stats.mean_x1000 =
      stats.samples ? static_cast<int>(sum * 1000 / stats.samples) : 0;
  return stats;
}

// ---------------------------------------------------------------------------
// Annex-B NALU utilities for parameter-set manipulation.
// ---------------------------------------------------------------------------
struct NaluSpan {
  size_t offset = 0;  // offset of the first byte of the NAL header
  size_t size = 0;    // NAL size excluding the start code
  unsigned type = 0;  // codec-specific NAL unit type
};

std::vector<NaluSpan> ParseNalus(const std::vector<uint8_t>& bits, bool hevc) {
  std::vector<NaluSpan> spans;
  const size_t size = bits.size();
  size_t payload = size;
  for (size_t i = 0; i + 2 < size;) {
    if (bits[i] || bits[i + 1]) {
      ++i;
      continue;
    }
    size_t prefix = 0;
    if (bits[i + 2] == 1) {
      prefix = 3;
    } else if (bits[i + 2] == 0 && i + 3 < size && bits[i + 3] == 1) {
      prefix = 4;
    } else {
      ++i;
      continue;
    }
    if (i > payload && i - payload > 0) {
      NaluSpan span;
      span.offset = payload;
      span.size = i - payload;
      span.type = hevc ? (bits[payload] >> 1) & 0x3f : bits[payload] & 0x1f;
      spans.push_back(span);
    }
    i += prefix;
    payload = i;
  }
  if (payload < size) {
    NaluSpan span;
    span.offset = payload;
    span.size = size - payload;
    span.type = hevc ? (bits[payload] >> 1) & 0x3f : bits[payload] & 0x1f;
    spans.push_back(span);
  }
  return spans;
}

std::vector<uint8_t> WithMixedStartCodes(const std::vector<uint8_t>& bits,
                                         const std::vector<NaluSpan>& spans) {
  constexpr uint8_t kStartCode[] = {0, 0, 0, 1};
  std::vector<uint8_t> mixed;
  mixed.reserve(bits.size());
  for (size_t i = 0; i < spans.size(); ++i) {
    const auto& span = spans[i];
    mixed.insert(mixed.end(), std::begin(kStartCode) + (i % 2 == 0),
                 std::end(kStartCode));
    mixed.insert(mixed.end(), bits.begin() + span.offset,
                 bits.begin() + span.offset + span.size);
  }
  return mixed;
}

bool IsParameterSetType(unsigned type, bool hevc) {
  if (hevc) return type == 32 || type == 33 || type == 34;  // VPS/SPS/PPS
  return type == 7 || type == 8;                           // SPS/PPS
}

// Rebuild an Annex-B access unit from spans, flipping one bit inside every
// parameter-set NAL (VPS/SPS/PPS for HEVC, SPS/PPS for H.264). The
// decoder's change detection compares raw NAL bytes, so any bit flip is a
// parameter change regardless of whether the mutated set is semantically
// valid — this only ever feeds the non-mutating classifier, never Decode.
std::vector<uint8_t> MutateParameterSets(const std::vector<uint8_t>& bits,
                                         const std::vector<NaluSpan>& spans,
                                         bool hevc) {
  static const uint8_t kStartCode[] = {0, 0, 0, 1};
  std::vector<uint8_t> out;
  out.reserve(bits.size() + 16);
  for (const NaluSpan& span : spans) {
    out.insert(out.end(), std::begin(kStartCode), std::end(kStartCode));
    const size_t payload_offset = out.size();
    out.insert(out.end(), bits.begin() + span.offset,
               bits.begin() + span.offset + span.size);
    if (IsParameterSetType(span.type, hevc) && span.size > 2) {
      // Flip one bit near the end of the parameter-set payload — inside
      // the rbsp for any realistic SPS/PPS/VPS — so the raw bytes differ
      // from the cached set without touching the NAL header bytes the
      // decoder validates structurally.
      out[payload_offset + span.size - 1] ^= 0x01;
    }
  }
  return out;
}

// Same access unit minus its parameter-set NALs: the shape of a keyframe
// whose configuration traveled out of band.
std::vector<uint8_t> StripParameterSets(const std::vector<uint8_t>& bits,
                                        const std::vector<NaluSpan>& spans,
                                        bool hevc) {
  static const uint8_t kStartCode[] = {0, 0, 0, 1};
  std::vector<uint8_t> out;
  out.reserve(bits.size());
  for (const NaluSpan& span : spans) {
    if (IsParameterSetType(span.type, hevc)) continue;
    out.insert(out.end(), std::begin(kStartCode), std::end(kStartCode));
    out.insert(out.end(), bits.begin() + span.offset,
               bits.begin() + span.offset + span.size);
  }
  return out;
}

// Concatenated parameter-set bytes of one access unit, in NAL order: the
// exact byte sequence the decoder's raw-byte change detection compares.
std::vector<uint8_t> ParameterSetBytes(const std::vector<uint8_t>& bits,
                                       const std::vector<NaluSpan>& spans,
                                       bool hevc) {
  std::vector<uint8_t> out;
  for (const NaluSpan& span : spans) {
    if (!IsParameterSetType(span.type, hevc)) continue;
    out.insert(out.end(), bits.begin() + span.offset,
               bits.begin() + span.offset + span.size);
  }
  return out;
}

void PrintAccessUnitShape(const char* label, const std::vector<uint8_t>& bits,
                          bool hevc) {
  const auto spans = ParseNalus(bits, hevc);
  std::printf("  %s: %zu bytes, nalus:", label, bits.size());
  for (const NaluSpan& span : spans) {
    std::printf(" type%u(%zu)", span.type, span.size);
  }
  std::printf("\n");
}

// ---------------------------------------------------------------------------
// Bitstream ground truth: what did the encoder actually signal? The
// production encoder tags its CPU-created input BT.601 and VideoToolbox
// may or may not propagate input color attachments into the bitstream —
// the ONLY trustworthy answer is in the emitted SPS itself. H.264 color
// signaling is read with the production H264BitstreamParser; HEVC uses the
// spec-exact (ITU-T H.265 §7.3.2.2.1 + Annex E.2.1) VUI parser below,
// built on the production hevc_sps_detail bit reader and validated
// bit-exactly against hardware-emitted SPS bytes, because a one-bit slip
// invalidates every field downstream.
// ---------------------------------------------------------------------------
struct VuiColorInfo {
  bool sps_parsed = false;
  bool vui_present = false;
  bool video_signal_type_present = false;
  int video_format = -1;         // H.264: 5 = unspecified
  bool video_full_range = false;
  bool colour_description_present = false;
  int colour_primaries = -1;
  int transfer_characteristics = -1;
  int matrix_coefficients = -1;
};

using hevc_sps_detail::BitReader;
using hevc_sps_detail::UnescapeRbsp;
using hevc_sps_detail::SkipScalingList;

void SkipHevcProfileTierLevel(BitReader& br, uint32_t max_sub_layers_minus1) {
  br.ReadBits(2);   // general_profile_space
  br.ReadBits(1);   // general_tier_flag
  br.ReadBits(5);   // general_profile_idc
  br.ReadBits(32);  // general_profile_compatibility_flags
  br.ReadBits(48);  // general_constraint_indicator_flags
  br.ReadBits(8);   // general_level_idc
  uint8_t sub_profile[8] = {};
  uint8_t sub_level[8] = {};
  for (uint32_t i = 0; i < max_sub_layers_minus1; ++i) {
    sub_profile[i] = static_cast<uint8_t>(br.ReadBits(1));
    sub_level[i] = static_cast<uint8_t>(br.ReadBits(1));
  }
  if (max_sub_layers_minus1 > 0) {
    for (uint32_t i = max_sub_layers_minus1; i < 8; ++i) br.ReadBits(2);
  }
  for (uint32_t i = 0; i < max_sub_layers_minus1; ++i) {
    if (sub_profile[i]) br.ReadBits(88);
    if (sub_level[i]) br.ReadBits(8);
  }
}

void SkipHevcShortTermRefPicSet(BitReader& br, uint32_t idx,
                                uint32_t num_short_term_ref_pic_sets,
                                std::vector<uint32_t>& num_delta_pocs) {
  // st_ref_pic_set(i) per H.265 §7.3.2.2.1 note — the inter prediction
  // variant used by hardware encoders is simple, but implement the general
  // structure bit-exactly: num_delta_pocs of prior sets decides the flag
  // counts of later ones.
  uint32_t num_delta = 0;
  if (idx != 0) {
    if (br.ReadBits(1)) {  // inter_ref_pic_set_prediction_flag
      if (idx == num_short_term_ref_pic_sets) br.ReadUE();  // delta_idx_minus1
      br.ReadBits(1);                                          // delta_rps_sign
      br.ReadUE();                                          // abs_delta_rps_minus1
      // Reference the PREVIOUS set's delta count; hardware streams almost
      // never use inter prediction, but a wrong bitcount here corrupts all
      // downstream fields, so implement the general form.
      const uint32_t ref_idx = idx - 1;  // delta_idx_minus1 == 0 in practice
      const uint32_t ref_num = num_delta_pocs[ref_idx] + 1;
      uint32_t used = 0;
      for (uint32_t j = 0; j <= ref_num; ++j) {
        if (!br.ReadBits(1)) {  // used_by_curr_pic_flag
          br.ReadBits(1);       // use_delta_flag
        } else {
          ++used;
        }
      }
      num_delta = used;
      num_delta_pocs[idx] = num_delta;
      return;
    }
  }
  const uint32_t neg = br.ReadUE();
  const uint32_t pos = br.ReadUE();
  for (uint32_t i = 0; i < neg; ++i) {
    br.ReadUE();
    br.ReadBits(1);
  }
  for (uint32_t i = 0; i < pos; ++i) {
    br.ReadUE();
    br.ReadBits(1);
  }
  num_delta = neg + pos;
  num_delta_pocs[idx] = num_delta;
}

// Parse an HEVC SPS NAL (with the 2-byte header) through the VUI colour
// description. Same fail-closed contract as the H.264 parser.
VuiColorInfo ParseHevcSpsVui(const uint8_t* nalu, size_t size) {
  VuiColorInfo info;
  if (!nalu || size < 6 || ((nalu[0] >> 1) & 0x3f) != 33) return info;
  const auto rbsp = UnescapeRbsp(nalu + 2, size - 2);
  if (rbsp.size() < 8) return info;
  BitReader br(rbsp.data(), rbsp.size());

  br.ReadBits(4);                                   // sps_video_parameter_set_id
  const uint32_t max_sub_layers_minus1 = br.ReadBits(3);
  br.ReadBits(1);                                   // sps_temporal_id_nesting_flag
  SkipHevcProfileTierLevel(br, max_sub_layers_minus1);

  br.ReadUE();                                   // sps_seq_parameter_set_id
  const uint32_t chroma_format_idc = br.ReadUE();
  if (chroma_format_idc == 3) br.ReadBits(1);       // separate_colour_plane_flag
  br.ReadUE();                                   // pic_width_in_luma_samples
  br.ReadUE();                                   // pic_height_in_luma_samples
  if (br.ReadBits(1)) {                             // conformance_window_flag
    br.ReadUE();
    br.ReadUE();
    br.ReadUE();
    br.ReadUE();
  }
  br.ReadUE();                                   // bit_depth_luma_minus8
  br.ReadUE();                                   // bit_depth_chroma_minus8
  const uint32_t log2_max_poc_lsb_minus4 = br.ReadUE();
  const uint32_t sub_ordering_info = br.ReadBits(1);
  const uint32_t begin = sub_ordering_info ? 0 : max_sub_layers_minus1;
  for (uint32_t i = begin; i <= max_sub_layers_minus1; ++i) {
    br.ReadUE();  // max_dec_pic_buffering_minus1
    br.ReadUE();  // max_num_reorder_pics
    br.ReadUE();  // max_latency_increase_plus1
  }
  br.ReadUE();  // log2_min_luma_coding_block_size_minus3
  br.ReadUE();  // log2_diff_max_min_luma_coding_block_size
  br.ReadUE();  // log2_min_luma_transform_block_size_minus2
  br.ReadUE();  // log2_diff_max_min_luma_transform_block_size
  br.ReadUE();  // max_transform_hierarchy_depth_inter
  br.ReadUE();  // max_transform_hierarchy_depth_intra
  if (br.ReadBits(1)) {  // scaling_list_enabled_flag
    if (br.ReadBits(1)) {  // sps_scaling_list_data_present_flag
      SkipScalingList(br);
    }
  }
  br.ReadBits(1);  // amp_enabled_flag
  br.ReadBits(1);  // sample_adaptive_offset_enabled_flag
  if (br.ReadBits(1)) {  // pcm_enabled_flag
    br.ReadBits(4);
    br.ReadBits(4);
    br.ReadUE();
    br.ReadUE();
    br.ReadBits(1);  // pcm_loop_filter_disabled_flag
  }
  const uint32_t num_short_term_ref_pic_sets = br.ReadUE();
  std::vector<uint32_t> num_delta_pocs(num_short_term_ref_pic_sets + 1, 0);
  for (uint32_t i = 0; i < num_short_term_ref_pic_sets; ++i) {
    SkipHevcShortTermRefPicSet(br, i, num_short_term_ref_pic_sets, num_delta_pocs);
  }
  if (br.ReadBits(1)) {  // long_term_ref_pics_present_flag
    const uint32_t num_long_term = br.ReadUE();
    // lt_ref_pic_poc_lsb_sps is exactly log2_max_pic_order_cnt_lsb_minus4 + 4
    // bits wide per H.265 §7.4.3.2.1 — anything else misaligns every bit
    // that follows, so carry the real width instead of guessing.
    const uint32_t bits_for_poc = log2_max_poc_lsb_minus4 + 4;
    for (uint32_t i = 0; i < num_long_term; ++i) {
      br.ReadBits(bits_for_poc);
      br.ReadBits(1);  // used_by_curr_pic_lt_flag
    }
  }
  br.ReadBits(1);  // sps_temporal_mvp_enabled_flag
  br.ReadBits(1);  // strong_intra_smoothing_enabled_flag
  info.vui_present = br.ReadBits(1) != 0;
  if (!info.vui_present) {
    info.sps_parsed = !br.overflow();
    return info;
  }
  if (br.ReadBits(1)) {  // aspect_ratio_info_present_flag
    const uint32_t idc = br.ReadBits(8);
    if (idc == 255) {
      br.ReadBits(16);
      br.ReadBits(16);
    }
  }
  if (br.ReadBits(1)) br.ReadBits(1);  // overscan_info_present / overscan_appropriate
  info.video_signal_type_present = br.ReadBits(1) != 0;
  if (info.video_signal_type_present) {
    info.video_format = static_cast<int>(br.ReadBits(3));
    info.video_full_range = br.ReadBits(1) != 0;
    info.colour_description_present = br.ReadBits(1) != 0;
    if (info.colour_description_present) {
      info.colour_primaries = static_cast<int>(br.ReadBits(8));
      info.transfer_characteristics = static_cast<int>(br.ReadBits(8));
      info.matrix_coefficients = static_cast<int>(br.ReadBits(8));
    }
  }
  info.sps_parsed = !br.overflow();
  return info;
}

// Extract the HEVC VUI color ground truth from an access unit: locate the
// SPS NAL and parse it. Absence of parseable signaling is reported, never
// guessed. H.264 color truth comes from the production H264BitstreamParser
// instead — see RunCodecSuite.
VuiColorInfo ParseHevcStreamColorInfo(const std::vector<uint8_t>& bits) {
  VuiColorInfo info;
  for (const NaluSpan& span : ParseNalus(bits, /*hevc=*/true)) {
    if (span.type != 33) continue;
    info = ParseHevcSpsVui(bits.data() + span.offset, span.size);
    break;
  }
  return info;
}

// ---------------------------------------------------------------------------
// Part 1: ReceivedFrame(capacity) zero-copy reassembly contract.
// ---------------------------------------------------------------------------
void TestReceivedFrameCapacityContract(const std::vector<uint8_t>& reference_bits) {
  std::printf("\n-- Part 1: ReceivedFrame(capacity) reassembly contract --\n");
  const size_t payload_size = reference_bits.size();
  const size_t capacity = payload_size + 4096;  // overprovisioned, as reassembly does

  ReceivedFrame frame(capacity);
  // Logical size starts at zero even though the storage exists.
  CHECK(frame.Size() == 0);
  // The backing allocation covers the requested capacity up front.
  CHECK(frame.Capacity() >= capacity);
  CHECK(frame.MutableBuffer() != nullptr);
  // The readable view addresses the same allocation — one writable payload,
  // allocated once.
  CHECK(frame.Buffer() == frame.MutableBuffer());

  uint8_t* const storage = frame.MutableBuffer();
  // Contiguous direct writes, exactly what a jitter-buffer reassembly loop
  // does: write the payload in three consecutive spans with no intervening
  // copy or allocation.
  const size_t first = payload_size / 3;
  const size_t second = payload_size / 3;
  const size_t third = payload_size - first - second;
  memcpy(storage, reference_bits.data(), first);
  memcpy(storage + first, reference_bits.data() + first, second);
  memcpy(storage + first + second, reference_bits.data() + first + second, third);
  // The writes do not change the logical size.
  CHECK(frame.Size() == 0);
  // Seal: SetSize exposes exactly the written bytes.
  frame.SetSize(payload_size);
  CHECK(frame.Size() == payload_size);
  // No relocation: the visible buffer still addresses the same storage.
  CHECK(frame.Buffer() == storage);
  CHECK(frame.MutableBuffer() == storage);
  // No copy: content is byte-exact what was written.
  CHECK(memcmp(frame.Buffer(), reference_bits.data(), payload_size) == 0);

  // No ownership change: copying the frame shares the backing allocation
  // (copy-on-write), it does not duplicate it.
  ReceivedFrame aliased(frame);
  CHECK(aliased.Buffer() == storage);
  // Writing through the alias must copy-on-write onto fresh storage while
  // the original stays put — proving ownership is shared, not transferred.
  aliased.MutableBuffer()[0] ^= 0xff;
  CHECK(frame.Buffer() == storage);
  CHECK(aliased.Buffer() != storage);
  CHECK(frame.Buffer()[0] == reference_bits[0]);
  std::printf("  capacity=%zu payload=%zu storage=%p stable through writes, "
              "SetSize and copy; COW detaches the alias only\n",
              capacity, payload_size, static_cast<void*>(storage));
}

// CanDecodeInline takes the frame itself, exactly as the reassembly path
// hands it to Decode(). Build the probe frame through the capacity/zero-
// copy contract under test — contiguous direct writes plus SetSize — so
// every classification below also exercises the real caller shape.
bool CanDecodeInlineBits(const MediaCodec& decoder, const std::vector<uint8_t>& bits) {
  if (bits.empty()) return false;  // nothing to classify; never inline-decodable
  ReceivedFrame probe(bits.size());
  memcpy(probe.MutableBuffer(), bits.data(), bits.size());
  probe.SetSize(bits.size());
  return decoder.CanDecodeInline(probe);
}

// ---------------------------------------------------------------------------
// Codec round-trip harness, one instance per codec under test.
// ---------------------------------------------------------------------------
struct CodecHarness {
  explicit CodecHarness(VideoCodecType codec_type) : codec(codec_type) {
    clock = std::make_shared<SystemClock>();
  }

  bool InitEncoder() {
    encoder = std::make_unique<VideoToolboxEncoder>(clock, codec);
    MediaCodecConfig config;
    config.init_width = kWidth;
    config.init_height = kHeight;
    // Flat synthetic content compresses trivially; a generous bitrate keeps
    // quantization noise far below the tolerance band.
    config.init_bitrate = 8'000'000;
    config.average_bitrate = 8'000'000;
    config.max_bitrate = 100'000'000;
    config.max_frame_rate = 60;
    config.key_frame_interval = 3000;
    config.video_content_type = MiniRtcVideoContentType::ScreenContent;
    return encoder->Init(config) == 0;
  }

  VideoCodecType codec;
  std::shared_ptr<SystemClock> clock;
  std::unique_ptr<VideoToolboxEncoder> encoder;
};

void TestNativeRangeSwitch(VideoToolboxDecoder& decoder, VideoCodecType codec,
                           const EncodedOutput& full_key) {
  NativeInput studio_input;
  CodecHarness studio(codec);
  if (!CreateNativeInput(kWidth, kHeight, &studio_input, /*full_range=*/false) ||
      !studio.InitEncoder()) {
    ++failures;
    return;
  }
  const auto key = EncodeOneFrame(studio.encoder.get(), studio_input.descriptor, 0);
  const auto delta = EncodeOneFrame(studio.encoder.get(), studio_input.descriptor, 16'666);
  CHECK(key.fired && key.keyframe && !key.bits.empty());
  CHECK(delta.fired && !delta.keyframe && !delta.bits.empty());
  if (key.bits.empty() || delta.bits.empty()) return;

  const auto verify_studio = [&](const DecodedOutput& picture) {
    CHECK(picture.native_descriptor && picture.width == kWidth && picture.height == kHeight);
    CHECK(picture.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    CHECK(picture.bt709 && !picture.y_plane.empty() && !picture.uv_plane.empty());
    if (picture.width != kWidth || picture.height != kHeight ||
        picture.y_plane.empty() || picture.uv_plane.empty()) return;
    for (int band = 0; band < kBandCount; ++band) {
      const auto sample = SampleBand(picture, band, kHeight / kBandCount);
      CHECK(std::abs(sample.mean_x1000 - kVideoRangeBandValues[band] * 1000) <=
            kMaxInteriorError * 1000);
    }
    const size_t chroma = (3 * kHeight / (4 * kBandCount)) * picture.uv_stride + kWidth / 2;
    CHECK(std::abs(picture.uv_plane[chroma] - kVideoRangeCb) <= kMaxInteriorError);
    CHECK(std::abs(picture.uv_plane[chroma + 1] - kVideoRangeCr) <= kMaxInteriorError);
  };

  {
    VideoToolboxDecoder fresh(studio.clock, /*native_video_output=*/true, codec);
    CHECK(fresh.Init() == 0);
    verify_studio(DecodeOneFrame(&fresh, key.bits.data(), key.bits.size()));
  }
  CHECK(!CanDecodeInlineBits(decoder, key.bits));
  verify_studio(DecodeOneFrame(&decoder, key.bits.data(), key.bits.size()));
  CHECK(CanDecodeInlineBits(decoder, delta.bits));
  verify_studio(DecodeOneFrame(&decoder, delta.bits.data(), delta.bits.size(), /*inline_decode=*/true));

  CHECK(!CanDecodeInlineBits(decoder, full_key.bits));
  const auto full = DecodeOneFrame(&decoder, full_key.bits.data(), full_key.bits.size());
  CHECK(full.native_descriptor && full.width == kWidth && full.height == kHeight);
  CHECK(full.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange);
  CHECK(full.bt709 && !full.y_plane.empty());
  if (full.width == kWidth && full.height == kHeight && !full.y_plane.empty()) {
    CHECK(SampleBand(full, 0, kHeight / kBandCount).mean_x1000 <= 4'000);
    CHECK(SampleBand(full, 3, kHeight / kBandCount).mean_x1000 >= 251'000);
  }
}

void RunCodecSuite(VideoCodecType codec, const NativeInput& input) {
  const bool hevc = codec == VideoCodecType::H265;
  std::printf("\n=== %s suite ===\n", CodecName(codec));

  CodecHarness harness(codec);
  if (!harness.InitEncoder()) {
    std::printf("FAIL: encoder init failed for %s\n", CodecName(codec));
    ++failures;
    return;
  }

  // Encode keyframe + one P-frame of the same static content. Screen
  // content uses demand-driven keyframes; the first frame of a session is
  // forced IDR.
  const EncodedOutput key_output =
      EncodeOneFrame(harness.encoder.get(), input.descriptor, 0);
  const EncodedOutput p_output =
      EncodeOneFrame(harness.encoder.get(), input.descriptor, 16'666);
  CHECK(key_output.fired && !key_output.bits.empty());
  CHECK(p_output.fired && !p_output.bits.empty());
  CHECK(key_output.keyframe);
  PrintAccessUnitShape("keyframe AU", key_output.bits, hevc);
  PrintAccessUnitShape("P-frame AU", p_output.bits, hevc);
  if (key_output.bits.empty() || p_output.bits.empty()) return;

  // -- Part 2: full-range BT.709 native round trip --------------------------
  std::printf("\n-- Part 2: native 420f BT.709 round trip (%s) --\n", CodecName(codec));

  // Bitstream ground truth BEFORE any decode: what did the encoder actually
  // signal? The production encoder tags CPU-created input BT.601 and
  // VideoToolbox may drop input color attachments entirely, so the SPS/VUI
  // is the only trustworthy evidence. H.264 uses the production
  // H264BitstreamParser; HEVC uses the test-local VUI parser validated
  // bit-exactly against hardware-emitted SPS bytes.
  bool bitstream_full_range = false;
  bool bitstream_bt709 = false;
  if (!hevc) {
    H264BitstreamParser color_parser;
    color_parser.ParseColorInfo(key_output.bits.data(), key_output.bits.size());
    const SdrColor sps_color = color_parser.Color();
    bitstream_full_range = sps_color.full_range;
    bitstream_bt709 = sps_color.bt709;
    std::printf("  bitstream VUI (H264BitstreamParser): full_range=%d bt709=%d\n",
                sps_color.full_range ? 1 : 0, sps_color.bt709 ? 1 : 0);
  } else {
    const VuiColorInfo vui = ParseHevcStreamColorInfo(key_output.bits);
    bitstream_full_range = vui.video_full_range;
    bitstream_bt709 = vui.matrix_coefficients == 1;
    std::printf(
        "  bitstream VUI (test-local HEVC parse): parsed=%d vui=%d signal=%d "
        "format=%d full_range=%d colour_desc=%d primaries=%d transfer=%d matrix=%d\n",
        vui.sps_parsed ? 1 : 0, vui.vui_present ? 1 : 0,
        vui.video_signal_type_present ? 1 : 0, vui.video_format,
        vui.video_full_range ? 1 : 0, vui.colour_description_present ? 1 : 0,
        vui.colour_primaries, vui.transfer_characteristics,
        vui.matrix_coefficients);
    CHECK(vui.sps_parsed);
  }
  // The full-range BT.709 input must survive into the bitstream signaling:
  // an encoder that silently drops the attachment produces a stream every
  // downstream consumer misrenders. Printed as ground truth either way;
  // the decoded-output matrix assertion below is conditional on what the
  // bitstream actually signaled.
  CHECK(bitstream_full_range);
  CHECK(bitstream_bt709);
  if (!bitstream_full_range || !bitstream_bt709) {
    std::printf(
        "  NOTE: encoder did not signal full-range BT.709 in the bitstream "
        "(full_range=%d bt709=%d) — input-attachment propagation gap; "
        "decode-side assertions below use pixel values as the behavioral "
        "evidence.\n",
        bitstream_full_range ? 1 : 0, bitstream_bt709 ? 1 : 0);
  }

  VideoToolboxDecoder decoder(harness.clock, /*native_video_output=*/true, codec);
  decoder.Init();

  const DecodedOutput key_decoded =
      DecodeOneFrame(&decoder, key_output.bits.data(), key_output.bits.size());
  const DecodedOutput p_decoded =
      DecodeOneFrame(&decoder, p_output.bits.data(), p_output.bits.size());
  CHECK(key_decoded.fired);
  CHECK(p_decoded.fired);
  CHECK(key_decoded.native_descriptor);
  CHECK(p_decoded.native_descriptor);
  if (!key_decoded.native_descriptor || key_decoded.y_plane.empty()) {
    std::printf("FAIL: no decodable native output; skipping pixel assertions\n");
    ++failures;
    return;
  }

  // The native output MUST be full-range 420f: the decoder requests
  // exactly that for native output in this pipeline. Anything else —
  // including the video-range 420v variant — is a production bug in the
  // decode output format negotiation, never something to accommodate.
  const bool full_range_420f =
      key_decoded.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
  CHECK(full_range_420f);
  char fourcc[5];
  PrintFourcc(key_decoded.pixel_format, fourcc);
  std::printf("  output format='%s' (%s range) matrix=%s size=%dx%d stride_y=%zu\n",
              fourcc,
              key_decoded.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
                  ? "full"
                  : "video",
              key_decoded.bt709 ? "ITU_R_709_2" : "NOT-709",
              key_decoded.width, key_decoded.height, key_decoded.y_stride);
  if (bitstream_bt709) {
    // The bitstream carried the matrix; a correct decode pipeline surfaces
    // it on the output buffer attachment.
    CHECK(key_decoded.had_matrix_attachment);
    CHECK(key_decoded.bt709);
  } else {
    std::printf(
        "  NOTE: bitstream carried no BT.709 signal; output attachment "
        "present=%d bt709=%d (informational — the encoder propagation gap "
        "above is the root cause)\n",
        key_decoded.had_matrix_attachment ? 1 : 0, key_decoded.bt709 ? 1 : 0);
  }

  // Analyze the P-frame — the steady-state shape — falling back to the
  // keyframe if the P somehow produced no usable copy.
  const DecodedOutput& analysis =
      p_decoded.native_descriptor && !p_decoded.y_plane.empty() ? p_decoded : key_decoded;
  const int band_height = kHeight / kBandCount;
  BandStats stats[kBandCount];
  for (int band = 0; band < kBandCount; ++band) {
    stats[band] = SampleBand(analysis, band, band_height);
    std::printf("  band Y=%3d: mean=%8.3f min=%3d max=%3d spread=%d samples=%d\n",
                kBandValues[band], stats[band].mean_x1000 / 1000.0,
                stats[band].min_value, stats[band].max_value,
                stats[band].max_value - stats[band].min_value,
                stats[band].samples);
  }
  // Flat interiors: tight spread within each band.
  for (int band = 0; band < kBandCount; ++band) {
    CHECK(stats[band].samples > 0);
    CHECK(stats[band].max_value - stats[band].min_value <= kMaxSpread);
  }
  // Order must be preserved: the levels are monotonically increasing.
  for (int band = 1; band < kBandCount; ++band) {
    CHECK(stats[band].mean_x1000 > stats[band - 1].mean_x1000);
  }

  // Interior bands (input 2 and 253) must land within tight lossy error of
  // their input level — they are far from any clip point, so a large error
  // would mean the pipeline rescaled the range.
  const double mean[4] = {stats[0].mean_x1000 / 1000.0, stats[1].mean_x1000 / 1000.0,
                          stats[2].mean_x1000 / 1000.0, stats[3].mean_x1000 / 1000.0};
  CHECK(std::abs(mean[1] - 2.0) <= kMaxInteriorError);
  CHECK(std::abs(mean[2] - 253.0) <= kMaxInteriorError);

  // The extremes beyond [16,235] must survive. A clipping pipeline maps 0
  // and 2 both to 16, and 253/255 both to 235: the within-pair step
  // collapses to ~0 and the outer means land on the clip rails. The
  // truthful pipeline keeps the pairs distinct (input step 2, tight lossy
  // tolerance [1,4]) and keeps the extremes outside the video window.
  const double dark_step = mean[1] - mean[0];
  const double bright_step = mean[3] - mean[2];
  std::printf("  dark: mean0=%.3f mean1=%.3f step=%.3f | "
              "bright: mean2=%.3f mean3=%.3f step=%.3f\n",
              mean[0], mean[1], dark_step, mean[2], mean[3], bright_step);
  CHECK(dark_step >= 1.0 && dark_step <= 4.0);
  CHECK(bright_step >= 1.0 && bright_step <= 4.0);
  CHECK(mean[0] <= 16.0 - kMinExtremeMargin);   // clipping would sit at ~16
  CHECK(mean[3] >= 235.0 + kMinExtremeMargin);  // clipping would sit at ~235

  // Neutral chroma: interior samples must stay within a tight window of
  // 128 — a matrix mishandling would shift neutral chroma off center.
  int chroma_min = 255, chroma_max = 0;
  const int uv_height = analysis.height / 2;
  const int uv_inset = analysis.width / 8;
  for (int row = uv_height / 4; row < (3 * uv_height) / 4; ++row) {
    for (int x = uv_inset; x + 1 < analysis.width - uv_inset; x += 2) {
      const int cb = analysis.uv_plane[static_cast<size_t>(row) * analysis.uv_stride + x];
      const int cr = analysis.uv_plane[static_cast<size_t>(row) * analysis.uv_stride + x + 1];
      chroma_min = std::min(chroma_min, std::min(cb, cr));
      chroma_max = std::max(chroma_max, std::max(cb, cr));
    }
  }
  std::printf("  chroma interior min=%d max=%d (neutral input 128)\n",
              chroma_min, chroma_max);
  CHECK(chroma_min >= 128 - kMaxChromaDeviation);
  CHECK(chroma_max <= 128 + kMaxChromaDeviation);

  // -- Part 3: CanDecodeInline classification -------------------------------
  std::printf("\n-- Part 3: CanDecodeInline classification (%s) --\n", CodecName(codec));

  // (a) Fresh decoder: no session, no cached parameter sets — nothing may
  // decode inline, not even a self-contained IDR, because the first frame
  // always pays session construction.
  {
    VideoToolboxDecoder fresh(harness.clock, true, codec);
    fresh.Init();
    CHECK(CanDecodeInlineBits(fresh, key_output.bits) == false);
    CHECK(CanDecodeInlineBits(fresh, p_output.bits) == false);
    const auto stripped =
        StripParameterSets(key_output.bits, ParseNalus(key_output.bits, hevc), hevc);
    if (!stripped.empty()) {
      CHECK(CanDecodeInlineBits(fresh, stripped) == false);
    }
    std::printf("  fresh decoder: IDR/P/stripped-IDR all false (as expected)\n");
  }

  // (b) Initialized session, steady state: the warm decoder built its
  // session and cached the parameter sets while decoding the keyframe in
  // part 2. A following same-parameter P-frame carries no configuration
  // change and needs no recovery, so it is inline-decodable.
  CHECK(CanDecodeInlineBits(decoder, p_output.bits) == true);
  std::printf("  warm decoder steady P: true\n");

  // Reference-only deltas still update the codec's reference pictures.
  // The callback (which owns the real reservation) must be released even
  // if the requested CVImageBuffer is suppressed.
  {
    VideoToolboxDecoder late(harness.clock, true, codec);
    late.Init();
    CHECK(DecodeOneFrame(&late, key_output.bits.data(), key_output.bits.size()).fired);
    auto stale = std::make_unique<ReceivedFrame>(p_output.bits.data(), p_output.bits.size());
    stale->SetSkipPresentation(true);
    auto count = std::make_shared<std::atomic<int>>(0);
    auto lease = std::make_shared<int>(1);
    std::weak_ptr<int> held = lease;
    CHECK(late.Decode(std::move(stale), [count, lease](const DecodedFrame*) {
      count->fetch_add(1);
    }) == 0);
    lease.reset();
    const auto following = EncodeOneFrame(harness.encoder.get(), input.descriptor, 25'000);
    CHECK(following.fired && !following.bits.empty() && !following.keyframe);
    CHECK(DecodeOneFrame(&late, following.bits.data(), following.bits.size()).fired);
    CHECK(count->load() == 0);
    CHECK(held.expired());
  }

  // (c) Same-parameter IDR: force a fresh IDR from the same encoder
  // session — bit-identical parameter sets, keyframe access unit. No
  // format change and no recovery, so inline-decodable.
  harness.encoder->ForceIdr();
  const EncodedOutput idr_output =
      EncodeOneFrame(harness.encoder.get(), input.descriptor, 33'332);
  CHECK(idr_output.fired && !idr_output.bits.empty());
  CHECK(idr_output.keyframe);
  // Diagnostic ground truth: the decoder cached the first keyframe's
  // parameter sets. This classification is only meaningful if the fresh
  // IDR re-emits byte-identical sets — print the comparison so a failure
  // here is attributable.
  const auto first_sets =
      ParameterSetBytes(key_output.bits, ParseNalus(key_output.bits, hevc), hevc);
  const auto idr_nalus = ParseNalus(idr_output.bits, hevc);
  const auto idr_sets = ParameterSetBytes(idr_output.bits, idr_nalus, hevc);
  std::printf("  parameter sets: first keyframe %zu bytes, forced IDR %zu bytes, "
              "byte-identical=%s\n",
              first_sets.size(), idr_sets.size(),
              first_sets == idr_sets ? "yes" : "NO");
  CHECK(!idr_sets.empty());
  CHECK(first_sets == idr_sets);
  const auto mixed_idr = WithMixedStartCodes(idr_output.bits, idr_nalus);
  const bool same_params_idr = CanDecodeInlineBits(decoder, mixed_idr);
  CHECK(same_params_idr == true);
  std::printf("  warm decoder same-params IDR: %s (expected true)\n",
              same_params_idr ? "true" : "FALSE");
  const auto mixed_picture = DecodeOneFrame(&decoder, mixed_idr.data(),
                                            mixed_idr.size(), /*inline_decode=*/true);
  CHECK(mixed_picture.native_descriptor && mixed_picture.width == kWidth &&
        mixed_picture.height == kHeight && mixed_picture.pixel_format == key_decoded.pixel_format);
  CHECK(mixed_picture.captured_us == kDecodeCaptureUs &&
        mixed_picture.received_us == kDecodeReceiveUs);
  CHECK(!mixed_picture.y_plane.empty());
  if (!mixed_picture.y_plane.empty() && mixed_picture.height == kHeight) {
    CHECK(SampleBand(mixed_picture, 3, band_height).mean_x1000 -
          SampleBand(mixed_picture, 0, band_height).mean_x1000 > 240'000);
  }

  // (d) Changed parameter sets: mutate SPS/PPS bytes inside the IDR access
  // unit. Raw-byte comparison against the cached sets flags the change,
  // which forces a format-description rebuild — never inline-decodable.
  const auto mutated = MutateParameterSets(idr_output.bits, idr_nalus, hevc);
  CHECK(!mutated.empty());
  // The mutation must actually differ from the emitted bytes, otherwise
  // this step proves nothing.
  CHECK(mutated != idr_output.bits);
  const bool changed_params = CanDecodeInlineBits(decoder, mutated);
  CHECK(changed_params == false);
  std::printf("  warm decoder changed-SPS/PPS IDR: %s (expected false)\n",
              changed_params ? "TRUE" : "false");

  // (e) Recovery: RecoverAtKeyFrame() marks the session dirty; even a
  // bit-exact same-parameter IDR must route through session recreation,
  // which is never inline-decodable.
  decoder.RecoverAtKeyFrame();
  const bool recovering = CanDecodeInlineBits(decoder, idr_output.bits);
  CHECK(recovering == false);
  std::printf("  recovery-path same-params IDR: %s (expected false)\n",
              recovering ? "TRUE" : "false");

  // -- Part 4: false-classified frames still decode through the queue -----
  std::printf("\n-- Part 4: queued decode of false-classified frames (%s) --\n",
              CodecName(codec));
  // The recovery above left the decoder needing a keyframe. Submitting the
  // same-parameter IDR through the ordinary asynchronous Decode() path must
  // recreate the session and produce output — CanDecodeInline=false never
  // means undecodable, only "must take the slow path".
  const DecodedOutput recovered =
      DecodeOneFrame(&decoder, mixed_idr.data(), mixed_idr.size());
  CHECK(recovered.fired);
  CHECK(recovered.native_descriptor);
  CHECK(!recovered.y_plane.empty());
  if (recovered.native_descriptor && !recovered.y_plane.empty()) {
    const BandStats recovered_dark = SampleBand(recovered, 0, band_height);
    std::printf("  post-recovery decode produced output; dark band mean=%.3f\n",
                recovered_dark.mean_x1000 / 1000.0);
  }

  TestNativeRangeSwitch(decoder, codec, key_output);

  // A live encoder can replace parameter sets on overload, then change size
  // while the same receiver keeps displaying the stream.
  harness.encoder->NotifyEncoderOverload();
  harness.encoder->ForceIdr();
  auto verify_picture = [&](const MiniRtcNativeVideoFrame& frame, int64_t pts) {
    const auto encoded = EncodeOneFrame(harness.encoder.get(), frame, pts);
    CHECK(encoded.fired && !encoded.bits.empty());
    if (encoded.bits.empty()) return;
    const auto picture = DecodeOneFrame(&decoder, encoded.bits.data(), encoded.bits.size());
    CHECK(picture.native_descriptor && picture.width == frame.width && picture.height == frame.height);
    CHECK(picture.pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange);
    CHECK(picture.bt709 && !picture.y_plane.empty());
    if (!picture.y_plane.empty() && picture.height == frame.height) {
      const int rows = picture.height / kBandCount;
      CHECK(SampleBand(picture, 3, rows).mean_x1000 - SampleBand(picture, 0, rows).mean_x1000 > 240'000);
    }
  };
  verify_picture(input.descriptor, 50'000);
  verify_picture(input.descriptor, 66'666);
  NativeInput portrait;
  if (CreateNativeInput(kHeight, kWidth, &portrait)) {
    verify_picture(portrait.descriptor, 83'333);
  } else {
    ++failures;
  }
}

}  // namespace

int main(int argc, char** argv) {
  int result = 0;
  @autoreleasepool {
  std::printf("=== Inline decode + zero-copy reassembly test ===\n");

  // Codec selection: both by default, or exactly one named by argv[1].
  bool run_h264 = true;
  bool run_hevc = true;
  if (argc > 1) {
    if (strcmp(argv[1], "h264") == 0) {
      run_hevc = false;
    } else if (strcmp(argv[1], "h265") == 0) {
      run_h264 = false;
    }
  }

  NativeInput input;
  if (!CreateNativeInput(kWidth, kHeight, &input)) {
    std::printf("FATAL: cannot create native test input\n");
    return 1;
  }

  // Sanity-check the input attachment before involving the codecs.
  if (CFTypeRef matrix = CVBufferCopyAttachment(
          input.pixel_buffer, kCVImageBufferYCbCrMatrixKey, nullptr)) {
    const bool input_709 = CFEqual(matrix, kCVImageBufferYCbCrMatrix_ITU_R_709_2);
    CHECK(input_709);
    CFRelease(matrix);
    std::printf("input: %dx%d 420f BT.709 bands Y={0,2,253,255} matrix attached=%s\n",
                kWidth, kHeight, input_709 ? "yes" : "NO");
  } else {
    std::printf("FAIL: input matrix attachment missing\n");
    ++failures;
  }

  // Part 1 uses a real encoded keyframe bitstream as the reference payload:
  // reassembly traffic is exactly these bytes. Encode one throwaway frame
  // with a temporary H.264 encoder; the contract itself is codec-agnostic.
  {
    auto clock = std::make_shared<SystemClock>();
    VideoToolboxEncoder reference_encoder(clock, VideoCodecType::H264);
    MediaCodecConfig config;
    config.init_width = kWidth;
    config.init_height = kHeight;
    config.init_bitrate = 8'000'000;
    config.average_bitrate = 8'000'000;
    config.max_bitrate = 100'000'000;
    config.max_frame_rate = 60;
    config.video_content_type = MiniRtcVideoContentType::ScreenContent;
    if (reference_encoder.Init(config) == 0) {
      const EncodedOutput reference =
          EncodeOneFrame(&reference_encoder, input.descriptor, 0);
      if (!reference.bits.empty()) {
        TestReceivedFrameCapacityContract(reference.bits);
      } else {
        std::printf("FAIL: reference encode produced no output\n");
        ++failures;
      }
    } else {
      std::printf("FAIL: reference encoder init failed\n");
      ++failures;
    }
  }

  if (run_h264) RunCodecSuite(VideoCodecType::H264, input);
  if (run_hevc) {
    if (VideoToolboxEncoder::IsHardwareHevcSupported()) {
      RunCodecSuite(VideoCodecType::H265, input);
    } else {
      std::printf("\n(note: hardware HEVC unsupported on this machine; "
                  "H.265 suite skipped)\n");
    }
  }

  if (failures == 0) {
    std::printf("\nALL TESTS PASSED\n");
    result = 0;
  } else {
    std::printf("\n%d FAILURES\n", failures);
    result = 1;
  }
  }  // @autoreleasepool
  return result;
}
