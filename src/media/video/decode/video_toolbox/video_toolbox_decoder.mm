#include "video_toolbox_decoder.h"

#include "hevc_sps_chroma.h"
#include "inlined_vector.h"
#include <CoreMedia/CoreMedia.h>
#include <TargetConditionals.h>
#include <VideoToolbox/VideoToolbox.h>
#include <arpa/inet.h>
#include <algorithm>
#include <atomic>
#include <array>
#include <climits>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include "minirtc.h"
#include "native_video_frame.h"
#include "sdr_color.h"

// #define SAVE_DECODED_NV12_STREAM
// #define SAVE_RECEIVED_H264_STREAM

namespace minirtc {
namespace {

SdrColor PixelColor(CVPixelBufferRef buffer) {
  CFTypeRef matrix = CVBufferCopyAttachment(buffer, kCVImageBufferYCbCrMatrixKey, nullptr);
  const bool bt709 = matrix && CFEqual(matrix, kCVImageBufferYCbCrMatrix_ITU_R_709_2);
  if (matrix) CFRelease(matrix);
  return {CVPixelBufferGetPixelFormatType(buffer) == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange,
          bt709};
}

void RetainPixelBufferOwner(void* owner) {
  if (owner) {
    CVPixelBufferRetain(static_cast<CVPixelBufferRef>(owner));
  }
}

void ReleasePixelBufferOwner(void* owner) {
  if (owner) {
    CVPixelBufferRelease(static_cast<CVPixelBufferRef>(owner));
  }
}

int CopyPixelBufferToNv12(void* owner, uint8_t* destination,
                          size_t destination_size) {
  auto pixel_buffer = static_cast<CVPixelBufferRef>(owner);
  const OSType pixel_format =
      pixel_buffer ? CVPixelBufferGetPixelFormatType(pixel_buffer) : 0;
  if (!pixel_buffer || !destination ||
      !CVPixelBufferIsPlanar(pixel_buffer) ||
      CVPixelBufferGetPlaneCount(pixel_buffer) < 2 ||
      (pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange &&
       pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)) {
    return -1;
  }
  const size_t width = CVPixelBufferGetWidth(pixel_buffer);
  const size_t height = CVPixelBufferGetHeight(pixel_buffer);
  size_t required_size;
  if (width > INT_MAX || height > INT_MAX ||
      !GetNv12FrameSize(width, height, &required_size) || destination_size < required_size ||
      CVPixelBufferLockBaseAddress(pixel_buffer,
                                   kCVPixelBufferLock_ReadOnly) !=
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
  if (!y_plane || !uv_plane || y_stride < width || uv_stride < width) {
    result = -1;
  } else {
    for (size_t row = 0; row < height; ++row) {
      memcpy(destination + row * width, y_plane + row * y_stride, width);
    }
    uint8_t* uv_destination = destination + width * height;
    for (size_t row = 0; row < height / 2U; ++row) {
      memcpy(uv_destination + row * width, uv_plane + row * uv_stride, width);
    }
  }
  CVPixelBufferUnlockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly);
  if (result == 0) PixelColor(pixel_buffer).Normalize(destination, width, height);
  return result;
}

struct NaluUnit {
  const uint8_t* data;
  size_t size;
  bool Matches(const std::vector<uint8_t>& bytes) const {
    return bytes.size() == size && std::memcmp(data, bytes.data(), size) == 0;
  }
};

// Visit spans in place. Both the readiness probe and submission recognize the
// same Annex-B access units; neither allocates or copies a list of NALs.
template <class Visitor>
bool VisitNalUnits(const ReceivedFrame& frame, bool hevc, Visitor visit) {
  const uint8_t* buffer = frame.Buffer();
  const size_t size = frame.Size();
  if (!buffer || !size) return false;
  auto emit = [&](size_t begin, size_t end) {
    const NaluUnit nal{buffer + begin, end - begin};
    if (nal.size > UINT32_MAX ||
        (hevc && (nal.size < 2 || (nal.data[0] & 0x80) || !(nal.data[1] & 7))))
      return false;
    return visit(nal, hevc ? (nal.data[0] >> 1) & 63 : nal.data[0] & 31);
  };
  size_t payload = size;
  for (size_t i = 0; i + 2 < size;) {
    if (buffer[i] || buffer[i + 1]) {
      ++i;
      continue;
    }
    size_t prefix = 0;
    if (buffer[i + 2] == 1) {
      prefix = 3;
    } else if (buffer[i + 2] == 0 && i + 3 < size && buffer[i + 3] == 1) {
      prefix = 4;
    } else {
      ++i;
      continue;
    }
    if (i > payload && !emit(payload, i)) return false;
    i += prefix;
    payload = i;
  }
  return payload == size || emit(payload, size);
}

enum { kVps, kSps, kPps, kNotParameterSet };

int ParameterSetIndex(bool hevc, unsigned type) {
  if (hevc && type == 32) return kVps;
  if (type == (hevc ? 33 : 7)) return kSps;
  if (type == (hevc ? 34 : 8)) return kPps;
  return kNotParameterSet;
}

bool IsPicture(bool hevc, unsigned type) {
  return hevc ? type <= 31 : (type >= 1 && type <= 5);
}

bool IsH264EightBit420(const std::vector<uint8_t>& sps) {
  if (sps.size() < 4) return false;
  switch (sps[1]) {  // profile_idc, following the one-byte NAL header.
    case 66:  // Baseline
    case 77:  // Main
    case 88:  // Extended
      return true;  // These profiles imply 8-bit 4:2:0.
    // High, scalable, multiview, and depth profiles specify the fields.
    case 44:
    case 83:
    case 86:
    case 100:
    case 110:
    case 118:
    case 122:
    case 128:
    case 134:
    case 138:
    case 139:
    case 244:
      break;
    default:
      return false;
  }
  const auto rbsp = hevc_sps_detail::UnescapeRbsp(sps.data() + 1, sps.size() - 1);
  hevc_sps_detail::BitReader reader(rbsp.data(), rbsp.size());
  reader.ReadBits(24);  // profile, constraints, level
  reader.ReadUE();     // seq_parameter_set_id
  return reader.ReadUE() == 1 &&  // chroma_format_idc
         reader.ReadUE() == 0 &&  // bit_depth_luma_minus8
         reader.ReadUE() == 0 &&  // bit_depth_chroma_minus8
         !reader.overflow();
}

}  // namespace

class VideoToolboxDecoder::Impl {
 public:
  Impl(std::shared_ptr<SystemClock> clock, bool native_video_output, VideoCodecType codec);
  ~Impl();

  void RecoverAtKeyFrame() { session_needs_recovery_.store(true); }
  int Init();
  bool CanDecodeInline(const ReceivedFrame& frame) const;
  std::optional<int> TryDecodeInline(const ReceivedFrame& frame,
                                     std::function<void(const DecodedFrame*)>& on_decoded);
  int Decode(std::unique_ptr<ReceivedFrame> frame,
             std::function<void(const DecodedFrame*)> on_decoded_cb);
  std::string GetDecoderName() const;

 private:
  bool SessionReady() const {
    return decompression_session_ && !format_pending_ && !session_needs_recovery_.load();
  }
  std::optional<int> DecodeLocked(const ReceivedFrame& frame,
                                  std::function<void(const DecodedFrame*)>& on_decoded,
                                  bool inline_only);
  bool ConfigureAtKeyFrame();
  static void DecodeCallback(void* decompression_output_ref_con, void* source_frame_ref_con,
                             OSStatus status, VTDecodeInfoFlags info_flags,
                             CVImageBufferRef image_buffer, CMTime pts, CMTime duration);

 private:
  std::shared_ptr<SystemClock> clock_;
  const bool native_video_output_;
  const bool hevc_;
  std::atomic<uint64_t> submitted_frame_count_{0};
  std::atomic<uint64_t> decoded_frame_count_{0};
  std::atomic<bool> session_needs_recovery_{false};
  struct FrameTimestamps {
    int64_t captured_us;
    int64_t received_us;
    int64_t decode_start_us;
    std::function<void(const DecodedFrame*)> on_decoded;
    bool reference_only = false;
  };
  static constexpr size_t kTimestampSlotCount = 64;
  static constexpr uintptr_t kTimestampSlotMask = kTimestampSlotCount - 1;
  static constexpr unsigned kTimestampSlotBits = 6;
  struct TimestampSlot {
    uintptr_t token = 0;
    bool in_use = false;
    FrameTimestamps value;
  };
  std::mutex timestamps_mutex_;
  std::array<TimestampSlot, kTimestampSlotCount> timestamp_slots_{};
  std::unordered_map<uintptr_t, FrameTimestamps> pending_timestamps_overflow_;
  size_t next_timestamp_slot_ = 0;
  uintptr_t next_frame_gen_ = 1;

  // Session, format and parameter sets form one generation. RTP never waits
  // on this mutex: only the decode worker may drain or create a session.
  mutable std::mutex submission_mutex_;
  VTDecompressionSessionRef decompression_session_;
  CMVideoFormatDescriptionRef format_desc_;
  bool format_pending_ = false;  // Parameter sets may arrive before the picture.
  int32_t output_pixel_format_ = 0;
  bool chroma_mode_logged_ = false;
  std::array<std::vector<uint8_t>, 3> parameter_sets_;

  FILE* file_nv12_ = nullptr;
  FILE* file_h264_ = nullptr;
  std::string h264_file_name_;
  std::string nv12_file_name_;
};

VideoToolboxDecoder::Impl::Impl(std::shared_ptr<SystemClock> clock,
                               bool native_video_output, VideoCodecType codec)
    : clock_(std::move(clock)),
      native_video_output_(native_video_output),
      hevc_(codec == VideoCodecType::H265),
      decompression_session_(nullptr),
      format_desc_(nullptr) {}

VideoToolboxDecoder::Impl::~Impl() {
  if (decompression_session_) {
    VTDecompressionSessionWaitForAsynchronousFrames(decompression_session_);
    VTDecompressionSessionInvalidate(decompression_session_);
    CFRelease(decompression_session_);
  }
  if (format_desc_) {
    CFRelease(format_desc_);
  }

#ifdef SAVE_DECODED_NV12_STREAM
  if (file_nv12_) {
    fflush(file_nv12_);
    file_nv12_ = nullptr;
  }
#endif

#ifdef SAVE_RECEIVED_H264_STREAM
  if (file_h264_) {
    fflush(file_h264_);
    file_h264_ = nullptr;
  }
#endif
}

int VideoToolboxDecoder::Impl::Init() {
#if defined(SAVE_DECODED_NV12_STREAM) || defined(SAVE_RECEIVED_H264_STREAM)
#if defined(MINIRTC_IOS)
  std::string log_dir = std::string(getenv("TMPDIR")) + "/CrossDesk/";
#else
  std::string log_dir = std::string(getenv("HOME")) + "/Library/Logs/CrossDesk/";
  // Create directory if not exists
  std::string mkdir_cmd = "mkdir -p " + log_dir;
  system(mkdir_cmd.c_str());
#endif
#endif

#ifdef SAVE_DECODED_NV12_STREAM
  nv12_file_name_ =
      log_dir + "decoded_nv12_stream_" + std::to_string(reinterpret_cast<uintptr_t>(this)) + ".yuv";
  file_nv12_ = fopen(nv12_file_name_.c_str(), "w+b");
  if (!file_nv12_) {
    LOG_WARN("Fail to open {}", nv12_file_name_.c_str());
  }
#endif

#ifdef SAVE_RECEIVED_H264_STREAM
  if (!hevc_) {
    h264_file_name_ =
        log_dir + "received_h264_stream_" + std::to_string(reinterpret_cast<uintptr_t>(this)) + ".h264";
    file_h264_ = fopen(h264_file_name_.c_str(), "w+b");
    if (!file_h264_) {
      LOG_WARN("Fail to open {}", h264_file_name_.c_str());
    }
  }
#endif
  return 0;
}

bool VideoToolboxDecoder::Impl::CanDecodeInline(const ReceivedFrame& frame) const {
  std::unique_lock lock(submission_mutex_, std::try_to_lock);
  if (!lock || !SessionReady()) return false;
  bool picture = false;
  return VisitNalUnits(frame, hevc_, [&](NaluUnit nal, unsigned type) {
    picture |= IsPicture(hevc_, type);
    const int set = ParameterSetIndex(hevc_, type);
    return set == kNotParameterSet || nal.Matches(parameter_sets_[set]);
  }) && picture;
}

std::optional<int> VideoToolboxDecoder::Impl::TryDecodeInline(
    const ReceivedFrame& frame, std::function<void(const DecodedFrame*)>& on_decoded) {
  std::unique_lock lock(submission_mutex_, std::try_to_lock);
  if (!lock || !SessionReady()) return std::nullopt;
  return DecodeLocked(frame, on_decoded, true);
}

int VideoToolboxDecoder::Impl::Decode(
    std::unique_ptr<ReceivedFrame> received_frame,
    std::function<void(const DecodedFrame*)> on_receive_decoded_frame) {
  if (!received_frame) {
    LOG_ERROR("Received frame is null");
    return -1;
  }

  std::lock_guard lock(submission_mutex_);
  return *DecodeLocked(*received_frame, on_receive_decoded_frame, false);
}

std::optional<int> VideoToolboxDecoder::Impl::DecodeLocked(
    const ReceivedFrame& frame, std::function<void(const DecodedFrame*)>& on_decoded,
    bool inline_only) {
  bool is_keyframe = false;
  bool has_picture = false;
  bool parameters_changed = false;
  InlinedVector<NaluUnit, 8> slices;
  size_t sample_size = 0;
  const bool valid = VisitNalUnits(frame, hevc_, [&](NaluUnit nalu, unsigned type) {
    const int set = ParameterSetIndex(hevc_, type);
    if (set != kNotParameterSet) {
      if (!nalu.Matches(parameter_sets_[set])) {
        parameters_changed = true;
        if (inline_only) return false;  // Let the worker install the new sets.
        parameter_sets_[set].assign(nalu.data, nalu.data + nalu.size);
        format_pending_ = true;
      }
      return true;
    }

    // HEVC random access pictures include BLA, IDR and CRA.
    is_keyframe |= hevc_ ? (type >= 16 && type <= 21) : type == 5;
    has_picture |= IsPicture(hevc_, type);
    slices.push_back(nalu);
    sample_size += sizeof(uint32_t) + nalu.size;
    return true;
  });
  if (inline_only && (parameters_changed || !SessionReady())) return std::nullopt;
  if (!valid || !has_picture) return -1;

#ifdef SAVE_RECEIVED_H264_STREAM
  if (file_h264_) fwrite(frame.Buffer(), 1, frame.Size(), file_h264_);
#endif

  if (!inline_only && !SessionReady()) {
    // A replacement session cannot use pictures referenced by the old one.
    if (!is_keyframe || (hevc_ && parameter_sets_[kVps].empty()) ||
        parameter_sets_[kSps].empty() || parameter_sets_[kPps].empty()) {
      return -1;
    }
    if (!ConfigureAtKeyFrame()) return -1;
  }

  CMBlockBufferRef block_buffer = nullptr;
  OSStatus status = CMBlockBufferCreateWithMemoryBlock(
      kCFAllocatorDefault, nullptr, sample_size, kCFAllocatorDefault,
      nullptr, 0, sample_size, 0, &block_buffer);
  if (status != kCMBlockBufferNoErr) {
    LOG_ERROR("Failed to create block buffer, status: {}", status);
    return -1;
  }
  status = CMBlockBufferAssureBlockMemory(block_buffer);
  if (status != kCMBlockBufferNoErr) {
    LOG_ERROR("Failed to assure block buffer memory, status: {}", status);
    CFRelease(block_buffer);
    return -1;
  }
  uint8_t* block_data = nullptr;
  size_t block_capacity = 0;
  status = CMBlockBufferGetDataPointer(block_buffer, 0, nullptr,
                                       &block_capacity,
                                       reinterpret_cast<char**>(&block_data));
  if (status != kCMBlockBufferNoErr || !block_data ||
      block_capacity < sample_size) {
    LOG_ERROR("Failed to get block buffer data pointer, status: {}", status);
    CFRelease(block_buffer);
    return -1;
  }
  // Single-pass write: 4-byte big-endian length + NALU payload, straight
  // into the destination CMBlockBuffer. One pass over the payload bytes
  // total — the received frame is never copied into an intermediate
  // vector first.
  uint8_t* write = block_data;
  for (size_t i = 0; i < slices.size(); ++i) {
    const auto& slice = slices[i];
    const uint32_t length = htonl(static_cast<uint32_t>(slice.size));
    memcpy(write, &length, sizeof(length));
    write += sizeof(length);
    memcpy(write, slice.data, slice.size);
    write += slice.size;
  }

  CMSampleBufferRef sample_buffer = nullptr;
  CMSampleTimingInfo timing = {};
  timing.duration = kCMTimeInvalid;
  timing.presentationTimeStamp = CMTimeMake(frame.ReceivedTimestamp(), 1'000'000);
  timing.decodeTimeStamp = kCMTimeInvalid;
  // A compressed video access unit is one sample. Supplying zero sample-size
  // entries creates a formally valid CMSampleBuffer whose sample size can be
  // reported as zero, which VideoToolbox accepts without producing output.
  status = CMSampleBufferCreateReady(nullptr, block_buffer, format_desc_, 1, 1,
                                     &timing, 1, &sample_size, &sample_buffer);
  CFRelease(block_buffer);
  if (status != noErr) {
    LOG_ERROR("Failed to create sample buffer, status: {}", status);
    return -1;
  }

  CFArrayRef attachments =
      CMSampleBufferGetSampleAttachmentsArray(sample_buffer, true);
  if (attachments && CFArrayGetCount(attachments) > 0) {
    auto attachment = static_cast<CFMutableDictionaryRef>(
        const_cast<void*>(CFArrayGetValueAtIndex(attachments, 0)));
    CFDictionarySetValue(attachment, kCMSampleAttachmentKey_DisplayImmediately,
                         kCFBooleanTrue);
    CFDictionarySetValue(attachment, kCMSampleAttachmentKey_NotSync,
                         is_keyframe ? kCFBooleanFalse : kCFBooleanTrue);
  }

  // An overdue delta is still needed as a reference for the next picture.
  // Keep its decode reservation until VideoToolbox completes the submission.
  bool reference_only = false;
#if TARGET_OS_OSX
  reference_only = native_video_output_ && frame.SkipPresentation() &&
                   !is_keyframe && !frame.IsKeyFrame();
#endif
  uintptr_t frame_id = 0;
  {
    std::lock_guard lock(timestamps_mutex_);
    uintptr_t gen = next_frame_gen_++;
    if (gen == 0) gen = next_frame_gen_++;
    bool inserted = false;
    for (size_t probe = 0; probe < kTimestampSlotCount; ++probe) {
      const size_t idx = (next_timestamp_slot_ + probe) & kTimestampSlotMask;
      if (!timestamp_slots_[idx].in_use) {
        frame_id = (gen << kTimestampSlotBits) | static_cast<uintptr_t>(idx);
        if (frame_id == 0) {
          frame_id = (static_cast<uintptr_t>(1) << kTimestampSlotBits) |
                     static_cast<uintptr_t>(idx);
        }
        timestamp_slots_[idx].token = frame_id;
        timestamp_slots_[idx].in_use = true;
        timestamp_slots_[idx].value = {frame.CapturedTimestamp(),
                                       frame.ReceivedTimestamp(),
                                       frame.DecodeStartTimestamp(),
                                       std::move(on_decoded), reference_only};
        next_timestamp_slot_ = (idx + 1) & kTimestampSlotMask;
        inserted = true;
        break;
      }
    }
    if (!inserted) {
      do {
        frame_id = (gen << kTimestampSlotBits) | kTimestampSlotMask;
        ++gen;
        next_frame_gen_ = gen;
      } while (frame_id == 0 ||
               pending_timestamps_overflow_.find(frame_id) !=
                   pending_timestamps_overflow_.end());
      pending_timestamps_overflow_.emplace(
          frame_id, FrameTimestamps{frame.CapturedTimestamp(),
                                    frame.ReceivedTimestamp(),
                                    frame.DecodeStartTimestamp(),
                                    std::move(on_decoded), reference_only});
    }
  }
  // Decode the RExt synchronization picture synchronously so a rejected
  // bitstream can be replayed through FFmpeg before losing its references.
  const bool verify_444 = is_keyframe && hevc_ &&
      (output_pixel_format_ == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
       output_pixel_format_ == kCVPixelFormatType_444YpCbCr8BiPlanarFullRange);
  const auto before = decoded_frame_count_.load();
  VTDecodeInfoFlags decode_flags = 0;
  VTDecodeFrameFlags flags = verify_444 ? 0 : kVTDecodeFrame_EnableAsynchronousDecompression;
  if (reference_only) flags |= kVTDecodeFrame_DoNotOutputFrame;
  status = VTDecompressionSessionDecodeFrame(decompression_session_, sample_buffer,
                                             flags,
                                             reinterpret_cast<void*>(frame_id), &decode_flags);
  if (status != noErr || (decode_flags & kVTDecodeInfo_FrameDropped)) {
    std::lock_guard lock(timestamps_mutex_);
    TimestampSlot& slot = timestamp_slots_[frame_id & kTimestampSlotMask];
    if (slot.in_use && slot.token == frame_id) {
      slot.value = {};
      slot.token = 0;
      slot.in_use = false;
    } else if (!pending_timestamps_overflow_.empty()) {
      pending_timestamps_overflow_.erase(frame_id);
    }
  }
  CFRelease(sample_buffer);
  if (status != noErr) {
    session_needs_recovery_.store(true);
    LOG_ERROR("VTDecompressionSessionDecodeFrame failed, status: {}", status);
  } else {
    const uint64_t frame_count = ++submitted_frame_count_;
    if (frame_count == 1 || frame_count % 300 == 0) {
      LOG_DEBUG("VideoToolbox submitted frame {}, sample_size={}, keyframe={}",
               frame_count, sample_size, is_keyframe);
    }
  }
  if (verify_444 && (session_needs_recovery_.load() || decoded_frame_count_.load() == before))
    return -1;
  return (status == noErr) ? 0 : -1;
}

std::string VideoToolboxDecoder::Impl::GetDecoderName() const {
  return hevc_ ? "VideoToolbox (H.265)" : "VideoToolbox (H.264)";
}

bool VideoToolboxDecoder::Impl::ConfigureAtKeyFrame() {
  CMVideoFormatDescriptionRef next_format = nullptr;
  const auto& vps = parameter_sets_[kVps];
  const auto& sps = parameter_sets_[kSps];
  const auto& pps = parameter_sets_[kPps];
  const uint8_t* sets[] = {vps.data(), sps.data(), pps.data()};
  const size_t sizes[] = {vps.size(), sps.size(), pps.size()};
  OSStatus status = hevc_
      ? CMVideoFormatDescriptionCreateFromHEVCParameterSets(
            nullptr, 3, sets, sizes, 4, nullptr, &next_format)
      : CMVideoFormatDescriptionCreateFromH264ParameterSets(
            nullptr, 2, sets + 1, sizes + 1, 4, &next_format);
  if (status != noErr) {
    LOG_ERROR("Failed to create {} format description: {}", GetDecoderName(), status);
    return false;
  }

  int32_t pixel_format = native_video_output_
      ? kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
      : kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
  // The native consumer reads range from the CVPixelBuffer. Keep explicit
  // 8-bit 4:2:0 video-range sources in their encoded range to avoid a
  // VideoToolbox pixel transfer to full range.
  const bool native_video_range = native_video_output_ &&
      CMFormatDescriptionGetExtension(next_format, kCMFormatDescriptionExtension_FullRangeVideo) ==
          kCFBooleanFalse;
  if (hevc_ && !sps.empty()) {
    // Decode-side mirror of the encoder's verification: the incoming SPS is
    // the bitstream's own ground truth. chroma_format_idc=3 means the remote
    // encoder truly emitted 4:4:4 — requesting the matching output format
    // keeps the decoded chroma intact instead of letting VideoToolbox
    // decimate it to 4:2:0 on output. Bit depth picks the 10-bit (x444/xf44)
    // or 8-bit (444v) biplanar variant.
    if (const auto chroma = ParseHevcSpsChroma(sps.data(), sps.size())) {
      if (chroma->chroma_format_idc == 3) {
        const bool ten_bit = chroma->bit_depth_luma_minus8 > 0;
        // The encoder pipeline pairs full-range xf44 capture with full-range
        // output; VideoToolbox converts transparently when the encoded
        // bitstream's VUI says otherwise, so full-range is the safe default.
        pixel_format = ten_bit
            ? kCVPixelFormatType_444YpCbCr10BiPlanarFullRange
            : kCVPixelFormatType_444YpCbCr8BiPlanarFullRange;
        if (!chroma_mode_logged_) {
          chroma_mode_logged_ = true;
          LOG_INFO(
              "VideoToolbox decoder true-color output: chroma_format_idc=3, "
              "bit_depth={}, requesting {}",
              chroma->bit_depth_luma_minus8 + 8, ten_bit ? "xf44" : "444f");
        }
      } else if (native_video_range && chroma->chroma_format_idc == 1 &&
                 chroma->bit_depth_luma_minus8 == 0 && chroma->bit_depth_chroma_minus8 == 0) {
        pixel_format = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
      }
    }
  } else if (native_video_range && IsH264EightBit420(sps)) {
    pixel_format = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
  }
  // Rate-control changes can replace the SPS/PPS without changing the picture
  // layout. The frame's CMSampleBuffer carries the new format to VideoToolbox.
  // A range change that selects a new pixel format needs a new session:
  // destination-image attributes are fixed when the session is created.
  if (decompression_session_ && format_pending_ && output_pixel_format_ == pixel_format &&
      !session_needs_recovery_.load()) {
    const auto from = CMVideoFormatDescriptionGetDimensions(format_desc_);
    const auto to = CMVideoFormatDescriptionGetDimensions(next_format);
    if (from.width == to.width && from.height == to.height &&
        VTDecompressionSessionCanAcceptFormatDescription(decompression_session_, next_format)) {
      CFRelease(format_desc_);
      format_desc_ = next_format;
      format_pending_ = false;
      LOG_INFO("{} accepted a compatible format change at {}x{}", GetDecoderName(), to.width, to.height);
      return true;
    }
  }
  LOG_INFO("Creating/recovering {} decompression session at keyframe", GetDecoderName());
  session_needs_recovery_.store(true);
  if (decompression_session_) {
    VTDecompressionSessionWaitForAsynchronousFrames(decompression_session_);
    VTDecompressionSessionInvalidate(decompression_session_);
    CFRelease(decompression_session_);
    decompression_session_ = nullptr;
  }
  {
    std::lock_guard lock(timestamps_mutex_);
    for (auto& slot : timestamp_slots_) {
      slot.value = {};
      slot.token = 0;
      slot.in_use = false;
    }
    pending_timestamps_overflow_.clear();
  }
  if (format_desc_) {
    CFRelease(format_desc_);
    format_desc_ = nullptr;
  }
  // WaitForAsynchronousFrames above can deliver errors from the old session.
  // Clear them only after it has drained; callbacks never recreate a session.
  session_needs_recovery_.store(false);
  format_desc_ = next_format;

  VTDecompressionOutputCallbackRecord callback = {};
  callback.decompressionOutputCallback = &DecodeCallback;
  callback.decompressionOutputRefCon = this;

  CFMutableDictionaryRef decoder_spec = CFDictionaryCreateMutable(
      kCFAllocatorDefault, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  // Leave the simulator free to select its available software decoder.
#if TARGET_OS_IOS && !TARGET_OS_SIMULATOR
  if (@available(iOS 17.0, *)) {
    CFDictionarySetValue(
        decoder_spec,
        kVTVideoDecoderSpecification_EnableHardwareAcceleratedVideoDecoder,
        kCFBooleanTrue);
  }
#elif !TARGET_OS_IOS
  CFDictionarySetValue(
      decoder_spec, hevc_ ? kVTVideoDecoderSpecification_RequireHardwareAcceleratedVideoDecoder
                          : kVTVideoDecoderSpecification_EnableHardwareAcceleratedVideoDecoder,
      kCFBooleanTrue);
#endif

  CFMutableDictionaryRef output_attributes = CFDictionaryCreateMutable(
      kCFAllocatorDefault, 3, &kCFTypeDictionaryKeyCallBacks,
      &kCFTypeDictionaryValueCallBacks);
  CFNumberRef pixel_format_number = CFNumberCreate(
      kCFAllocatorDefault, kCFNumberSInt32Type, &pixel_format);
  CFDictionarySetValue(output_attributes, kCVPixelBufferPixelFormatTypeKey,
                       pixel_format_number);
  CFDictionarySetValue(output_attributes, kCVPixelBufferMetalCompatibilityKey,
                       kCFBooleanTrue);
  CFDictionaryRef io_surface_properties = CFDictionaryCreate(
      kCFAllocatorDefault, nullptr, nullptr, 0,
      &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
  CFDictionarySetValue(output_attributes, kCVPixelBufferIOSurfacePropertiesKey,
                       io_surface_properties);

  status = VTDecompressionSessionCreate(nullptr, format_desc_, decoder_spec,
                                        output_attributes, &callback,
                                        &decompression_session_);
  // Real-time decode scheduling: Apple's VideoToolbox documentation
  // recommends kVTDecompressionPropertyKey_RealTime for live conferencing
  // and remote desktop so the hardware decoder schedules frames immediately
  // instead of batching work for power efficiency. The batching default is
  // designed for playback — it costs measurable sub-millisecond-to-
  // millisecond decode latency at 120/144 fps remote-desktop rates, which
  // is pure added glass-to-glass latency with zero throughput benefit.
  // Failure to set the property (unsupported configuration) is harmless:
  // the session behaves exactly as before.
  if (status == noErr && decompression_session_) {
    output_pixel_format_ = pixel_format;
    format_pending_ = false;
    VTSessionSetProperty(decompression_session_,
                         kVTDecompressionPropertyKey_RealTime,
                         kCFBooleanTrue);
  }
  CFRelease(io_surface_properties);
  CFRelease(pixel_format_number);
  CFRelease(output_attributes);
  CFRelease(decoder_spec);
  if (status != noErr) {
    LOG_ERROR("Failed to create VideoToolbox decompression session, status: {}",
              status);
  }
  return status == noErr;
}

void VideoToolboxDecoder::Impl::DecodeCallback(void* decompression_output_ref_con,
                                               void* source_frame_ref_con, OSStatus status,
                                               VTDecodeInfoFlags info_flags,
                                               CVImageBufferRef image_buffer, CMTime pts,
                                               CMTime duration) {
  VideoToolboxDecoder::Impl* impl =
      static_cast<VideoToolboxDecoder::Impl*>(decompression_output_ref_con);
  if (!impl) {
    LOG_ERROR("Decode callback received null decompression output ref con");
    return;
  }

  FrameTimestamps timestamps{};
  {
    std::lock_guard lock(impl->timestamps_mutex_);
    const uintptr_t token = reinterpret_cast<uintptr_t>(source_frame_ref_con);
    TimestampSlot& slot = impl->timestamp_slots_[token & kTimestampSlotMask];
    if (slot.in_use && slot.token == token) {
      timestamps = std::move(slot.value);
      slot.value = {};
      slot.token = 0;
      slot.in_use = false;
    } else if (!impl->pending_timestamps_overflow_.empty()) {
      const auto it = impl->pending_timestamps_overflow_.find(token);
      if (it == impl->pending_timestamps_overflow_.end()) return;
      timestamps = std::move(it->second);
      impl->pending_timestamps_overflow_.erase(it);
    } else {
      return;
    }
  }

  if (status != noErr) {
    impl->session_needs_recovery_.store(true);
    LOG_ERROR("Decode callback received error status: {}", status);
    return;
  }

  if (impl->session_needs_recovery_.load() || timestamps.reference_only) return;

  if (!image_buffer) {
    LOG_ERROR("Decode callback received null image buffer");
    return;
  }

  CVPixelBufferRef pixel_buffer = static_cast<CVPixelBufferRef>(image_buffer);
  const OSType pixel_format = CVPixelBufferGetPixelFormatType(pixel_buffer);
  const bool true_color = impl->output_pixel_format_ == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
                          impl->output_pixel_format_ == kCVPixelFormatType_444YpCbCr8BiPlanarFullRange;
  if (true_color && pixel_format != static_cast<OSType>(impl->output_pixel_format_)) {
    impl->session_needs_recovery_.store(true);
    return;
  }
  if (!CVPixelBufferIsPlanar(pixel_buffer) ||
      CVPixelBufferGetPlaneCount(pixel_buffer) < 2 ||
      (pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange &&
       pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange &&
       pixel_format != kCVPixelFormatType_444YpCbCr10BiPlanarFullRange &&
       pixel_format != kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange &&
       pixel_format != kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange &&
       pixel_format != kCVPixelFormatType_444YpCbCr8BiPlanarFullRange)) {
    LOG_ERROR("Unexpected VideoToolbox output pixel format: {}, planes: {}",
              pixel_format, CVPixelBufferGetPlaneCount(pixel_buffer));
    return;
  }

  const uint32_t width = static_cast<uint32_t>(CVPixelBufferGetWidth(pixel_buffer));
  const uint32_t height = static_cast<uint32_t>(CVPixelBufferGetHeight(pixel_buffer));

  size_t frame_size;
  if (!GetNv12FrameSize(width, height, &frame_size)) return;
  DecodedFrame decoded_frame;
  MiniRtcNativeVideoFrame native_frame{};
  if (true_color || impl->native_video_output_) {
    // All Apple consumers can present the IOSurface-backed image directly.
    // The descriptor remains borrowed and is valid only during this callback.
    native_frame.struct_size = sizeof(native_frame);
    native_frame.type = MiniRtcNativeVideoFrameCVPixelBuffer;
    native_frame.width = width;
    native_frame.height = height;
    native_frame.payload.cv_pixel_buffer = pixel_buffer;
    native_frame.owner = pixel_buffer;
    native_frame.retain = &RetainPixelBufferOwner;
    native_frame.release = &ReleasePixelBufferOwner;
    native_frame.copy_to_nv12 = &CopyPixelBufferToNv12;
    decoded_frame.SetNativeFrame(&native_frame);
    decoded_frame.SetSize(frame_size);
  } else {
    decoded_frame = DecodedFrame(frame_size, width, height);
    if (CopyPixelBufferToNv12(pixel_buffer, decoded_frame.MutableBuffer(), frame_size) != 0) {
      return;
    }
    decoded_frame.SetSize(frame_size);
  }
  decoded_frame.SetDecodedWidth(width);
  decoded_frame.SetDecodedHeight(height);
  decoded_frame.SetCapturedTimestamp(timestamps.captured_us);
  decoded_frame.SetReceivedTimestamp(timestamps.received_us);
  decoded_frame.SetDecodeStartTimestamp(timestamps.decode_start_us);
  decoded_frame.SetDecodedTimestamp(impl->clock_->CurrentTimeUs());

  const uint64_t frame_count = ++impl->decoded_frame_count_;
  if (frame_count == 1 || frame_count % 300 == 0) {
    LOG_DEBUG("VideoToolbox decoded frame {}, size={}x{}, pixel_format={}",
             frame_count, width, height, pixel_format);
  }

  if (timestamps.on_decoded) {
#ifdef SAVE_DECODED_NV12_STREAM
    fwrite((unsigned char*)decoded_frame.Buffer(), 1, decoded_frame.Size(),
           impl->file_nv12_);
#endif
    timestamps.on_decoded(&decoded_frame);
  }
}

//

VideoToolboxDecoder::VideoToolboxDecoder(std::shared_ptr<SystemClock> clock,
                                         bool native_video_output, VideoCodecType codec)
    : impl_(std::make_shared<Impl>(std::move(clock), native_video_output, codec)) {}

VideoToolboxDecoder::~VideoToolboxDecoder() = default;

void VideoToolboxDecoder::RecoverAtKeyFrame() { impl_->RecoverAtKeyFrame(); }

int VideoToolboxDecoder::Init() { return impl_->Init(); }

bool VideoToolboxDecoder::CanDecodeInline(const ReceivedFrame& frame) const {
  return impl_->CanDecodeInline(frame);
}

std::optional<int> VideoToolboxDecoder::TryDecodeInline(
    const ReceivedFrame& frame, std::function<void(const DecodedFrame*)>& on_decoded) {
  return impl_->TryDecodeInline(frame, on_decoded);
}

int VideoToolboxDecoder::Decode(std::unique_ptr<ReceivedFrame> received_frame,
                                std::function<void(const DecodedFrame*)> on_receive_decoded_frame) {
  return impl_->Decode(std::move(received_frame), std::move(on_receive_decoded_frame));
}

std::string VideoToolboxDecoder::GetDecoderName() const { return impl_->GetDecoderName(); }

}  // namespace minirtc
