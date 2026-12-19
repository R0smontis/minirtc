#include "android_video_decoder.h"

#include "dav1d/dav1d_av1_decoder.h"
#include "openh264/openh264_decoder.h"

namespace minirtc {

AndroidVideoDecoder::AndroidVideoDecoder(std::shared_ptr<SystemClock> clock,
                                         VideoCodecType type,
                                         bool native_video_output,
                                         bool hardware_acceleration)
    : clock_(std::move(clock)),
      type_(type),
      native_video_output_(native_video_output),
      hardware_acceleration_(hardware_acceleration),
      software_media_codec_(clock_, type_, AndroidMediaCodec::Mode::Decoder,
                           native_video_output_, true),
      hardware_(clock_, type_, AndroidMediaCodec::Mode::Decoder,
                native_video_output_) {}

int AndroidVideoDecoder::Init() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (initialized_) return -1;
  if (type_ == VideoCodecType::H265 && !hardware_acceleration_) {
    if (Fallback("hardware acceleration is disabled") != 0) return -1;
  } else if (hardware_.InitDecoder() != 0 &&
             Fallback("no hardware component") != 0) {
    return -1;
  }
  initialized_ = true;
  return 0;
}

int AndroidVideoDecoder::Fallback(const char* reason) {
  const char* codec = type_ == VideoCodecType::H264
                          ? "H.264"
                          : type_ == VideoCodecType::H265 ? "H.265" : "AV1";
  LOG_WARN("MediaCodec decoder fallback ({}): {}", codec, reason);
  hardware_.Stop();
  if (type_ == VideoCodecType::H265) {
    if (software_media_codec_.InitDecoder() != 0) return -1;
    using_android_software_ = true;
    return 0;
  }
  if (type_ == VideoCodecType::H264)
    software_ = std::make_unique<OpenH264Decoder>(clock_, native_video_output_);
  else
    software_ = std::make_unique<Dav1dAv1Decoder>(clock_, native_video_output_);
  if (software_->Init() != 0) {
    software_.reset();
    return -1;
  }
  return 0;
}

bool AndroidVideoDecoder::RestartHevcHardware() {
  if (type_ != VideoCodecType::H265 || !hardware_acceleration_) return false;
  const auto now = clock_->CurrentTimeUs();
  if (last_restart_us_ && now - last_restart_us_ < 10000000) return false;
  last_restart_us_ = now;
  hardware_.Stop();  // Keep parameter sets and the drain thread for the IDR.
  return true;
}

void AndroidVideoDecoder::RecoverAtKeyFrame() {
  std::lock_guard lock(mutex_);
  if (!software_ && !using_android_software_ && !RestartHevcHardware())
    Fallback("hardware decoder stopped producing frames");
}

int AndroidVideoDecoder::Decode(
    std::unique_ptr<ReceivedFrame> frame,
    std::function<void(const DecodedFrame*)> callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!initialized_ || !frame || !frame->Buffer() || !frame->Size() ||
      frame->Size() > 8 * 1024 * 1024)
    return -1;
  if (using_android_software_) {
    return software_media_codec_.Decode(*frame, std::move(callback)) ==
                   AndroidMediaCodec::Result::Ok
               ? 0
               : -1;
  }
  if (software_)
    return software_->Decode(std::move(frame), std::move(callback));
  const auto result = hardware_.Decode(*frame, callback);
  if (result == AndroidMediaCodec::Result::Ok) return 0;
  if (result == AndroidMediaCodec::Result::InvalidInput ||
      result == AndroidMediaCodec::Result::NeedKeyFrame)
    return -1;
  if (result == AndroidMediaCodec::Result::CodecError && RestartHevcHardware())
    return -1;
  if (Fallback(result == AndroidMediaCodec::Result::ConfigureFailed
                   ? "unsupported stream size or configure failure"
                   : "input/output/Surface error or stalled component") != 0)
    return -1;
  if (using_android_software_) {
    const int status = software_media_codec_.Decode(*frame, std::move(callback)) ==
                               AndroidMediaCodec::Result::Ok
                           ? 0
                           : -1;
    return result == AndroidMediaCodec::Result::CodecError ? -1 : status;
  }
  const int status = software_->Decode(std::move(frame), std::move(callback));
  // After a hardware failure, ask the transport for a fresh key frame because
  // software cannot reuse the abandoned hardware reference frames.
  return result == AndroidMediaCodec::Result::CodecError ? -1 : status;
}

int AndroidVideoDecoder::GetResolution(int* width, int* height) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!width || !height) return -1;
  if (using_android_software_)
    return software_media_codec_.GetResolution(width, height);
  return software_ ? software_->GetResolution(width, height)
                   : hardware_.GetResolution(width, height);
}

std::string AndroidVideoDecoder::GetDecoderName() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (using_android_software_) return software_media_codec_.GetName();
  return software_ ? software_->GetDecoderName() : hardware_.GetName();
}

}  // namespace minirtc
