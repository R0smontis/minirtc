#include "desktop_hevc.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <utility>

#include <x265.h>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
}

#include "hevc_sps_chroma.h"
#include "i444_frame.h"
#if defined(__APPLE__)
#include "mac_i444_frame.h"
#include "video_toolbox/video_toolbox_encoder.h"
#endif

namespace minirtc {
namespace {

// The encode queue owns the backend and rate-control changes. Only statistics
// and the native in-flight count are queried from other threads.
class DesktopHevcEncoder final : public MediaCodec {
 public:
  DesktopHevcEncoder(std::shared_ptr<SystemClock> clock, bool hardware)
      : clock_(std::move(clock)), hardware_(hardware) {}
  ~DesktopHevcEncoder() override { Close(); }

  int Init(const MediaCodecConfig& config) override {
    config_ = config;
    config_.average_bitrate = ClampEncoderTargetBitrate(config.average_bitrate, config.max_bitrate);
    return Open(config_.init_width, config_.init_height,
                config_.video_chroma_format == MiniRtcVideoChromaFormat::Yuv444);
  }

  bool SupportsNativeFrameInput(MiniRtcNativeVideoFrameType type) const override {
    if (config_.video_chroma_format != MiniRtcVideoChromaFormat::Yuv444) return false;
#if defined(__APPLE__)
    if (type == MiniRtcNativeVideoFrameCVPixelBuffer) return true;
#endif
    return type == MiniRtcNativeVideoFrameCpuI444;
  }

  int Encode(const RawFrame& frame, std::function<int(const EncodedFrame&)> callback) override {
    const auto* source = frame.NativeFrame();
    const int width = static_cast<int>(frame.Width());
    const int height = static_cast<int>(frame.Height());
    if (!callback || width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        ((width | height) & 1)) return -1;
    bool planar = source && source->type == MiniRtcNativeVideoFrameCpuI444;
#if defined(__APPLE__)
    const bool apple = source && source->type == MiniRtcNativeVideoFrameCVPixelBuffer;
    if (apple) {
      const auto format = CVPixelBufferGetPixelFormatType(
          static_cast<CVPixelBufferRef>(source->payload.cv_pixel_buffer));
      planar = format == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
               format == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange ||
               format == kCVPixelFormatType_444YpCbCr8BiPlanarFullRange ||
               format == kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange;
    }
#endif
    // A temporary source such as a Windows secure-desktop helper may only
    // supply NV12. Never upsample and mislabel it as true color. A format
    // transition restarts the encoder with a fresh SPS and IDR.
    const bool want_444 = planar && config_.video_chroma_format == MiniRtcVideoChromaFormat::Yuv444;
    if (width != config_.init_width || height != config_.init_height || want_444 != true_color_ ||
        backend_.load() == Backend::none) {
      if (Open(width, height, want_444) != 0) return -1;
    }
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) {
      if (apple && native->Encode(frame, callback) == 0) return 0;
      // The VideoToolbox first-IDR verification also returns failure when the
      // driver silently selects Main. Replay this exact input through x265.
      native.reset();
      if (Fallback() != 0) return -1;
    }
    if (apple && want_444) {
      auto* buf = converted_.Acquire(width, height);
      if (!buf || !Mac444ToPlanar(static_cast<CVPixelBufferRef>(source->payload.cv_pixel_buffer),
                                  *buf)) return -1;
      source = buf->Descriptor();
    }
#endif
    if (!want_444 && source) {
      RawFrame cpu(frame);
      if (!cpu.MaterializeNativeFrame()) return -1;
      return Encode(cpu, std::move(callback));
    }
    if (want_444 && (!source || !ValidI444(*source) || source->payload.cpu_i444.bit_depth != 8 ||
                     source->payload.cpu_i444.video_range)) return -1;
    if (gpu_) {
      if (EncodeGpu(*source)) {
        const int result = Deliver(frame, callback);
        av_packet_unref(packet_);
        return result;
      }
      if (Fallback() != 0) return -1;
    }
    if (!EncodeSoftware(frame, source)) return -1;
    return Deliver(frame, callback);
  }

  int ForceIdr() override {
    force_idr_ = true;
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) return native->ForceIdr();
#endif
    return 0;
  }

  int SetTargetBitrate(int bitrate) override {
    if (bitrate <= 0) return -1;
    config_.average_bitrate = ClampEncoderTargetBitrate(bitrate, config_.max_bitrate);
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) return native->SetTargetBitrate(config_.average_bitrate);
#endif
    if (gpu_) {
      gpu_->bit_rate = config_.average_bitrate;
      gpu_->rc_max_rate = config_.average_bitrate;
    }
    if (sw_ && params_->rc.bitrate != Kbps()) {
      ConfigureRate();
      if (x265_encoder_reconfig(sw_, params_) < 0) return -1;
    }
    return 0;
  }

  void SetMaxBitrate(int bitrate) override {
    if (bitrate <= 0) return;
    config_.max_bitrate = bitrate;
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) native->SetMaxBitrate(bitrate);
#endif
  }

  int SetTargetFrameRate(int fps) override {
    if (fps <= 0 || fps > MINIRTC_MAX_FRAME_RATE) return -1;
    if (fps == config_.max_frame_rate) return 0;
    config_.max_frame_rate = fps;
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) return native->SetTargetFrameRate(fps);
#endif
    // x265 fixes the time base at open. Apply this on the next encode so a
    // session transition cannot invalidate the previous picture mid-callback.
    backend_.store(Backend::none);
    return 0;
  }

  int FramesInFlight() const override {
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) return native->FramesInFlight();
#endif
    return 0;
  }
  void RequestQualityRefresh() override {
#if defined(__APPLE__)
    if (auto native = std::atomic_load(&native_)) native->RequestQualityRefresh();
#endif
  }
  std::string GetEncoderName() const override {
    switch (backend_.load()) {
      case Backend::apple: return "VideoToolbox (H.265 4:4:4)";
      case Backend::gpu: return "FFmpeg hardware (H.265 4:4:4)";
      case Backend::software: return "x265 (H.265)";
      default: return "Desktop HEVC";
    }
  }
  int GetResolution(int* width, int* height) const override {
    const uint64_t size = resolution_.load();
    if (width) *width = static_cast<int>(size >> 32);
    if (height) *height = static_cast<int>(size & 0xffffffffu);
    return size ? 0 : -1;
  }

 private:
  enum class Backend { none, apple, gpu, software };
  void Close() {
#if defined(__APPLE__)
    std::atomic_store(&native_, std::shared_ptr<MediaCodec>{});
#endif
    avcodec_free_context(&gpu_);
    av_frame_free(&input_);
    av_packet_free(&packet_);
    if (sw_) x265_encoder_close(std::exchange(sw_, nullptr));
    if (params_) x265_param_free(std::exchange(params_, nullptr));
    backend_.store(Backend::none);
  }
  int Fallback() {
    LOG_WARN("Hardware HEVC 4:4:4 unavailable, switching to x265");
    hardware_ = false;
    return Open(config_.init_width, config_.init_height, true);
  }
  int Open(int width, int height, bool true_color) {
    Close();
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        ((width | height) & 1) || config_.max_frame_rate <= 0) return -1;
    config_.init_width = width;
    config_.init_height = height;
    true_color_ = true_color;
    force_idr_ = true;
    resolution_.store((static_cast<uint64_t>(width) << 32) | static_cast<uint32_t>(height));
    if (hardware_ && true_color) {
#if defined(__APPLE__)
      auto encoder = std::make_shared<VideoToolboxEncoder>(clock_, VideoCodecType::H265);
      if (encoder->Init(config_) == 0) {
        std::atomic_store(&native_, std::shared_ptr<MediaCodec>(std::move(encoder)));
        backend_.store(Backend::apple);
        return 0;
      }
#else
      for (const char* name : {"hevc_nvenc", "hevc_amf", "hevc_qsv"}) {
        if (OpenGpu(name)) {
          backend_.store(Backend::gpu);
          LOG_INFO("Using {} HEVC RExt", name);
          return 0;
        }
        Close();
      }
#endif
      hardware_ = false;
    }
    params_ = x265_param_alloc();
    if (!params_ || x265_param_default_preset(params_, "ultrafast", "zerolatency") < 0) return -1;
    auto& p = *params_;
    p.sourceWidth = width;
    p.sourceHeight = height;
    p.internalCsp = true_color ? X265_CSP_I444 : X265_CSP_I420;
    p.internalBitDepth = 8;
    p.fpsNum = static_cast<uint32_t>(config_.max_frame_rate);
    p.fpsDenom = 1;
    p.bRepeatHeaders = 1;
    p.bAnnexB = 1;
    p.bEmitInfoSEI = 0;
    p.bOpenGOP = 0;
    p.keyframeMax = config_.key_frame_interval;
    p.frameNumThreads = 1;
    p.bframes = 0;
    p.lookaheadDepth = 0;
    p.logLevel = X265_LOG_ERROR;
    p.vui.bEnableVideoSignalTypePresentFlag = 1;
    p.vui.bEnableVideoFullRangeFlag = true_color ? 1 : 0;
    p.vui.bEnableColorDescriptionPresentFlag = 1;
    p.vui.colorPrimaries = true_color ? 1 : 6;
    p.vui.transferCharacteristics = 1;
    p.vui.matrixCoeffs = true_color ? 1 : 6;
    ConfigureRate();
    if (x265_param_apply_profile(&p, true_color ? "main444-8" : "main") < 0) return -1;
    sw_ = x265_encoder_open(&p);
    if (!sw_) return -1;
    backend_.store(Backend::software);
    return 0;
  }
  int Kbps() const { return (std::max)(1, config_.average_bitrate / 1000); }
  void ConfigureRate() {
    auto& rc = params_->rc;
    rc.rateControlMode = X265_RC_ABR;
    rc.bitrate = rc.vbvMaxBitrate = Kbps();
    rc.vbvBufferSize = (std::max)(1, rc.bitrate / 2);
  }

  bool OpenGpu(const char* name) {
    const auto* codec = avcodec_find_encoder_by_name(name);
    if (!codec) return false;
    const void* formats = nullptr;
    int count = 0;
    if (avcodec_get_supported_config(nullptr, codec, AV_CODEC_CONFIG_PIX_FORMAT, 0,
                                     &formats, &count) < 0) return false;
    const auto* list = static_cast<const AVPixelFormat*>(formats);
    if (!list || std::find(list, list + count, AV_PIX_FMT_YUV444P) == list + count) return false;
    gpu_ = avcodec_alloc_context3(codec);
    input_ = av_frame_alloc();
    packet_ = av_packet_alloc();
    if (!gpu_ || !input_ || !packet_) return false;
    gpu_->width = config_.init_width;
    gpu_->height = config_.init_height;
    gpu_->time_base = {1, config_.max_frame_rate};
    gpu_->framerate = {config_.max_frame_rate, 1};
    gpu_->pix_fmt = AV_PIX_FMT_YUV444P;
    gpu_->profile = AV_PROFILE_HEVC_REXT;
    gpu_->color_range = AVCOL_RANGE_JPEG;
    gpu_->color_primaries = AVCOL_PRI_BT709;
    gpu_->color_trc = AVCOL_TRC_BT709;
    gpu_->colorspace = AVCOL_SPC_BT709;
    gpu_->max_b_frames = 0;
    gpu_->gop_size = config_.key_frame_interval;
    gpu_->flags |= AV_CODEC_FLAG_LOW_DELAY;
    gpu_->bit_rate = gpu_->rc_max_rate = config_.average_bitrate;
    gpu_->rc_buffer_size = config_.average_bitrate / 2;
    if (std::strcmp(name, "hevc_nvenc") == 0) {
      auto* options = gpu_->priv_data;
      if (av_opt_set(options, "profile", "rext", 0) < 0 ||
          av_opt_set(options, "preset", "p1", 0) < 0 ||
          av_opt_set(options, "tune", "ull", 0) < 0 ||
          av_opt_set(options, "rc", "cbr", 0) < 0 ||
          av_opt_set_int(options, "delay", 0, 0) < 0 ||
          av_opt_set_int(options, "zerolatency", 1, 0) < 0 ||
          av_opt_set_int(options, "forced-idr", 1, 0) < 0) return false;
    }
    // Opening checks the actual driver and NV_ENC_CAPS_SUPPORT_YUV444_ENCODE.
    return avcodec_open2(gpu_, codec, nullptr) == 0 && gpu_->pix_fmt == AV_PIX_FMT_YUV444P;
  }

  bool EncodeGpu(const MiniRtcNativeVideoFrame& source) {
    const auto& p = source.payload.cpu_i444;
    input_->width = gpu_->width;
    input_->height = gpu_->height;
    input_->format = gpu_->pix_fmt;
    input_->pts = sequence_++;
    input_->pict_type = force_idr_ ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    for (int i = 0; i < 3; ++i) {
      input_->data[i] = const_cast<uint8_t*>(p.planes[i]);
      input_->linesize[i] = p.strides[i];
    }
    if (avcodec_send_frame(gpu_, input_) < 0 || avcodec_receive_packet(gpu_, packet_) < 0 ||
        packet_->size <= 0) return false;
    key_ = (packet_->flags & AV_PKT_FLAG_KEY) != 0;
    if (force_idr_ && !key_) return false;
    if (key_) {
      const auto sps = HevcAccessUnitChroma(packet_->data, static_cast<size_t>(packet_->size));
      if (!sps || sps->chroma_format_idc != 3) return false;
    }
    output_.UpdateBuffer(packet_->data, static_cast<size_t>(packet_->size));
    return true;
  }

  bool EncodeSoftware(const RawFrame& frame, const MiniRtcNativeVideoFrame* source) {
    x265_picture input{};
    x265_picture_init(params_, &input);
    input.pts = sequence_++;
    input.sliceType = force_idr_ ? X265_TYPE_IDR : X265_TYPE_AUTO;
    if (true_color_) {
      const auto& p = source->payload.cpu_i444;
      for (int i = 0; i < 3; ++i) {
        input.planes[i] = const_cast<uint8_t*>(p.planes[i]);
        input.stride[i] = p.strides[i];
      }
    } else {
      const auto pixels = static_cast<size_t>(frame.Width()) * frame.Height();
      if (!frame.Buffer() || frame.Size() < pixels * 3 / 2) return false;
      auto* uv = split_uv_.EnsureWritableBuffer(pixels / 2);
      const auto* src = frame.Buffer() + pixels;
      for (size_t i = 0; i < pixels / 4; ++i) {
        uv[i] = src[2 * i];
        uv[pixels / 4 + i] = src[2 * i + 1];
      }
      input.planes[0] = const_cast<uint8_t*>(frame.Buffer());
      input.planes[1] = uv;
      input.planes[2] = uv + pixels / 4;
      input.stride[0] = static_cast<int>(frame.Width());
      input.stride[1] = input.stride[2] = input.stride[0] / 2;
    }
    x265_nal* nals = nullptr;
    uint32_t count = 0;
    if (x265_encoder_encode(sw_, &nals, &count, &input, nullptr) <= 0 || !count) return false;
    size_t length = 0;
    key_ = false;
    for (uint32_t i = 0; i < count; ++i) {
      length += nals[i].sizeBytes;
      key_ |= nals[i].type >= 16 && nals[i].type <= 21;
    }
    // libx265 guarantees contiguous NAL payloads until the next call.
    output_.UpdateBuffer(nals[0].payload, length);
    return true;
  }

  int Deliver(const RawFrame& frame, const std::function<int(const EncodedFrame&)>& callback) {
    force_idr_ = false;
    output_.SetFrameType(key_ ? kVideoFrameKey : kVideoFrameDelta);
    output_.SetEncodedWidth(frame.Width());
    output_.SetEncodedHeight(frame.Height());
    output_.SetCapturedTimestamp(frame.CapturedTimestamp());
    output_.SetEncodedTimestamp(clock_->CurrentTimeUs());
    return callback(output_);
  }

  std::shared_ptr<SystemClock> clock_;
  MediaCodecConfig config_;
  std::atomic<Backend> backend_{Backend::none};
  std::atomic<uint64_t> resolution_{0};
  bool hardware_, true_color_ = false, force_idr_ = true, key_ = false;
  int64_t sequence_ = 0;
  EncodedFrame output_;
  VideoFrame split_uv_;
  x265_param* params_ = nullptr;
  x265_encoder* sw_ = nullptr;
  AVCodecContext* gpu_ = nullptr;
  AVFrame* input_ = nullptr;
  AVPacket* packet_ = nullptr;
#if defined(__APPLE__)
  I444FramePool converted_;
  std::shared_ptr<MediaCodec> native_;
#endif
};
}  // namespace

std::unique_ptr<MediaCodec> CreateDesktopHevcEncoder(std::shared_ptr<SystemClock> clock,
                                                     bool hardware_acceleration) {
  return std::make_unique<DesktopHevcEncoder>(std::move(clock), hardware_acceleration);
}
}  // namespace minirtc
