#include "desktop_hevc.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cstring>
#include <optional>
#include <utility>
#include <vector>

#include <x265.h>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
#include <libavutil/hwcontext.h>
}

#include "desktop_hevc_rate_control.h"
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
                config_.video_chroma_format == MiniRtcVideoChromaFormat::Yuv444, config_.hdr_main10);
  }

  bool SupportsNativeFrameInput(MiniRtcNativeVideoFrameType type) const override {
    if (!config_.hdr_main10 && config_.video_chroma_format != MiniRtcVideoChromaFormat::Yuv444) return false;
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
    bool pq = (want_444 || config_.hdr_main10) && source &&
              source->type == MiniRtcNativeVideoFrameCpuI444 && source->payload.cpu_i444.hdr10;
#if defined(__APPLE__)
    if (apple && want_444) {
      pq = Mac444IsPq(static_cast<CVPixelBufferRef>(source->payload.cv_pixel_buffer));
      // VideoToolbox performs its own same-size color transitions. Only
      // the software fallback needs a new x265 profile on a transfer change.
      if (backend_.load() == Backend::apple) hdr10_ = pq;
    }
#endif
    if (config_.hdr_main10 && !pq) return -1;
    if (width != config_.init_width || height != config_.init_height || want_444 != true_color_ ||
        pq != hdr10_ || backend_.load() == Backend::none) {
      if (Open(width, height, want_444, pq) != 0) return -1;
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
      auto* buf = converted_.Acquire(width, height, pq);
      if (!buf || !Mac444ToPlanar(static_cast<CVPixelBufferRef>(source->payload.cv_pixel_buffer),
                                  *buf)) return -1;
      source = buf->Descriptor();
    }
#endif
    if (!want_444 && !pq && source) {
      RawFrame cpu(frame);
      if (!cpu.MaterializeNativeFrame()) return -1;
      return Encode(cpu, std::move(callback));
    }
    if ((want_444 || pq) && (!source || !ValidI444(*source) || source->payload.cpu_i444.video_range ||
                     source->payload.cpu_i444.bit_depth != (pq ? 10 : 8) ||
                     (pq && !source->payload.cpu_i444.msb_aligned))) return -1;
#if defined(MINIRTC_HEVC_CUDA_INPUT)
    if (auto native = std::atomic_load(&native_)) {
      if (native->Encode(frame, callback) == 0) return 0;
      // Release the failed session before asking FFmpeg for a driver slot.
      native.reset();
      try_cuda_ = false;
      if (Open(width, height, true) != 0) return -1;
    }
#endif
    if (gpu_) {
      if (auto result = EncodeGpu(*source, frame.CapturedTimestamp(), callback)) return *result;
      // A device may support NVENC but reject CUDA surface registration or
      // transfer at first use. Keep the original hardware path available.
      if (gpu_->hw_frames_ctx) {
        Close();
        force_idr_ = true;
        if (OpenGpu("hevc_nvenc", false)) {
          backend_.store(Backend::nvenc);
          if (auto result = EncodeGpu(*source, frame.CapturedTimestamp(), callback)) return *result;
        }
      }
      if (Fallback() != 0) return -1;
    }
    if (!EncodeSoftware(frame, source)) return -1;
    force_idr_ = false;
    return Deliver(frame.CapturedTimestamp(), callback);
  }

  int ForceIdr() override {
    force_idr_ = true;
    if (auto native = std::atomic_load(&native_)) return native->ForceIdr();
    return 0;
  }

  void SetDesktopHevcBurstLimit(bool enabled) override {
#if defined(_WIN32)
    if (config_.limit_desktop_hevc_bursts == enabled) return;
    config_.limit_desktop_hevc_bursts = enabled;
    if (gpu_ && backend_.load() == Backend::nvenc && nvenc_short_vbv_supported_) {
      gpu_->rc_buffer_size = GpuVbvBits(true);
      LOG_INFO("FFmpeg NVENC desktop VBV requested: public_direct={} fps={} vbv_bits={}",
               enabled, config_.max_frame_rate, gpu_->rc_buffer_size);
    }
#else
    (void)enabled;
#endif
  }

  int SetTargetBitrate(int bitrate) override {
    if (bitrate <= 0) return -1;
    config_.average_bitrate = ClampEncoderTargetBitrate(bitrate, config_.max_bitrate);
    if (auto native = std::atomic_load(&native_)) return native->SetTargetBitrate(config_.average_bitrate);
    if (gpu_) {
      // Applied with the next frame, without a new IDR.
      gpu_->bit_rate = config_.average_bitrate;
      gpu_->rc_max_rate = config_.average_bitrate;
      gpu_->rc_buffer_size = GpuVbvBits(backend_.load() == Backend::nvenc);
    }
    if (sw_ && params_->rc.bitrate != Kbps()) {
      ConfigureRate();
      if (api_->encoder_reconfig(sw_, params_) < 0) return -1;
    }
    return 0;
  }

  void SetMaxBitrate(int bitrate) override {
    if (bitrate <= 0) return;
    config_.max_bitrate = bitrate;
    if (auto native = std::atomic_load(&native_)) native->SetMaxBitrate(bitrate);
  }

  int SetTargetFrameRate(int fps) override {
    if (fps <= 0 || fps > MINIRTC_MAX_FRAME_RATE) return -1;
    if (fps == config_.max_frame_rate) return 0;
    config_.max_frame_rate = fps;
#if defined(__APPLE__) || defined(_WIN32)
    if (auto native = std::atomic_load(&native_)) return native->SetTargetFrameRate(fps);
#endif
    // x265 fixes the time base at open. Apply this on the next encode so a
    // session transition cannot invalidate the previous picture mid-callback.
    backend_.store(Backend::none);
    return 0;
  }

  int FramesInFlight() const override {
    if (auto native = std::atomic_load(&native_)) return native->FramesInFlight();
    return 0;
  }
  void RequestQualityRefresh() override {
    if (auto native = std::atomic_load(&native_)) native->RequestQualityRefresh();
  }
  std::string GetEncoderName() const override {
    switch (backend_.load()) {
      case Backend::apple: return "VideoToolbox (H.265 4:4:4)";
      case Backend::nvenc: return config_.hdr_main10 ? "NVENC (H.265 Main10)" : "NVENC (H.265 4:4:4)";
      case Backend::amf: return config_.hdr_main10 ? "AMF (H.265 Main10)" : "AMF (H.265 4:4:4)";
      case Backend::qsv: return config_.hdr_main10 ? "QSV (H.265 Main10)" : "QSV (H.265 4:4:4)";
      case Backend::x265_444: return "x265 (H.265 4:4:4)";
      case Backend::x265_420: return "x265 (H.265)";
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
  enum class Backend { none, apple, nvenc, amf, qsv, x265_444, x265_420 };
  using Callback = std::function<int(const EncodedFrame&)>;
  struct Pending {
    int64_t pts;
    int64_t captured;
    bool idr;
    Callback callback;
  };
  void Close() {
    std::atomic_store(&native_, std::shared_ptr<MediaCodec>{});
    pending_.clear();
    avcodec_free_context(&gpu_);
    av_frame_free(&input_);
    av_packet_free(&packet_);
    if (sw_) api_->encoder_close(std::exchange(sw_, nullptr));
    if (params_) api_->param_free(std::exchange(params_, nullptr));
    backend_.store(Backend::none);
  }
  int Fallback() {
    LOG_WARN("Hardware HEVC unavailable, switching to x265");
    if (!hdr10_) hardware_ = false;
    return Open(config_.init_width, config_.init_height, true_color_, hdr10_, true);
  }
  int Open(int width, int height, bool true_color, bool hdr10 = false, bool software = false) {
    Close();
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        ((width | height) & 1) || config_.max_frame_rate <= 0) return -1;
    config_.init_width = width;
    config_.init_height = height;
    true_color_ = true_color;
    hdr10_ = hdr10;
    force_idr_ = true;
    resolution_.store((static_cast<uint64_t>(width) << 32) | static_cast<uint32_t>(height));
    if (hardware_ && (true_color || hdr10) && !software) {
#if defined(__APPLE__)
      auto encoder = std::make_shared<VideoToolboxEncoder>(clock_, VideoCodecType::H265);
      if (true_color && encoder->Init(config_) == 0) {
        std::atomic_store(&native_, std::shared_ptr<MediaCodec>(std::move(encoder)));
        backend_.store(Backend::apple);
        return 0;
      }
#else
#if defined(MINIRTC_HEVC_CUDA_INPUT)
      if (!hdr10 && try_cuda_) {
        if (auto encoder = OpenCudaHevc444Encoder(clock_, config_)) {
          std::atomic_store(&native_, std::move(encoder));
          backend_.store(Backend::nvenc);
          return 0;
        }
        try_cuda_ = false;
      }
#endif
      constexpr std::pair<const char*, Backend> candidates[] = {
          {"hevc_nvenc", Backend::nvenc}, {"hevc_amf", Backend::amf}, {"hevc_qsv", Backend::qsv}};
      for (const auto& candidate : candidates) {
        const bool cuda_upload = true_color && hdr10 && candidate.second == Backend::nvenc;
        bool opened = cuda_upload && OpenGpu(candidate.first, true);
        if (!opened) {
          if (cuda_upload) Close();
          opened = OpenGpu(candidate.first, false);
        }
        if (opened) {
          backend_.store(candidate.second);
          LOG_INFO("Using {} HEVC {}", candidate.first, true_color ? "RExt" : "Main10");
          return 0;
        }
        Close();
      }
#endif
      if (!hdr10) hardware_ = false;
    }
    api_ = x265_api_get(hdr10 ? 10 : 8);
    if (!api_ || api_->bit_depth != (hdr10 ? 10 : 8)) return -1;
    params_ = api_->param_alloc();
    if (!params_ || api_->param_default_preset(params_, "ultrafast", "zerolatency") < 0) return -1;
    auto& p = *params_;
    p.sourceWidth = width;
    p.sourceHeight = height;
    p.internalCsp = true_color ? X265_CSP_I444 : X265_CSP_I420;
    p.internalBitDepth = hdr10 ? 10 : 8;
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
    p.vui.colorPrimaries = hdr10 ? 9 : true_color ? 1 : 6;
    p.vui.transferCharacteristics = hdr10 ? 16 : 1;
    p.vui.matrixCoeffs = hdr10 ? 9 : true_color ? 1 : 6;
    ConfigureRate();
    const char* profile = true_color ? (hdr10 ? "main444-10" : "main444-8") : (hdr10 ? "main10" : "main");
    if (api_->param_apply_profile(&p, profile) < 0)
      return -1;
    sw_ = api_->encoder_open(&p);
    if (!sw_) return -1;
    backend_.store(true_color ? Backend::x265_444 : Backend::x265_420);
    return 0;
  }
  int Kbps() const { return (std::max)(1, config_.average_bitrate / 1000); }
  void ConfigureRate() {
    auto& rc = params_->rc;
    rc.rateControlMode = X265_RC_ABR;
    rc.bitrate = rc.vbvMaxBitrate = Kbps();
    rc.vbvBufferSize = (std::max)(1, rc.bitrate / 2);
  }

  int GpuVbvBits(bool nvenc) const {
    // Retain the existing profile for other hardware, platforms and routes.
#if defined(_WIN32)
    const bool limit_bursts = nvenc && config_.limit_desktop_hevc_bursts &&
                               nvenc_short_vbv_supported_;
#else
    (void)nvenc;
    const bool limit_bursts = false;
#endif
    return DesktopHevcVbvBits(config_.average_bitrate, config_.max_frame_rate, limit_bursts);
  }

  bool OpenGpu(const char* name, bool cuda_upload) {
    const auto* codec = avcodec_find_encoder_by_name(name);
    if (!codec) return false;
    const void* formats = nullptr;
    int count = 0;
    if (avcodec_get_supported_config(nullptr, codec, AV_CODEC_CONFIG_PIX_FORMAT, 0,
                                     &formats, &count) < 0) return false;
    const auto* list = static_cast<const AVPixelFormat*>(formats);
    // NVENC consumes the top ten bits of YUV444P16LE, not low-aligned I410.
    const auto format = !true_color_ ? AV_PIX_FMT_P010LE :
                        hdr10_ ? AV_PIX_FMT_YUV444P16LE : AV_PIX_FMT_YUV444P;
    if (!list || std::find(list, list + count, format) == list + count) return false;
    gpu_ = avcodec_alloc_context3(codec);
    input_ = av_frame_alloc();
    packet_ = av_packet_alloc();
    if (!gpu_ || !input_ || !packet_) return false;
    gpu_->width = config_.init_width;
    gpu_->height = config_.init_height;
    gpu_->time_base = {1, config_.max_frame_rate};
    gpu_->framerate = {config_.max_frame_rate, 1};
    gpu_->pix_fmt = format;
    if (cuda_upload) {
      AVBufferRef* device = nullptr;
      if (av_hwdevice_ctx_create(&device, AV_HWDEVICE_TYPE_CUDA, nullptr, nullptr, 0) < 0) return false;
      gpu_->hw_frames_ctx = av_hwframe_ctx_alloc(device);
      av_buffer_unref(&device);
      if (!gpu_->hw_frames_ctx) return false;
      auto* pool = reinterpret_cast<AVHWFramesContext*>(gpu_->hw_frames_ctx->data);
      pool->format = AV_PIX_FMT_CUDA;
      pool->sw_format = format;
      pool->width = gpu_->width;
      pool->height = gpu_->height;
      if (av_hwframe_ctx_init(gpu_->hw_frames_ctx) < 0) return false;
      gpu_->pix_fmt = AV_PIX_FMT_CUDA;
    }
    gpu_->profile = true_color_ ? AV_PROFILE_HEVC_REXT : AV_PROFILE_HEVC_MAIN_10;
    gpu_->color_range = true_color_ ? AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG;
    gpu_->color_primaries = hdr10_ ? AVCOL_PRI_BT2020 : AVCOL_PRI_BT709;
    gpu_->color_trc = hdr10_ ? AVCOL_TRC_SMPTE2084 : AVCOL_TRC_BT709;
    gpu_->colorspace = hdr10_ ? AVCOL_SPC_BT2020_NCL : AVCOL_SPC_BT709;
    gpu_->max_b_frames = 0;
    // A desktop stream sends an IDR when the transport asks for one. A
    // periodic one re-encodes the whole picture at another quality, which
    // shows as flicker in fine detail.
    const bool nvenc = std::strcmp(name, "hevc_nvenc") == 0;
    gpu_->gop_size = nvenc ? INT_MAX : config_.key_frame_interval;
    gpu_->flags |= AV_CODEC_FLAG_LOW_DELAY;
    gpu_->bit_rate = gpu_->rc_max_rate = config_.average_bitrate;
    gpu_->rc_buffer_size = GpuVbvBits(nvenc);
    if (nvenc) {
      auto* options = gpu_->priv_data;
      if (av_opt_set(options, "profile", true_color_ ? "rext" : "main10", 0) < 0 ||
          av_opt_set(options, "preset", "p1", 0) < 0 ||
          av_opt_set(options, "tune", "ull", 0) < 0 ||
          av_opt_set(options, "rc", "cbr", 0) < 0 ||
          av_opt_set_int(options, "delay", 0, 0) < 0 ||
          av_opt_set_int(options, "zerolatency", 1, 0) < 0 ||
          av_opt_set_int(options, "spatial-aq", 0, 0) < 0 ||
          av_opt_set_int(options, "temporal-aq", 0, 0) < 0 ||
          av_opt_set_int(options, "b_ref_mode", 0, 0) < 0 ||
          av_opt_set_int(options, "forced-idr", 1, 0) < 0) return false;
      if (av_opt_find(options, "split_encode_mode", nullptr, 0, 0))
        av_opt_set(options, "split_encode_mode", "auto", 0);
    }
    // Opening checks the actual driver and NV_ENC_CAPS_SUPPORT_YUV444_ENCODE.
    const int status = avcodec_open2(gpu_, codec, nullptr);
#if defined(_WIN32)
    // Some drivers reject a short VBV at initialization. Preserve the same
    // hardware backend, input format and quality settings with its old VBV.
    if ((status == AVERROR(EINVAL) || status == AVERROR(ENOSYS)) && nvenc &&
        config_.limit_desktop_hevc_bursts && nvenc_short_vbv_supported_) {
      nvenc_short_vbv_supported_ = false;
      LOG_WARN("FFmpeg NVENC rejected the short desktop VBV, retrying the default budget");
      Close();
      return OpenGpu(name, cuda_upload);
    }
#endif
    if (status != 0 || gpu_->pix_fmt != (cuda_upload ? AV_PIX_FMT_CUDA : format)) return false;
#if defined(_WIN32)
    if (nvenc && config_.limit_desktop_hevc_bursts && nvenc_short_vbv_supported_) {
      LOG_INFO("FFmpeg NVENC desktop VBV configured: fps={} vbv_bits={}",
               config_.max_frame_rate, gpu_->rc_buffer_size);
    }
#endif
    return true;
  }

  // With no B frames the queue normally contains just the current input. A
  // delayed output still belongs to its original timestamp, IDR and callback.
  bool DrainGpu(int& result) {
    while (!pending_.empty()) {
      const int status = avcodec_receive_packet(gpu_, packet_);
      if (status == AVERROR(EAGAIN)) return true;
      if (status < 0 || packet_->size <= 0) return false;
      const auto& input = pending_.front();
      if (packet_->pts != AV_NOPTS_VALUE && packet_->pts != input.pts) return false;
      key_ = (packet_->flags & AV_PKT_FLAG_KEY) != 0;
      if (input.idr && !key_) return false;
      if (key_) {
        const auto sps = HevcAccessUnitChroma(packet_->data, static_cast<size_t>(packet_->size));
        if (!sps || sps->chroma_format_idc != (true_color_ ? 3 : 1) || (hdr10_ &&
            (sps->bit_depth_luma_minus8 != 2 || sps->bit_depth_chroma_minus8 != 2))) return false;
      }
      output_.UpdateBuffer(packet_->data, static_cast<size_t>(packet_->size));
      av_packet_unref(packet_);
      result = Deliver(input.captured, input.callback);
      pending_.erase(pending_.begin());
    }
    return true;
  }

  // nullopt indicates a codec failure. In particular neither EAGAIN nor a
  // downstream callback error should disable hardware for this session.
  std::optional<int> EncodeGpu(const MiniRtcNativeVideoFrame& source, int64_t captured,
                               Callback& callback) {
    input_->width = gpu_->width;
    input_->height = gpu_->height;
    input_->format = gpu_->pix_fmt;
    if (gpu_->hw_frames_ctx) {
      // Upload directly to a reusable registered surface instead of copying
      // 48 MiB per 4K frame into NVENC's locked system-memory input buffer.
      AVFrame cpu{};
      cpu.format = reinterpret_cast<AVHWFramesContext*>(gpu_->hw_frames_ctx->data)->sw_format;
      cpu.width = gpu_->width;
      cpu.height = gpu_->height;
      for (int i = 0; i < 3; ++i) {
        cpu.data[i] = const_cast<uint8_t*>(source.payload.cpu_i444.planes[i]);
        cpu.linesize[i] = source.payload.cpu_i444.strides[i];
      }
      if (av_hwframe_get_buffer(gpu_->hw_frames_ctx, input_, 0) < 0 ||
          av_hwframe_transfer_data(input_, &cpu, 0) < 0) return std::nullopt;
    } else if (true_color_) {
      if (!AttachPlanes(source)) return -1;
    } else {
      if (!input_->buf[0] && av_frame_get_buffer(input_, 32) < 0) return -1;
      if (av_frame_make_writable(input_) < 0) return -1;
      WriteMain10(source, input_->data[0], input_->linesize[0], input_->data[1], nullptr, input_->linesize[1]);
    }
    input_->pts = sequence_++;
    input_->pict_type = force_idr_ ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    return SendGpu(captured, callback);
  }

  bool AttachPlanes(const MiniRtcNativeVideoFrame& source) {
    const auto& p = source.payload.cpu_i444;
    // Without AVBufferRefs send_frame copies all three 4K planes. Captured
    // I444 has one contiguous owner. External planes can have distinct pitches.
    for (int i = 0; i < 3; ++i) {
      input_->data[i] = const_cast<uint8_t*>(p.planes[i]);
      input_->linesize[i] = p.strides[i];
    }
    const size_t row = size_t(gpu_->width) * (hdr10_ ? 2 : 1);
    const size_t plane = size_t(gpu_->height) * row;
    const bool packed = p.strides[0] == row && p.strides[1] == row && p.strides[2] == row &&
                        p.planes[1] == p.planes[0] + plane && p.planes[2] == p.planes[1] + plane;
    for (int i = 0; i < (packed ? 1 : 3); ++i) {
      const size_t bytes = packed ? 3 * plane : size_t(gpu_->height - 1) * p.strides[i] + row;
      auto owner = std::make_unique<NativeVideoFrameRef>(&source);
      input_->buf[i] = av_buffer_create(input_->data[i], bytes,
          [](void* opaque, uint8_t*) { delete static_cast<NativeVideoFrameRef*>(opaque); },
          owner.get(), AV_BUFFER_FLAG_READONLY);
      if (!input_->buf[i]) {
        av_frame_unref(input_);
        return false;
      }
      owner.release();
    }
    return true;
  }

  std::optional<int> SendGpu(int64_t captured, Callback& callback) {
    int result = 0;
    int status = avcodec_send_frame(gpu_, input_);
    while (status == AVERROR(EAGAIN)) {
      const size_t before = pending_.size();
      if (!DrainGpu(result)) return std::nullopt;
      if (pending_.size() == before) {
        // Both ends refusing progress would violate libavcodec's contract.
        // Drop this input rather than spinning on the capture queue.
        av_frame_unref(input_);
        return -1;
      }
      status = avcodec_send_frame(gpu_, input_);
    }
    if (status < 0) return std::nullopt;
    pending_.push_back({input_->pts, captured, force_idr_, std::move(callback)});
    if (true_color_) av_frame_unref(input_);
    force_idr_ = false;
    if (!DrainGpu(result)) {
      callback = std::move(pending_.back().callback);
      return std::nullopt;
    }
    return result;
  }

  bool EncodeSoftware(const RawFrame& frame, const MiniRtcNativeVideoFrame* source) {
    x265_picture input{};
    api_->picture_init(params_, &input);
    if (hdr10_) input.bitDepth = 16;
    input.pts = sequence_++;
    input.sliceType = force_idr_ ? X265_TYPE_IDR : X265_TYPE_AUTO;
    if (true_color_) {
      const auto& p = source->payload.cpu_i444;
      for (int i = 0; i < 3; ++i) {
        input.planes[i] = const_cast<uint8_t*>(p.planes[i]);
        input.stride[i] = p.strides[i];
      }
    } else if (hdr10_) {
      const auto pixels = static_cast<size_t>(frame.Width()) * frame.Height();
      auto* y = split_uv_.EnsureWritableBuffer(pixels * 3);
      auto* u = y + pixels * 2;
      auto* v = u + pixels / 2;
      WriteMain10(*source, y, frame.Width() * 2, u, v, frame.Width());
      input.planes[0] = y;
      input.planes[1] = u;
      input.planes[2] = v;
      input.stride[0] = static_cast<int>(frame.Width()) * 2;
      input.stride[1] = input.stride[2] = input.stride[0] / 2;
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
    if (api_->encoder_encode(sw_, &nals, &count, &input, nullptr) <= 0 || !count) return false;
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

  int Deliver(int64_t captured, const Callback& callback) {
    output_.SetFrameType(key_ ? kVideoFrameKey : kVideoFrameDelta);
    output_.SetEncodedWidth(config_.init_width);
    output_.SetEncodedHeight(config_.init_height);
    output_.SetCapturedTimestamp(captured);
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
  bool hdr10_ = false;
  const x265_api* api_ = nullptr;
  x265_param* params_ = nullptr;
  x265_encoder* sw_ = nullptr;
  AVCodecContext* gpu_ = nullptr;
  AVFrame* input_ = nullptr;
  AVPacket* packet_ = nullptr;
  std::vector<Pending> pending_;
  std::shared_ptr<MediaCodec> native_;
#if defined(_WIN32)
  bool nvenc_short_vbv_supported_ = true;
#endif
#if defined(__APPLE__)
  I444FramePool converted_;
#elif defined(MINIRTC_HEVC_CUDA_INPUT)
  bool try_cuda_ = true;
#endif
};
}  // namespace

std::unique_ptr<MediaCodec> CreateDesktopHevcEncoder(std::shared_ptr<SystemClock> clock,
                                                     bool hardware_acceleration) {
  return std::make_unique<DesktopHevcEncoder>(std::move(clock), hardware_acceleration);
}
}  // namespace minirtc
