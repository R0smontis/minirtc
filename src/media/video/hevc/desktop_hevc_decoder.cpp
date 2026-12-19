#include "desktop_hevc.h"

#include <atomic>
#include <climits>
#include <cstring>
#include <utility>
extern "C" {
#include <libavcodec/avcodec.h>
}

#include "hevc_sps_chroma.h"
#include "i444_frame.h"
#include "sdr_color.h"
#if defined(_WIN32)
#include "wmf/d3d11_hevc_decoder.h"
#endif

namespace minirtc {
namespace {

// Hand the three AVFrame planes directly to the renderer. The decoder keeps
// one reference and reuses this record until a consumer pins it across calls.
class Picture {
 public:
  Picture() : frame(av_frame_alloc()) {}
  static void Retain(void* owner) {
    static_cast<Picture*>(owner)->refs.fetch_add(1, std::memory_order_relaxed);
  }
  static void Release(void* owner) {
    auto* p = static_cast<Picture*>(owner);
    if (p->refs.fetch_sub(1, std::memory_order_acq_rel) == 1) delete p;
  }
  bool Describe444(uint32_t width, uint32_t height) {
    native.struct_size = sizeof(native);
    native.type = MiniRtcNativeVideoFrameCpuI444;
    native.width = width;
    native.height = height;
    native.owner = this;
    native.retain = &Retain;
    native.release = &Release;
    auto& p = native.payload.cpu_i444;
    p.bit_depth = frame->format == AV_PIX_FMT_YUV444P10LE ? 10 : 8;
    p.video_range = frame->color_range == AVCOL_RANGE_MPEG ? 1 : 0;
    p.hdr10 = p.bit_depth == 10 && frame->color_primaries == AVCOL_PRI_BT2020 &&
              frame->color_trc == AVCOL_TRC_SMPTE2084 && frame->colorspace == AVCOL_SPC_BT2020_NCL;
    for (int i = 0; i < 3; ++i) {
      if (frame->linesize[i] <= 0 || frame->linesize[i] > UINT16_MAX) return false;
      p.planes[i] = frame->data[i];
      p.strides[i] = static_cast<uint16_t>(frame->linesize[i]);
    }
    return ValidI444(native);
  }
  std::atomic<unsigned> refs{1};
  AVFrame* frame;
  MiniRtcNativeVideoFrame native{};
 private:
  ~Picture() { av_frame_free(&frame); }
};

class DesktopHevcDecoder final : public MediaCodec {
 public:
  DesktopHevcDecoder(std::shared_ptr<SystemClock> clock, std::unique_ptr<MediaCodec> hardware,
                     [[maybe_unused]] bool hardware_acceleration,
                     [[maybe_unused]] bool native_video_output)
      : clock_(std::move(clock)), hardware_(std::move(hardware)),
        backend_(hardware_ ? Backend::native : Backend::ffmpeg) {
#if defined(_WIN32)
    allow_d3d444_ = hardware_acceleration;
    gpu_output_ = native_video_output;
#endif
  }
  ~DesktopHevcDecoder() override {
    if (picture_) Picture::Release(picture_);
    av_packet_free(&packet_);
    avcodec_free_context(&context_);
  }
  int Init() override { return hardware_ || Open() ? 0 : -1; }
  std::string GetDecoderName() const override {
    switch (backend_.load()) {
      case Backend::native: return hardware_->GetDecoderName();
      case Backend::probing444: return "Desktop HEVC (H.265 4:4:4)";
      case Backend::d3d444: return "D3D11VA (H.265 4:4:4)";
      case Backend::ffmpeg444: return "FFmpeg (H.265 4:4:4)";
      default: return "FFmpeg (H.265)";
    }
  }
  void RecoverAtKeyFrame() override {
    if (backend_.load() == Backend::native) hardware_->RecoverAtKeyFrame();
    else if (context_) avcodec_flush_buffers(context_);
    // The synchronous RExt decoder resets its reference pictures on IDR.
  }
  bool CanDecodeInline(const ReceivedFrame& frame) const override {
    return backend_.load() == Backend::native && !frame.IsKeyFrame() && hardware_->CanDecodeInline(frame);
  }
  std::optional<int> TryDecodeInline(const ReceivedFrame& frame,
      std::function<void(const DecodedFrame*)>& callback) override {
    if (backend_.load() != Backend::native || frame.IsKeyFrame() ||
        HevcAccessUnitChroma(frame.Buffer(), frame.Size())) return std::nullopt;
    return hardware_->TryDecodeInline(frame, callback);
  }
  int Decode(std::unique_ptr<ReceivedFrame> frame,
             std::function<void(const DecodedFrame*)> callback) override {
    if (!frame || !frame->Buffer() || !frame->Size() || frame->Size() > INT_MAX || !callback)
      return -1;
    const auto sps = HevcAccessUnitChroma(frame->Buffer(), frame->Size());
    if (sps && packet_) av_packet_unref(packet_);
    if (sps && sps->chroma_format_idc == 1 && true_color_) {
      true_color_ = false;
#if defined(_WIN32)
      d3d444_.reset();
#endif
      if (picture_) Picture::Release(std::exchange(picture_, nullptr));
      if (hardware_) {
        avcodec_free_context(&context_);
        hardware_->RecoverAtKeyFrame();
        backend_.store(Backend::native);
      } else {
        backend_.store(Backend::ffmpeg);
      }
    }
    if (sps && sps->chroma_format_idc == 3) {
#if defined(_WIN32)
      // The bundled FFmpeg 7.1 DXVA table has only Main and Main10 profiles.
      // Probe the actual RExt GUID and AYUV/Y410 format on each stream change.
      if (allow_d3d444_ && (!true_color_ || depth_ != sps->bit_depth_luma_minus8 ||
                            width_ != sps->width || height_ != sps->height)) {
        backend_.store(Backend::probing444);
        depth_ = sps->bit_depth_luma_minus8;
        width_ = sps->width;
        height_ = sps->height;
        d3d444_ = std::make_unique<NativeD3D11HevcDecoder>();
        if (depth_ != sps->bit_depth_chroma_minus8 || (depth_ != 0 && depth_ != 2) ||
            FAILED(d3d444_->Init444(8 + depth_, width_, height_))) {
          d3d444_.reset();
          LOG_INFO("D3D11VA HEVC 4:4:4 profile unavailable, using FFmpeg");
        }
      }
#endif
      true_color_ = true;
    }
    if (!true_color_ && hardware_)
      return hardware_->Decode(std::move(frame), std::move(callback));
#if defined(__APPLE__)
    if (backend_.load() == Backend::native) {
      // Keep the original compressed buffer until VideoToolbox accepts RExt.
      if (!sps && !frame->IsKeyFrame())
        return hardware_->Decode(std::move(frame), std::move(callback));
      const int result = hardware_->Decode(std::make_unique<ReceivedFrame>(*frame), callback);
      if (result >= 0) return result;
      LOG_INFO("VideoToolbox rejected HEVC 4:4:4, using FFmpeg");
    }
#elif defined(_WIN32)
    if (d3d444_) {
      const HRESULT hr = DecodeD3D444(*frame, callback);
      if (hr == S_FALSE) {
        // An SPS/PPS-only AU may precede the first slice. Hold those bytes
        // until the driver actually decodes a picture or rejects the profile.
        if (backend_.load() != Backend::probing444) return 0;
        constexpr size_t kParameterSetBudget = 256 * 1024;
        if ((packet_ ? packet_->size : 0) + frame->Size() > kParameterSetBudget) {
          if (packet_) av_packet_unref(packet_);
          return -1;
        }
        return AppendPacket(*frame) ? 0 : -1;
      }
      if (SUCCEEDED(hr)) {
        if (packet_ && packet_->size) av_packet_unref(packet_);
        return 0;
      }
      LOG_WARN("D3D11VA HEVC 4:4:4 failed (0x{:08x}), using FFmpeg", static_cast<uint32_t>(hr));
      d3d444_.reset();
      backend_.store(Backend::ffmpeg444);
      // A delta without the hardware reference pictures is undecodable.
      if (!sps && !frame->IsKeyFrame()) return -1;
    }
#endif
    backend_.store(true_color_ ? Backend::ffmpeg444 : Backend::ffmpeg);
    if (!context_ && !Open()) return -1;
    if (!AppendPacket(*frame)) return -1;
    packet_->pts = frame->CapturedTimestamp();
    const int sent = avcodec_send_packet(context_, packet_);
    av_packet_unref(packet_);
    if (sent < 0) return -1;
    for (;;) {
      if (!AcquirePicture()) return -1;
      const int result = avcodec_receive_frame(context_, picture_->frame);
      if (result == AVERROR(EAGAIN)) return 0;
      if (result < 0 || !Deliver(*frame, callback)) return -1;
    }
  }

 private:
  enum class Backend { native, probing444, d3d444, ffmpeg, ffmpeg444 };

  bool AppendPacket(const ReceivedFrame& frame) {
    // ReceivedFrame ends at Size(). libavcodec requires zero padding beyond
    // the packet, including after prepending any split parameter sets.
    if (!packet_) packet_ = av_packet_alloc();
    if (!packet_) return false;
    const int offset = packet_->size;
    if (av_grow_packet(packet_, static_cast<int>(frame.Size())) < 0) return false;
    std::memcpy(packet_->data + offset, frame.Buffer(), frame.Size());
    return true;
  }

  bool AcquirePicture() {
    if (picture_ && picture_->refs.load(std::memory_order_acquire) != 1)
      Picture::Release(std::exchange(picture_, nullptr));
    if (!picture_) picture_ = new Picture;
    return picture_->frame != nullptr;
  }

#if defined(_WIN32)
  HRESULT DecodeD3D444(const ReceivedFrame& input,
                        const std::function<void(const DecodedFrame*)>& callback) {
    NativeD3D11HevcDecoder::DecodedSurface surface{};
    HRESULT hr = d3d444_->Decode(input.Buffer(), input.Size(), surface);
    if (hr != S_OK) return hr;
    if ((surface.width | surface.height) & 1) return E_INVALIDARG;
    if (backend_.exchange(Backend::d3d444) != Backend::d3d444) {
      avcodec_free_context(&context_);
      LOG_INFO("Using D3D11VA HEVC 4:4:4 ({} bit)", 8 + depth_);
    }
    // Even when skipping presentation, Decode above must update the DPB.
    if (input.SkipPresentation()) return S_OK;
    if (gpu_output_) {
      if (const auto* texture = d3d444_->Convert444(surface)) {
        DecodedFrame decoded;
        decoded.SetNativeFrame(texture);
        decoded.SetSize(static_cast<size_t>(surface.width) * surface.height * 4);
        decoded.SetDecodedWidth(surface.width);
        decoded.SetDecodedHeight(surface.height);
        decoded.SetCapturedTimestamp(input.CapturedTimestamp());
        decoded.SetReceivedTimestamp(input.ReceivedTimestamp());
        decoded.SetDecodeStartTimestamp(input.DecodeStartTimestamp());
        decoded.SetDecodedTimestamp(clock_->CurrentTimeUs());
        callback(&decoded);
        return S_OK;
      }
    }
    if (!AcquirePicture()) return E_OUTOFMEMORY;
    auto& f = *picture_->frame;
    const auto format = depth_ == 2 ? AV_PIX_FMT_YUV444P10LE : AV_PIX_FMT_YUV444P;
    const int width = static_cast<int>(surface.width);
    const int height = static_cast<int>(surface.height);
    if (f.width != width || f.height != height || f.format != format || !av_frame_is_writable(&f)) {
      av_frame_unref(&f);
      f.width = width;
      f.height = height;
      f.format = format;
      if (av_frame_get_buffer(&f, 0) < 0) return E_OUTOFMEMORY;
    }
    hr = d3d444_->Read444(surface, f.data, f.linesize);
    if (FAILED(hr)) return hr;
    f.pts = input.CapturedTimestamp();
    f.color_range = surface.color.full_range ? AVCOL_RANGE_JPEG : AVCOL_RANGE_MPEG;
    f.color_primaries = surface.color.hdr10 ? AVCOL_PRI_BT2020 : AVCOL_PRI_BT709;
    f.color_trc = surface.color.hdr10 ? AVCOL_TRC_SMPTE2084 : AVCOL_TRC_BT709;
    f.colorspace = surface.color.hdr10 ? AVCOL_SPC_BT2020_NCL : AVCOL_SPC_BT709;
    return Deliver(input, callback) ? S_OK : E_FAIL;
  }
#endif

  bool Open() {
    const auto* codec = avcodec_find_decoder(AV_CODEC_ID_HEVC);
    if (!codec) return false;
    context_ = avcodec_alloc_context3(codec);
    if (!context_) return false;
    // Slice/WPP threading keeps frame latency at zero for desktop streams.
    context_->thread_type = FF_THREAD_SLICE;
    context_->thread_count = 0;
    context_->flags |= AV_CODEC_FLAG_LOW_DELAY;
    context_->max_pixels = int64_t{16384} * 16384;
    if (avcodec_open2(context_, codec, nullptr) < 0) {
      avcodec_free_context(&context_);
      return false;
    }
    return true;
  }

  bool Deliver(const ReceivedFrame& input,
               const std::function<void(const DecodedFrame*)>& callback) {
    const auto& f = *picture_->frame;
    if (f.width <= 0 || f.height <= 0 || f.width > 16384 || f.height > 16384 ||
        ((f.width | f.height) & 1)) return false;
    const auto w = static_cast<uint32_t>(f.width), h = static_cast<uint32_t>(f.height);
    if (f.format == AV_PIX_FMT_YUV444P || f.format == AV_PIX_FMT_YUV444P10LE) {
      if (!picture_->Describe444(w, h)) return false;
      if (output_.Buffer()) output_ = DecodedFrame();
      output_.SetNativeFrame(&picture_->native);
      output_.SetSize(I444Size(picture_->native));
    } else {
      if (true_color_ || (f.format != AV_PIX_FMT_YUV420P && f.format != AV_PIX_FMT_YUV420P10LE))
        return false;
      // A legacy answer to a true-color offer can still select HEVC Main.
      const size_t pixels = static_cast<size_t>(w) * h;
      auto* dst = output_.EnsureWritableBuffer(pixels * 3 / 2);
      const unsigned bytes = f.format == AV_PIX_FMT_YUV420P10LE ? 2 : 1;
      for (uint32_t y = 0; y < h; ++y) {
        const auto* row = f.data[0] + static_cast<size_t>(y) * f.linesize[0];
        if (bytes == 1) std::memcpy(dst + y * w, row, w);
        else for (uint32_t x = 0; x < w; ++x)
          dst[y * w + x] = static_cast<uint8_t>((row[2 * x + 1] << 6) | (row[2 * x] >> 2));
      }
      for (int i = 1; i <= 2; ++i) {
        for (uint32_t y = 0; y < h / 2; ++y) {
          const auto* row = f.data[i] + static_cast<size_t>(y) * f.linesize[i];
          for (uint32_t x = 0; x < w / 2; ++x)
            dst[pixels + y * w + 2 * x + i - 1] = bytes == 1 ? row[x] :
                static_cast<uint8_t>((row[2 * x + 1] << 6) | (row[2 * x] >> 2));
        }
      }
      SdrColor{f.color_range == AVCOL_RANGE_JPEG, f.colorspace == AVCOL_SPC_BT709}
          .Normalize(dst, f.width, f.height);
      output_.SetNativeFrame(nullptr);
      output_.SetSize(pixels * 3 / 2);
    }
    output_.SetDecodedWidth(w);
    output_.SetDecodedHeight(h);
    output_.SetCapturedTimestamp(f.pts == AV_NOPTS_VALUE ? input.CapturedTimestamp() : f.pts);
    output_.SetReceivedTimestamp(input.ReceivedTimestamp());
    output_.SetDecodeStartTimestamp(input.DecodeStartTimestamp());
    output_.SetDecodedTimestamp(clock_->CurrentTimeUs());
    callback(&output_);
    return true;
  }

  std::shared_ptr<SystemClock> clock_;
  std::unique_ptr<MediaCodec> hardware_;
  std::atomic<Backend> backend_;
#if defined(_WIN32)
  std::unique_ptr<NativeD3D11HevcDecoder> d3d444_;
  bool allow_d3d444_ = false;
  bool gpu_output_ = false;
  int width_ = 0, height_ = 0, depth_ = 0;
#endif
  bool true_color_ = false;
  AVCodecContext* context_ = nullptr;
  AVPacket* packet_ = nullptr;
  Picture* picture_ = nullptr;
  DecodedFrame output_;
};
}  // namespace

std::unique_ptr<MediaCodec> CreateDesktopHevcDecoder(std::shared_ptr<SystemClock> clock,
                                                     std::unique_ptr<MediaCodec> hardware,
                                                     bool hardware_acceleration,
                                                     bool native_video_output) {
  return std::make_unique<DesktopHevcDecoder>(std::move(clock), std::move(hardware),
                                               hardware_acceleration, native_video_output);
}
}  // namespace minirtc
