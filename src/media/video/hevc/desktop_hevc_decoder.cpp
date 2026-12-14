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
  DesktopHevcDecoder(std::shared_ptr<SystemClock> clock, std::unique_ptr<MediaCodec> hardware)
      : clock_(std::move(clock)), hardware_(std::move(hardware)), software_(!hardware_) {}
  ~DesktopHevcDecoder() override {
    if (picture_) Picture::Release(picture_);
    av_packet_free(&packet_);
    avcodec_free_context(&context_);
  }
  int Init() override { return !software_.load() || Open() ? 0 : -1; }
  std::string GetDecoderName() const override {
    return software_.load() ? "FFmpeg (H.265)" : hardware_->GetDecoderName();
  }
  void RecoverAtKeyFrame() override {
    if (software_.load()) {
      if (context_) avcodec_flush_buffers(context_);
    } else {
      hardware_->RecoverAtKeyFrame();
    }
  }
  bool CanDecodeInline(const ReceivedFrame& frame) const override {
    return !software_.load() && !frame.IsKeyFrame() && hardware_->CanDecodeInline(frame);
  }
  std::optional<int> TryDecodeInline(const ReceivedFrame& frame,
      std::function<void(const DecodedFrame*)>& callback) override {
    if (software_.load() || frame.IsKeyFrame() || HevcAccessUnitChroma(frame.Buffer(), frame.Size()))
      return std::nullopt;
    return hardware_->TryDecodeInline(frame, callback);
  }
  int Decode(std::unique_ptr<ReceivedFrame> frame,
             std::function<void(const DecodedFrame*)> callback) override {
    if (!frame || !frame->Buffer() || !frame->Size() || frame->Size() > INT_MAX || !callback)
      return -1;
    const auto sps = HevcAccessUnitChroma(frame->Buffer(), frame->Size());
    if (sps) true_color_ = sps->chroma_format_idc == 3;
    if (!software_.load()) {
      if (!true_color_) return hardware_->Decode(std::move(frame), std::move(callback));
#if defined(__APPLE__)
      // VideoToolbox is the native backend that can return full-chroma
      // surfaces. Share the compressed buffer until the RExt IDR is accepted.
      if (!sps && !frame->IsKeyFrame())
        return hardware_->Decode(std::move(frame), std::move(callback));
      const int result = hardware_->Decode(std::make_unique<ReceivedFrame>(*frame), callback);
      if (result >= 0) return result;
#endif
      // Do not submit RExt to the D3D11 or CUDA NV12-only backends. Hardware
      // rejection must not discard the SPS/PPS and first random-access unit.
      LOG_INFO("Switching HEVC 4:4:4 decode to FFmpeg");
      software_.store(true);
    }
    if (!context_ && !Open()) return -1;
    // AV_INPUT_BUFFER_PADDING_SIZE zero bytes are required beyond the packet.
    // A ReceivedFrame's backing allocation ends at Size().
    if (av_new_packet(packet_, static_cast<int>(frame->Size())) < 0) return -1;
    std::memcpy(packet_->data, frame->Buffer(), frame->Size());
    packet_->pts = frame->CapturedTimestamp();
    const int sent = avcodec_send_packet(context_, packet_);
    av_packet_unref(packet_);
    if (sent < 0) return -1;
    for (;;) {
      if (picture_ && picture_->refs.load(std::memory_order_acquire) != 1) {
        Picture::Release(picture_);
        picture_ = nullptr;
      }
      if (!picture_) picture_ = new Picture;
      if (!picture_->frame) return -1;
      const int result = avcodec_receive_frame(context_, picture_->frame);
      if (result == AVERROR(EAGAIN)) return 0;
      if (result < 0 || !Deliver(*frame, callback)) return -1;
    }
  }

 private:
  bool Open() {
    const auto* codec = avcodec_find_decoder(AV_CODEC_ID_HEVC);
    if (!codec) return false;
    context_ = avcodec_alloc_context3(codec);
    if (!packet_) packet_ = av_packet_alloc();
    if (!context_ || !packet_) {
      avcodec_free_context(&context_);
      return false;
    }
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
  std::atomic<bool> software_;
  bool true_color_ = false;
  AVCodecContext* context_ = nullptr;
  AVPacket* packet_ = nullptr;
  Picture* picture_ = nullptr;
  DecodedFrame output_;
};
}  // namespace

std::unique_ptr<MediaCodec> CreateDesktopHevcDecoder(std::shared_ptr<SystemClock> clock,
                                                     std::unique_ptr<MediaCodec> hardware) {
  return std::make_unique<DesktopHevcDecoder>(std::move(clock), std::move(hardware));
}
}  // namespace minirtc
