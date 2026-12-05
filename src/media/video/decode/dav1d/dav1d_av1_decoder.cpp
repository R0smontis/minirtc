#include "dav1d_av1_decoder.h"

#include <algorithm>
#include <thread>
#include <utility>

#include "log.h"

// #define SAVE_DECODED_NV12_STREAM
// #define SAVE_RECEIVED_AV1_STREAM

#include "libyuv.h"
#include "native_video_frame.h"
#include "sdr_color.h"
#if defined(_WIN32) || defined(__linux__)
#include "native_nv12_frame.h"
#endif

namespace minirtc {

class ScopedDav1dPicture {
 public:
  ~ScopedDav1dPicture() { dav1d_picture_unref(&picture_); }

  Dav1dPicture &Picture() { return picture_; }

 private:
  Dav1dPicture picture_ = {};
};

class ScopedDav1dData {
 public:
  ~ScopedDav1dData() { dav1d_data_unref(&data_); }

  Dav1dData &Data() { return data_; }

 private:
  Dav1dData data_ = {};
};

void FreeReceivedFrameCallback([[maybe_unused]] const uint8_t* buffer,
                               void* cookie) {
  delete static_cast<ReceivedFrame*>(cookie);
}
Dav1dAv1Decoder::Dav1dAv1Decoder(std::shared_ptr<SystemClock> clock,
                                 bool native_video_output)
    : clock_(std::move(clock)),
      native_video_output_(native_video_output) {
#if !defined(_WIN32) && !defined(__linux__)
  native_video_output_ = false;
#endif
}

Dav1dAv1Decoder::~Dav1dAv1Decoder() {
  if (context_) {
    dav1d_close(&context_);
  }

  if (decoded_frame_) {
    delete decoded_frame_;
  }

#ifdef SAVE_DECODED_NV12_STREAM
  if (file_nv12_) {
    fflush(file_nv12_);
    fclose(file_nv12_);
    file_nv12_ = nullptr;
  }
#endif

#ifdef SAVE_RECEIVED_AV1_STREAM
  if (file_av1_) {
    fflush(file_av1_);
    fclose(file_av1_);
    file_av1_ = nullptr;
  }
#endif
}

int Dav1dAv1Decoder::Init() {
  Dav1dSettings s;
  dav1d_default_settings(&s);

  const int hc = static_cast<int>(std::thread::hardware_concurrency());
  s.n_threads = std::clamp(hc > 0 ? hc : 4, 2, 8);
  s.max_frame_delay = 1;  // For low latency decoding.
  s.all_layers = 0;       // Don't output a frame for every spatial layer.
  // Limit max frame size to avoid OOM'ing fuzzers. crbug.com/325284120.
  s.frame_size_limit = 16384 * 16384;
  s.operating_point = 31;  // Decode all operating points.

  int ret = dav1d_open(&context_, &s);
  if (ret) {
    LOG_ERROR("Dav1d AV1 decoder open failed, error={}", ret);
    return -1;
  }

#if defined(_WIN32) || defined(__linux__)
  if (native_video_output_) {
    native_frame_pool_ = NativeNv12FramePool::Create();
    LOG_INFO("dav1d pooled native NV12 output enabled");
  }
#endif

#ifdef SAVE_DECODED_NV12_STREAM
  nv12_file_name_ = "decoded_nv12_stream_" +
                    std::to_string(reinterpret_cast<uintptr_t>(this)) + ".yuv";
  file_nv12_ = fopen(nv12_file_name_.c_str(), "w+b");
  if (!file_nv12_) {
    LOG_WARN("Fail to open {}", nv12_file_name_.c_str());
  }
#endif

#ifdef SAVE_RECEIVED_AV1_STREAM
  av1_file_name_ = "recived_h264_stream_" +
                   std::to_string(reinterpret_cast<uintptr_t>(this)) + ".ivf";
  file_av1_ = fopen(av1_file_name_.c_str(), "w+b");
  if (!file_av1_) {
    LOG_WARN("Fail to open {}", av1_file_name_.c_str());
  }
#endif

  return 0;
}

int Dav1dAv1Decoder::EmitPicture(
    const Dav1dPicture& dav1d_picture, const FrameMeta& fallback_meta,
    const std::function<void(const DecodedFrame*)>& on_receive_decoded_frame) {
  const auto& format = dav1d_picture.p;
  if (format.bpc != 8 || format.layout != DAV1D_PIXEL_LAYOUT_I420 ||
      format.w <= 0 || format.h <= 0 ||
      !GetNv12FrameSize(format.w, format.h, &nv12_frame_size_)) {
    LOG_ERROR("Unsupported dav1d output: {}x{}, layout={}, bit depth={}",
              format.w, format.h, static_cast<int>(format.layout), format.bpc);
    return -1;
  }
  const auto* sequence = dav1d_picture.seq_hdr;
  const SdrColor color{sequence && sequence->color_range,
                       sequence && sequence->mtrx == DAV1D_MC_BT709};
  frame_width_ = static_cast<uint32_t>(format.w);
  frame_height_ = static_cast<uint32_t>(format.h);

  const FrameMeta* meta = &fallback_meta;
  const int64_t out_id = dav1d_picture.m.timestamp;
  if (out_id > 0) {
    const FrameMeta& slot =
        meta_ring_[static_cast<size_t>(out_id) & (kMetaRingSize - 1)];
    if (slot.id == out_id) {
      meta = &slot;
    }
  }

#if defined(_WIN32) || defined(__linux__)
  if (native_video_output_) {
    auto* native_frame = native_frame_pool_
                             ? native_frame_pool_->Acquire(frame_width_,
                                                           frame_height_)
                             : nullptr;
    if (!native_frame) {
      LOG_ERROR("Failed to acquire pooled dav1d NV12 frame");
      return -1;
    }
    const int conversion_result = libyuv::I420ToNV12(
        static_cast<const uint8_t*>(dav1d_picture.data[0]),
        static_cast<int>(dav1d_picture.stride[0]),
        static_cast<const uint8_t*>(dav1d_picture.data[1]),
        static_cast<int>(dav1d_picture.stride[1]),
        static_cast<const uint8_t*>(dav1d_picture.data[2]),
        static_cast<int>(dav1d_picture.stride[1]), native_frame->YPlane(),
        frame_width_, native_frame->UvPlane(), frame_width_, frame_width_,
        frame_height_);
    if (conversion_result != 0) {
      native_frame->Release();
      LOG_ERROR("dav1d I420 to pooled NV12 conversion failed, ret {}",
                conversion_result);
      return -1;
    }

    color.Normalize(native_frame->YPlane(), frame_width_, frame_height_);
    DecodedFrame native_decoded_frame;
    native_decoded_frame.SetSize(native_frame->Size());
    native_decoded_frame.SetWidth(meta->width ? meta->width : frame_width_);
    native_decoded_frame.SetHeight(meta->height ? meta->height : frame_height_);
    native_decoded_frame.SetDecodedWidth(frame_width_);
    native_decoded_frame.SetDecodedHeight(frame_height_);
    native_decoded_frame.SetReceivedTimestamp(meta->received_ts);
    native_decoded_frame.SetDecodeStartTimestamp(meta->decode_start_ts);
    native_decoded_frame.SetCapturedTimestamp(meta->captured_ts);
    native_decoded_frame.SetDecodedTimestamp(clock_->CurrentTime());
    native_decoded_frame.SetNativeFrame(native_frame->Descriptor());
#ifdef SAVE_DECODED_NV12_STREAM
    if (file_nv12_) {
      fwrite(native_frame->Data(), 1, native_frame->Size(), file_nv12_);
    }
#endif
    on_receive_decoded_frame(&native_decoded_frame);
    native_frame->Release();
    return 0;
  }
#endif

  if (!decoded_frame_) {
    decoded_frame_ = new DecodedFrame(nv12_frame_size_,
                                      frame_width_, frame_height_);
  }
  uint8_t* dst_nv12 = decoded_frame_->EnsureWritableBuffer(nv12_frame_size_);
  if (!dst_nv12) {
    return -1;
  }

  const int conversion_result = libyuv::I420ToNV12(
      static_cast<const uint8_t*>(dav1d_picture.data[0]),
      static_cast<int>(dav1d_picture.stride[0]),
      static_cast<const uint8_t*>(dav1d_picture.data[1]),
      static_cast<int>(dav1d_picture.stride[1]),
      static_cast<const uint8_t*>(dav1d_picture.data[2]),
      static_cast<int>(dav1d_picture.stride[1]),
      dst_nv12, static_cast<int>(frame_width_),
      dst_nv12 + static_cast<size_t>(frame_width_) * frame_height_,
      static_cast<int>(frame_width_), static_cast<int>(frame_width_),
      static_cast<int>(frame_height_));
  if (conversion_result != 0) {
    decoded_frame_->SetSize(0);
    LOG_ERROR("dav1d I420 to NV12 conversion failed, ret {}", conversion_result);
    return -1;
  }

  // A smaller frame may reuse a larger allocation after a resolution change.
  // Publish only the decoded pixels, never the allocation's stale tail.
  color.Normalize(dst_nv12, frame_width_, frame_height_);
  decoded_frame_->SetSize(nv12_frame_size_);
  decoded_frame_->SetWidth(frame_width_);
  decoded_frame_->SetHeight(frame_height_);
  decoded_frame_->SetDecodedWidth(frame_width_);
  decoded_frame_->SetDecodedHeight(frame_height_);
  decoded_frame_->SetReceivedTimestamp(meta->received_ts);
  decoded_frame_->SetDecodeStartTimestamp(meta->decode_start_ts);
  decoded_frame_->SetCapturedTimestamp(meta->captured_ts);
  decoded_frame_->SetDecodedTimestamp(clock_->CurrentTime());
#ifdef SAVE_DECODED_NV12_STREAM
  fwrite((unsigned char*)decoded_frame_->Buffer(), 1, decoded_frame_->Size(),
         file_nv12_);
#endif
  on_receive_decoded_frame(decoded_frame_);
  return 0;
}

int Dav1dAv1Decoder::Decode(
    std::unique_ptr<ReceivedFrame> received_frame,
    std::function<void(const DecodedFrame*)> on_receive_decoded_frame) {
  if (!received_frame || !context_ || !received_frame->Buffer() ||
      received_frame->Size() == 0) {
    return -1;
  }
  const uint8_t* data = received_frame->Buffer();
  const size_t size = received_frame->Size();
  const int64_t meta_id = ++next_frame_id_;
  const FrameMeta current_meta{meta_id, received_frame->Width(),
                               received_frame->Height(),
                               received_frame->ReceivedTimestamp(),
                               received_frame->DecodeStartTimestamp(),
                               received_frame->CapturedTimestamp()};
  meta_ring_[static_cast<size_t>(meta_id) & (kMetaRingSize - 1)] = current_meta;

#ifdef SAVE_RECEIVED_AV1_STREAM
  fwrite((unsigned char*)data, 1, size, file_av1_);
#endif

  ScopedDav1dData scoped_dav1d_data;
  Dav1dData& dav1d_data = scoped_dav1d_data.Data();
  ReceivedFrame* raw_frame = received_frame.get();
  const int wrap_result = dav1d_data_wrap(
      &dav1d_data, data, size,
      /*free_callback=*/&FreeReceivedFrameCallback,
      /*cookie=*/raw_frame);
  if (wrap_result != 0) {
    LOG_ERROR("Dav1d AV1 input wrap failed, error={}", wrap_result);
    return -1;
  }
  // dav1d_data now owns raw_frame and frees it via FreeReceivedFrameCallback.
  received_frame.release();
  dav1d_data.m.timestamp = meta_id;

  bool emitted_any = false;
  while (dav1d_data.sz > 0) {
    const int send_res = dav1d_send_data(context_, &dav1d_data);
    if (send_res < 0 && send_res != DAV1D_ERR(EAGAIN)) {
      LOG_ERROR("Dav1dAv1Decoder::Decode decoding failed with error code {}",
                send_res);
      return -1;
    }

    bool drained_this_iter = false;
    while (true) {
      ScopedDav1dPicture scoped_dav1d_picture;
      Dav1dPicture& dav1d_picture = scoped_dav1d_picture.Picture();
      const int get_res = dav1d_get_picture(context_, &dav1d_picture);
      if (get_res == DAV1D_ERR(EAGAIN)) {
        break;
      }
      if (get_res < 0) {
        LOG_ERROR(
            "Dav1dAv1Decoder::Decode dav1d_get_picture failed with error {}",
            get_res);
        return -1;
      }
      if (EmitPicture(dav1d_picture, current_meta, on_receive_decoded_frame) !=
          0) {
        return -1;
      }
      drained_this_iter = true;
      emitted_any = true;
    }

    if (send_res == DAV1D_ERR(EAGAIN) && !drained_this_iter) {
      LOG_ERROR("Dav1dAv1Decoder::Decode stalled on EAGAIN");
      return -1;
    }
  }

  return emitted_any ? 0 : -2;
}
}  // namespace minirtc
