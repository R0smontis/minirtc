/*
 * @Author: DI JUNKUN
 * @Date: 2025-05-20
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_TOOLBOX_ENCODER_H_
#define _VIDEO_TOOLBOX_ENCODER_H_

#include <VideoToolbox/VideoToolbox.h>

#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "media_codec.h"

namespace minirtc {

class VideoToolboxEncoder : public MediaCodec {
 public:
  explicit VideoToolboxEncoder(std::shared_ptr<SystemClock> clock,
                               VideoCodecType codec = VideoCodecType::H264);
  virtual ~VideoToolboxEncoder();

#if TARGET_OS_OSX
  static bool IsHardwareHevcSupported();
  // Create, prepare, and immediately destroy a minimal hardware low-latency
  // compression session of the given codec, purely to absorb the one-time
  // VideoToolbox hardware-encoder cold start. The first hardware session in a
  // process costs a few hundred milliseconds while the encoder subsystem
  // spins up; every later session — at any resolution or bitrate — reuses the
  // warm pipeline and costs under a millisecond. Running this once, ahead of
  // the first real encode, keeps that cold start off the first-frame critical
  // path. It allocates no persistent resource and fails silently: encoding is
  // unaffected either way.
  static void PrimeHardwareEncoder(VideoCodecType codec);
#endif

  int Init(const MediaCodecConfig& config) override;

  int Encode(const RawFrame& raw_frame,
             std::function<int(const EncodedFrame&)> on_encoded_image) override;

  int ForceIdr() override;

  // Crisp static-frame refresh: pulse the encoder to high quality +
  // elevated bitrate budget for the next couple of frames when the zero-Hz
  // detector reports that motion has settled. The pulse never forces an
  // IDR — refinement rides ordinary P-frames.
  void RequestQualityRefresh() override;

  int SetTargetBitrate(int bitrate) override;
  void SetMaxBitrate(int max_bitrate) override;

  int SetTargetFrameRate(int frame_rate) override;

  bool SupportsDynamicEncodingSpeedPriority() const override;
  void NotifyEncoderOverload() override;

  bool SupportsNativeFrameInput(
      MiniRtcNativeVideoFrameType frame_type) const override {
    return frame_type == MiniRtcNativeVideoFrameCVPixelBuffer;
  }

  int SetPrioritizeEncodingSpeedOverQuality(
      bool prioritize_speed) override;

  int GetResolution(int* width, int* height) const override;

  int FramesInFlight() const override;

  std::string GetEncoderName() const override;

  // Read back the properties VideoToolbox actually applied to the live
  // compression session as a compact diagnostics string. This answers whether
  // two sessions configured through the same code path diverged inside the
  // hardware/driver (the resolution-throughput anomaly question); it never
  // mutates state. Returns an empty string when no session exists yet.
  std::string DumpSessionConfiguration() const;

 private:
  static void OutputCallback(void* outputCallbackRefCon,
                             void* sourceFrameRefCon, OSStatus status,
                             VTEncodeInfoFlags infoFlags,
                             CMSampleBufferRef sampleBuffer);

 private:
  std::shared_ptr<SystemClock> clock_;
  VTCompressionSessionRef encoding_session_ = nullptr;
  std::function<int(const EncodedFrame&)> on_encoded_image_cb_;

  int frame_width_ = 2880;
  int frame_height_ = 1800;
  int max_fps_ = 60;
  int target_bitrate_ = MINIRTC_AVERAGE_BITRATE;
  int key_frame_interval_ = 3000;

  bool force_idr_ = false;
  unsigned int seq_ = 0;

 private:
  class Impl;
  std::shared_ptr<Impl> impl_;
};
}  // namespace minirtc

#endif
