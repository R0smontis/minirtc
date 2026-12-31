/*
 * @Author: DI JUNKUN
 * @Date: 2025-05-14
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _MEDIA_CODEC_H_
#define _MEDIA_CODEC_H_

#include <stdio.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include "audio_frame.h"
#include "clock/system_clock.h"
#include "decoded_frame.h"
#include "encoded_frame.h"
#include "log.h"
#include "media_codec.h"
#include "minirtc.h"
#include "raw_frame.h"
#include "received_frame.h"
#include "bitrate_limits.h"

#define MINIRTC_INIT_WIDTH 1920
#define MINIRTC_INIT_HEIGHT 1080
#define MINIRTC_INIT_BITRATE 1'000'000
#define MINIRTC_MIN_BITRATE 1'000'000
#define MINIRTC_AVERAGE_BITRATE 2'500'000
#define MINIRTC_MIN_FRAME_RATE 15
#define MINIRTC_MAX_FRAME_RATE 144
#define MINIRTC_KEY_FRAME_INTERVAL 3000
#define MINIRTC_MAX_PAYLOAD_SIZE 1150

namespace minirtc {

using EncodedAudioCallback =
    std::function<int(char* encoded_audio_buffer, size_t size,
                      uint32_t samples_per_channel)>;

using VideoCodecType = MiniRtcVideoCodec;

// Supported capture/encode frame-rate tiers, in ascending order. Wire settings
// and encoder configuration normalize to one of these values; 30/60 remain the
// only tiers a legacy peer understands.
inline constexpr int kVideoFrameRateTiers[] = {30, 60, 90, 120, 144};
inline constexpr int kVideoFrameRateTierCount =
    sizeof(kVideoFrameRateTiers) / sizeof(kVideoFrameRateTiers[0]);

// Map an arbitrary requested frame rate to the nearest supported tier within
// [30, MINIRTC_MAX_FRAME_RATE]; values below 30 clamp to 30. This replaces the
// legacy binary normalization (30 or 60): the wire only ever carries exact
// tiers, so the low-end clamp only affects out-of-range configuration input.
inline int NormalizeVideoFrameRateTier(int frame_rate) {
  if (frame_rate <= 30) return 30;
  int best = kVideoFrameRateTiers[1];
  int best_distance = frame_rate - best;
  for (int index = 2; index < kVideoFrameRateTierCount; ++index) {
    const int tier = kVideoFrameRateTiers[index];
    const int distance =
        frame_rate >= tier ? frame_rate - tier : tier - frame_rate;
    // Prefer the higher tier on an exact midpoint; high-frame-rate requests
    // should not silently fall back to a slower cadence.
    if (distance < best_distance ||
        (distance == best_distance && tier > best)) {
      best = tier;
      best_distance = distance;
    }
  }
  return best;
}

inline constexpr int kMinCustomVideoFrameRate = 15;
inline constexpr int kMaxCustomVideoFrameRate = 240;

// True when the frame rate is one of the supported fixed tiers.
inline bool IsValidVideoFrameRate(int frame_rate) {
  for (int index = 0; index < kVideoFrameRateTierCount; ++index)
    if (kVideoFrameRateTiers[index] == frame_rate) return true;
  return false;
}

// True when the frame rate is within the supported custom FPS range (15..240).
inline bool IsValidCustomVideoFrameRate(int frame_rate) {
  return frame_rate >= kMinCustomVideoFrameRate &&
         frame_rate <= kMaxCustomVideoFrameRate;
}

// Human-readable wire codec family for session observability lines.
inline const char* VideoCodecTypeName(VideoCodecType type) {
  switch (type) {
    case VideoCodecType::H264:
      return "H264";
    case VideoCodecType::AV1:
      return "AV1";
    case VideoCodecType::H265:
      return "H265";
  }
  return "unknown";
}

class MediaCodecConfig {
 public:
  MediaCodecConfig()
      : init_width(MINIRTC_INIT_WIDTH),
        init_height(MINIRTC_INIT_HEIGHT),
        init_bitrate(MINIRTC_INIT_BITRATE),
        min_bitrate(MINIRTC_MIN_BITRATE),
        average_bitrate(MINIRTC_AVERAGE_BITRATE),
        max_bitrate(MaxEncoderBitrateCap()),
        min_frame_rate(MINIRTC_MIN_FRAME_RATE),
        max_frame_rate(MINIRTC_MAX_FRAME_RATE),
        key_frame_interval(MINIRTC_KEY_FRAME_INTERVAL),
        max_payload_size(MINIRTC_MAX_PAYLOAD_SIZE),
        video_content_type(MiniRtcVideoContentType::ScreenContent),
        video_degradation_preference(
            MiniRtcVideoDegradationPreference::MaintainResolution) {}
  ~MediaCodecConfig() {}

  bool UseDesktopRealtimeRateControl() const {
    return desktop_realtime_rate_control &&
           video_content_type == MiniRtcVideoContentType::ScreenContent;
  }

  bool desktop_realtime_rate_control = true;
  // Opus in-band FEC. Every MiniRTC SDP (offer and answer alike) already
  // declares useinbandfec=1 unconditionally — ice_transport.cpp:1243,1293 —
  // and the encoder side only activates when the remote section also carries
  // it (SetFecEnabled(video, audio) at ice_transport.cpp:1601-1606 via
  // SupportsOpusFec), which makes the negotiation symmetric and correct per
  // RFC 7587. Decoders need no opt-in: opus_decode(..., decode_fec=1) simply
  // exploits LBRR data when present and transparently falls back to PLC when
  // absent, so a stock peer decoding our FEC-carrying stream is unaffected.
  // The default stays false: enabling it doubles the encoder bitrate of the
  // mono legacy configuration and the loss-recovery benefit only
  // materializes when the remote end is a jitter-buffered MiniRTC peer.
  bool audio_fec_enabled = false;
  // Opus channel count and bitrate negotiated through the
  // a=x-minirtc-audio-stereo SDP capability (ice_utils.h). Both peers
  // advertising it selects 48 kHz stereo at 96 kbps with
  // OPUS_APPLICATION_AUDIO; a legacy peer without the attribute keeps the
  // original mono VOIP shape, so negotiation is 100% backward compatible.
  // The encoder/decoder constructors receive the negotiated channel count;
  // audio_bitrate feeds the encoder's OPUS_SET_BITRATE.
  int audio_channels = 1;
  int audio_bitrate = 32000;
  // Negotiated chroma subsampling for HEVC encoding. Yuv444 is set only after
  // every gate passes (local opt-in, remote SDP advertisement, H.265 codec);
  // hardware encoders must verify the emitted SPS chroma_format_idc at
  // runtime and report the effective value — profile acceptance alone is
  // meaningless because VideoToolbox silently falls back to 4:2:0.
  MiniRtcVideoChromaFormat video_chroma_format = MiniRtcVideoChromaFormat::Yuv420;
  // Encode a PQ source as Main10 instead of the negotiated SDR 4:2:0 codec.
  bool hdr_main10 = false;
  // Keep the desktop NVENC VBV small when the send path has limited burst room.
  bool limit_desktop_hevc_bursts = false;
  int init_width;
  int init_height;
  int init_bitrate;
  int min_bitrate;
  int average_bitrate;
  int max_bitrate;
  int min_frame_rate;
  int max_frame_rate;
  int key_frame_interval;
  int max_payload_size;
  MiniRtcVideoContentType video_content_type;
  MiniRtcVideoDegradationPreference video_degradation_preference;
};

class MediaCodec {
 public:
  MediaCodec() {}
  virtual ~MediaCodec() {}

 public:
  virtual int Init() {
    LOG_INFO("Not implemented");
    return 0;
  }

  virtual int Init(const MediaCodecConfig& config) {
    LOG_INFO("Not implemented");
    return 0;
  }

  virtual int Encode(
      const RawFrame& raw_frame,
      std::function<int(const EncodedFrame& encoded_frame)> on_encoded_image) {
    // Video encoders that rebuild themselves when the input dimensions change
    // must guarantee that the first frame emitted at the new resolution is a
    // key frame carrying the codec configuration needed by the decoder.
    LOG_INFO("Not implemented");
    return 0;
  }

  virtual int Decode(
      std::unique_ptr<ReceivedFrame> received_frame,
      std::function<void(const DecodedFrame*)> on_receive_decoded_frame) {
    LOG_INFO("Not implemented");
    return 0;
  }

  // Only asynchronous decoders with a ready session opt in. The query is a
  // snapshot; TryDecodeInline rechecks and submits atomically with respect to
  // session changes. nullopt leaves frame and callback untouched for the
  // decode queue; an engaged result is the ordinary Decode status.
  virtual bool CanDecodeInline(const ReceivedFrame&) const { return false; }
  virtual std::optional<int> TryDecodeInline(
      const ReceivedFrame&, std::function<void(const DecodedFrame*)>&) {
    return std::nullopt;
  }

  virtual int Encode(const uint8_t* data, size_t size,
                     EncodedAudioCallback on_encoded_audio_buffer) {
    LOG_INFO("Not implemented");
    return 0;
  }

  virtual int Decode(
      const uint8_t* data, size_t size,
      std::function<void(uint8_t*, int)> on_receive_decoded_frame) {
    LOG_INFO("Not implemented");
    return 0;
  }

  // Invoked on the decode queue before a fresh keyframe if outstanding
  // asynchronous submissions stopped completing.
  virtual void RecoverAtKeyFrame() {}

  virtual int ForceIdr() { return 0; }

  // One-shot quality refinement request issued when screen motion has just
  // settled (ZeroHzFrameDetector::Verdict::kQualityRefresh). The encoder
  // should encode the NEXT admitted frame as a high-budget delta frame —
  // never an IDR — so the static text/UI the user stopped to read converges
  // to near-lossless sharpness at a fraction of the keyframe byte cost, then
  // restore normal rate control on subsequent motion. The default no-op is
  // correct for encoders without runtime quality control; the transport
  // treats this purely as a hint.
  virtual void RequestQualityRefresh() {}

  // Applied on the encode queue. Codecs without seamless reconfiguration
  // leave their existing rate control unchanged.
  virtual void SetDesktopHevcBurstLimit(bool enabled) { (void)enabled; }
  virtual int SetTargetBitrate(int bitrate) { return 0; }
  virtual void SetMaxBitrate(int max_bitrate) { (void)max_bitrate; }
  // Keep encoder rate control aligned with admission when a transport adapts
  // FPS. Unsupported encoders retain their configured rate.
  virtual int SetTargetFrameRate(int frame_rate) { return -1; }

  // Advisory rate of frames actually admitted to Encode(), independent of the
  // configured capture ceiling. Implementations must not rebuild their codec
  // for routine measurement updates. Unsupported encoders keep their settings.
  virtual bool SupportsInputFrameRateUpdates() const { return false; }
  virtual int SetInputFrameRate(int frame_rate) { return -1; }

  virtual bool SupportsDynamicEncodingSpeedPriority() const { return false; }

  virtual bool SupportsNativeFrameInput(
      MiniRtcNativeVideoFrameType frame_type) const {
    (void)frame_type;
    return false;
  }

  // Frames submitted to an asynchronous encoder whose output callback has not
  // fired yet. Only encoders that complete frames on a thread other than the
  // Encode() caller can have work in flight; the transport uses this to bound
  // how deep frames may pile inside the hardware pipeline so capture latency
  // stays bounded. The default of zero is correct for every synchronous
  // encoder: Encode() there invokes the output callback (or drops the frame)
  // before returning, so nothing is ever in flight and admission is never
  // gated — identical behaviour to before this hook existed. Must be safe to
  // call from the capture thread while Encode() runs on the encode queue.
  virtual int FramesInFlight() const { return 0; }

  // Hardware encoders that can separate their internal stages report how long
  // the last Encode() spent copying the frame into device memory and in the
  // encoder call itself. Everything else returns false, which keeps the caller
  // from attributing the whole call to one stage. Not part of the render or
  // media contract: diagnostics only, no behaviour depends on it.
  virtual bool GetLastEncodeStageTimingUs(int64_t* upload_us,
                                          int64_t* submit_us) const {
    (void)upload_us;
    (void)submit_us;
    return false;
  }

  virtual int SetPrioritizeEncodingSpeedOverQuality(bool prioritize_speed) {
    return -1;
  }

  virtual int GetResolution(int* width, int* height) const { return 0; }

  virtual std::string GetEncoderName() const { return ""; }

  virtual std::string GetDecoderName() const { return ""; }

  // Called from an output callback on sustained encoder admission drops. Only
  // signal here: a hardware session must be reconfigured on its encode queue.
  virtual void NotifyEncoderOverload() {}
};
}  // namespace minirtc

#endif
