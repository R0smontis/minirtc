#include "audio_encoder.h"

#include <chrono>
#include <cstdlib>
#include <cstring>

#include "log.h"

#define MAX_PACKET_SIZE 4000

namespace minirtc {

AudioEncoder::AudioEncoder(int sample_rate, int channel_num, int frame_size)
    : sample_rate_(sample_rate),
      channel_num_(channel_num),
      frame_size_(frame_size) {}

AudioEncoder::~AudioEncoder() {
  if (opus_encoder_) {
    opus_encoder_destroy(opus_encoder_);
    opus_encoder_ = nullptr;
  }
}

int AudioEncoder::Init(const MediaCodecConfig& config) {
  if (opus_encoder_) {
    opus_encoder_destroy(opus_encoder_);
    opus_encoder_ = nullptr;
  }
  int err;
  // Stereo is negotiated through a=x-minirtc-audio-stereo and uses
  // OPUS_APPLICATION_AUDIO at the negotiated bitrate (96 kbps default) for
  // fullband music-quality capture of desktop audio. Mono keeps the legacy
  // OPUS_APPLICATION_VOIP shape so legacy peers decode identically.
  const int application = channel_num_ == 2 ? OPUS_APPLICATION_AUDIO
                                            : OPUS_APPLICATION_VOIP;
  opus_encoder_ = opus_encoder_create(sample_rate_, channel_num_, application,
                                      &err);
  if (err != OPUS_OK || opus_encoder_ == nullptr) {
    LOG_ERROR("Create opus encoder failed: {}", opus_strerror(err));
    return -1;
  }

  // DTX discontinuous transmission: silence stretches emit a bare skeleton
  // of packets instead of full-rate noise, saving the entire audio bitrate
  // of muted desktops. Applies to both mono and stereo. With 10 ms frames
  // Opus engages DTX cleanly (measured in the stereo round-trip test: an
  // active stereo frame costs ~120 bytes while a DTX silence frame costs
  // 3 bytes after the codec's transition window).
  const int bitrate = config.audio_bitrate > 0
                          ? config.audio_bitrate
                          : (channel_num_ == 2 ? 96000 : 32000);
  if (opus_encoder_ctl(opus_encoder_, OPUS_SET_LSB_DEPTH(16)) != OPUS_OK ||
      opus_encoder_ctl(opus_encoder_, OPUS_SET_EXPERT_FRAME_DURATION(
                                          OPUS_FRAMESIZE_10_MS)) != OPUS_OK ||
      opus_encoder_ctl(opus_encoder_, OPUS_SET_DTX(1)) != OPUS_OK ||
      opus_encoder_ctl(opus_encoder_, OPUS_SET_BITRATE(bitrate)) != OPUS_OK ||
      opus_encoder_ctl(opus_encoder_,
                       OPUS_SET_INBAND_FEC(config.audio_fec_enabled ? 1 : 0)) !=
          OPUS_OK ||
      opus_encoder_ctl(opus_encoder_, OPUS_SET_PACKET_LOSS_PERC(
                                          config.audio_fec_enabled ? 10 : 0)) !=
          OPUS_OK) {
    LOG_ERROR("Failed configuring Opus bitrate/DTX/FEC/frame duration");
    opus_encoder_destroy(opus_encoder_);
    opus_encoder_ = nullptr;
    return -1;
  }

  return 0;
}

int AudioEncoder::Encode(
    const uint8_t* data, size_t size,
    EncodedAudioCallback on_encoded_audio_buffer) {
  if (!data || size == 0 || !on_encoded_audio_buffer) {
    return -1;
  }

  if (!opus_encoder_) {
    LOG_ERROR("Opus encoder not initialized");
    return -1;
  }

  // Input may be mono (frame_size_ * 1ch) or stereo (frame_size_ * 2ch)
  // regardless of the encoder's own channel count:
  //   stereo encoder + stereo input — the production path.
  //   mono encoder + stereo input — fan-out to a legacy mono peer; downmix
  //     in place so host capture can stay stereo for every session.
  //   mono encoder + mono input — the original legacy path.
  const int input_channels =
      static_cast<int>(size) / (2 * frame_size_) == 2 &&
              static_cast<int>(size) % (2 * frame_size_) == 0
          ? 2
          : 1;
  const int input_samples_per_channel =
      static_cast<int>(size) / (2 * input_channels);
  if (input_samples_per_channel != frame_size_) {
    LOG_ERROR(
        "Input frame size mismatch: expected {} samples per channel, got {}",
        frame_size_, input_samples_per_channel);
    return -1;
  }

  const opus_int16* encode_input = reinterpret_cast<const opus_int16*>(data);
  if (input_channels == 2 && channel_num_ == 1) {
    // Stereo input into a mono encoder: symmetric average. The fan-out case
    // dominates mixed-peer sessions, so the scratch is reused across frames
    // instead of allocating per frame.
    downmix_scratch_.resize(frame_size_);
    for (int i = 0; i < frame_size_; ++i) {
      const int32_t left = encode_input[2 * i];
      const int32_t right = encode_input[2 * i + 1];
      downmix_scratch_[i] = static_cast<opus_int16>((left + right) / 2);
    }
    encode_input = downmix_scratch_.data();
  } else if (input_channels != channel_num_) {
    LOG_ERROR("Input channel count {} does not match encoder channels {}",
              input_channels, channel_num_);
    return -1;
  }

  // Local output buffer (thread-safe)
  unsigned char out_data[MAX_PACKET_SIZE] = {0};

  int ret = opus_encode(opus_encoder_, encode_input, frame_size_, out_data,
                        MAX_PACKET_SIZE);
  if (ret < 0) {
    LOG_ERROR("Opus encode failed: {}", opus_strerror(ret));
    return -1;
  }

  return on_encoded_audio_buffer(reinterpret_cast<char*>(out_data), ret,
                                 input_samples_per_channel);
}
}  // namespace minirtc
