/*
 * @Author: DI JUNKUN
 * @Date: 2023-11-24
 * Copyright (c) 2023 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _AUDIO_ENCODER_H_
#define _AUDIO_ENCODER_H_

#include <functional>
#include <vector>

#include "media_codec.h"
#include "opus/opus.h"

namespace minirtc {

class AudioEncoder : public MediaCodec {
 public:
  // channel_num is the negotiated encoder channel count (1 or 2). Encode()
  // additionally accepts stereo input when channel_num == 1 and downmixes
  // internally, so a host capturing stereo can fan out one capture to mixed
  // mono/stereo peers without reconfiguring capture per peer.
  AudioEncoder(int sample_rate, int channel_num, int frame_size);
  virtual ~AudioEncoder();

  int Init(const MediaCodecConfig& config) override;

  int Encode(const uint8_t* data, size_t size,
             EncodedAudioCallback on_encoded_audio_buffer) override;

  std::string GetEncoderName() const override { return "Opus"; }

  int Channels() const { return channel_num_; }

 private:
  OpusEncoder* opus_encoder_ = nullptr;
  int sample_rate_ = 48000;
  int channel_num_ = 1;
  int frame_size_ = 480;
  // Scratch for the stereo->mono downmix when the encoder is mono but the
  // input is stereo interleaved. Allocated lazily, reused across frames.
  std::vector<opus_int16> downmix_scratch_;
};
}  // namespace minirtc

#endif  // _AUDIO_ENCODER_H_
