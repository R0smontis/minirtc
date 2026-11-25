#include "audio_decoder.h"

#include <limits>

#include "log.h"

namespace minirtc {
AudioDecoder::AudioDecoder(int rate, int channels, int frame_size)
    : sample_rate_(rate), channel_num_(channels), frame_size_(frame_size) {}
AudioDecoder::~AudioDecoder() {
  if (opus_decoder_) opus_decoder_destroy(opus_decoder_);
}
int AudioDecoder::Init() {
  if (opus_decoder_) opus_decoder_destroy(opus_decoder_);
  int error = OPUS_OK;
  opus_decoder_ = opus_decoder_create(sample_rate_, channel_num_, &error);
  if (error != OPUS_OK || !opus_decoder_) return -1;
  pcm_.resize(sample_rate_ * 120 / 1000 * channel_num_);
  recovery_stats_ = {};
  return 0;
}
int AudioDecoder::DecodeFrame(
    const uint8_t* data, size_t size, int samples, bool fec,
    const std::function<void(uint8_t*, int)>& on_frame) {
  if (!opus_decoder_ || !on_frame ||
      size > std::numeric_limits<opus_int32>::max() || samples <= 0 ||
      size_t(samples) * channel_num_ > pcm_.size())
    return -1;
  const int decoded =
      opus_decode(opus_decoder_, data, static_cast<opus_int32>(size),
                  pcm_.data(), samples, fec ? 1 : 0);
  if (decoded < 0) return -1;
  on_frame(reinterpret_cast<uint8_t*>(pcm_.data()),
           decoded * channel_num_ * sizeof(opus_int16));
  return 0;
}
int AudioDecoder::Decode(const uint8_t* data, size_t size,
                         std::function<void(uint8_t*, int)> on_frame) {
  if (!data || !size) return -1;
  return DecodeFrame(data, size, sample_rate_ * 120 / 1000, false, on_frame);
}
int AudioDecoder::DecodeNormal(
    const uint8_t* data, size_t size,
    std::function<void(uint8_t*, int)> on_frame) {
  if (!opus_decoder_ || !data || !size || !on_frame || size > 1275) return -1;
  const int samples = opus_packet_get_nb_samples(
      data, static_cast<opus_int32>(size), sample_rate_);
  if (samples <= 0 || samples > sample_rate_ * 120 / 1000) return -1;
  return DecodeFrame(data, size, samples, false, on_frame);
}

int AudioDecoder::DecodeLoss(
    bool fec, const uint8_t* fec_payload, size_t fec_payload_size,
    int frame_samples, std::function<void(uint8_t*, int)> on_frame) {
  if (!opus_decoder_ || !on_frame || frame_samples <= 0) return -1;
  if (fec) {
    if (!fec_payload || !fec_payload_size || fec_payload_size > 1275) return -1;
    ++recovery_stats_.fec_attempts;
    return DecodeFrame(fec_payload, fec_payload_size, frame_samples, true,
                       on_frame);
  }
  ++recovery_stats_.plc_frames;
  return DecodeFrame(nullptr, 0, frame_samples, false, on_frame);
}
}  // namespace minirtc
