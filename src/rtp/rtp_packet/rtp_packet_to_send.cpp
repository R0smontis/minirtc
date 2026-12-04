/*
 *  Copyright (c) 2018 The WebRTC project authors. All Rights Reserved.
 *
 *  Use of this source code is governed by a BSD-style license
 *  that can be found in the LICENSE file in the root of the source
 *  tree. An additional intellectual property rights grant can be found
 *  in the file PATENTS.  All contributing project authors may
 *  be found in the AUTHORS file in the root of the source tree.
 */

#include "rtp_packet_to_send.h"

#include <cstdint>

namespace minirtc {
namespace webrtc {

RtpPacketToSend::RtpPacketToSend() {}
RtpPacketToSend::RtpPacketToSend(size_t capacity) : RtpPacket(capacity) {}
RtpPacketToSend::RtpPacketToSend(const RtpPacketToSend& packet) = default;
RtpPacketToSend::RtpPacketToSend(RtpPacketToSend&& packet) = default;

RtpPacketToSend& RtpPacketToSend::operator=(const RtpPacketToSend& packet) =
    default;
RtpPacketToSend& RtpPacketToSend::operator=(RtpPacketToSend&& packet) = default;

RtpPacketToSend::~RtpPacketToSend() = default;

void RtpPacketToSend::set_packet_type(RtpPacketMediaType type) {
  if (packet_type_ == RtpPacketMediaType::kAudio) {
    original_packet_type_ = OriginalType::kAudio;
  } else if (packet_type_ == RtpPacketMediaType::kVideo) {
    original_packet_type_ = OriginalType::kVideo;
  }
  packet_type_ = type;
}

bool RtpPacketToSend::BuildRtxPacket() {
  if (!retransmitted_sequence_number_.has_value()) {
    return false;
  }

  const uint8_t version = Version();
  const uint8_t has_padding = HasPadding();
  const uint8_t has_extension = HasExtension();
  const std::vector<uint32_t> csrcs = Csrcs();
  const uint8_t csrc_count = static_cast<uint8_t>(csrcs.size());
  const bool marker = Marker();
  const uint8_t payload_type = PayloadType();
  const uint16_t sequence_number = SequenceNumber();
  const uint32_t ssrc = Ssrc();
  const uint32_t timestamp = Timestamp();
  const CopyOnWriteBuffer original_buffer = Buffer();
  const size_t original_header_size = HeaderSize();
  const uint8_t* payload = Payload();
  const size_t payload_size = PayloadSize();
  const uint16_t osn = retransmitted_sequence_number_.value();

  size_t ext_size = 0;
  size_t extension_offset = kFixedHeaderSize + csrc_count * 4;
  if (has_extension) {
    if (extension_offset > original_header_size ||
        original_header_size > original_buffer.size()) {
      return false;
    }
    ext_size = original_header_size - extension_offset;
  }

  const size_t total_size =
      kFixedHeaderSize + static_cast<size_t>(csrc_count) * 4 + ext_size + 2 +
      payload_size;
  CopyOnWriteBuffer wire(total_size, total_size + 16);
  uint8_t* dst = wire.MutableData();
  dst[0] = static_cast<uint8_t>((version << 6) | (has_padding << 5) |
                                (has_extension << 4) | csrc_count);
  dst[1] = static_cast<uint8_t>((marker << 7) | payload_type);
  dst[2] = static_cast<uint8_t>((sequence_number >> 8) & 0xFF);
  dst[3] = static_cast<uint8_t>(sequence_number & 0xFF);
  dst[4] = static_cast<uint8_t>((timestamp >> 24) & 0xFF);
  dst[5] = static_cast<uint8_t>((timestamp >> 16) & 0xFF);
  dst[6] = static_cast<uint8_t>((timestamp >> 8) & 0xFF);
  dst[7] = static_cast<uint8_t>(timestamp & 0xFF);
  dst[8] = static_cast<uint8_t>((ssrc >> 24) & 0xFF);
  dst[9] = static_cast<uint8_t>((ssrc >> 16) & 0xFF);
  dst[10] = static_cast<uint8_t>((ssrc >> 8) & 0xFF);
  dst[11] = static_cast<uint8_t>(ssrc & 0xFF);
  size_t pos = kFixedHeaderSize;

  for (uint32_t index = 0; index < csrc_count; ++index) {
    const uint32_t csrc = csrcs[index];
    dst[pos++] = static_cast<uint8_t>((csrc >> 24) & 0xFF);
    dst[pos++] = static_cast<uint8_t>((csrc >> 16) & 0xFF);
    dst[pos++] = static_cast<uint8_t>((csrc >> 8) & 0xFF);
    dst[pos++] = static_cast<uint8_t>(csrc & 0xFF);
  }

  if (ext_size > 0) {
    std::memcpy(dst + pos, original_buffer.data() + extension_offset, ext_size);
    pos += ext_size;
  }

  dst[pos++] = static_cast<uint8_t>((osn >> 8) & 0xFF);
  dst[pos++] = static_cast<uint8_t>(osn & 0xFF);
  if (payload_size > 0) {
    std::memcpy(dst + pos, payload, payload_size);
  }

  return Build(std::move(wire));
}

}  // namespace webrtc
}  // namespace minirtc