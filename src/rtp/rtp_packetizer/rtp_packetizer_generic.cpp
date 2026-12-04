#include "rtp_packetizer_generic.h"

namespace minirtc {

RtpPacketizerGeneric::RtpPacketizerGeneric(uint32_t ssrc, uint32_t payload_type)
    : version_(kRtpVersion),
      has_padding_(false),
      has_extension_(false),
      csrc_count_(0),
      marker_(false),
      payload_type_(payload_type),
      sequence_number_(0),
      timestamp_(0),
      ssrc_(ssrc),
      profile_(0),
      extension_profile_(0),
      extension_len_(0),
      extension_data_(nullptr) {}

RtpPacketizerGeneric::~RtpPacketizerGeneric() {}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerGeneric::Build(
    uint8_t* payload, uint32_t payload_size, uint32_t rtp_timestamp,
    bool use_rtp_packet_to_send) {
  uint32_t last_packet_size = payload_size % MAX_NALU_LEN;
  uint32_t packet_num =
      payload_size / MAX_NALU_LEN + (last_packet_size ? 1 : 0);

  std::vector<std::unique_ptr<RtpPacket>> rtp_packets;
  rtp_packets.reserve(packet_num);

  for (uint32_t index = 0; index < packet_num; index++) {
    version_ = kRtpVersion;
    has_padding_ = false;
    has_extension_ = HasAbsoluteSendTimeExtension();
    csrc_count_ = 0;
    marker_ = index == packet_num - 1 ? 1 : 0;
    payload_type_ = rtp::PAYLOAD_TYPE(payload_type_);
    sequence_number_++;
    timestamp_ = rtp_timestamp;

    const size_t chunk_size =
        (index == packet_num - 1 && last_packet_size > 0) ? last_packet_size
                                                          : MAX_NALU_LEN;
    const size_t ext_size =
        has_extension_ ? AbsoluteSendTimeExtensionSize() : 0;
    const size_t total_size = kFixedHeaderSize + ext_size + chunk_size;
    CopyOnWriteBuffer wire(total_size, total_size + 16);
    uint8_t* dst = wire.MutableData();
    dst[0] = static_cast<uint8_t>((version_ << 6) | (has_padding_ << 5) |
                                  (has_extension_ << 4) | csrc_count_);
    dst[1] = static_cast<uint8_t>((marker_ << 7) | payload_type_);
    dst[2] = static_cast<uint8_t>((sequence_number_ >> 8) & 0xFF);
    dst[3] = static_cast<uint8_t>(sequence_number_ & 0xFF);
    dst[4] = static_cast<uint8_t>((timestamp_ >> 24) & 0xFF);
    dst[5] = static_cast<uint8_t>((timestamp_ >> 16) & 0xFF);
    dst[6] = static_cast<uint8_t>((timestamp_ >> 8) & 0xFF);
    dst[7] = static_cast<uint8_t>(timestamp_ & 0xFF);
    dst[8] = static_cast<uint8_t>((ssrc_ >> 24) & 0xFF);
    dst[9] = static_cast<uint8_t>((ssrc_ >> 16) & 0xFF);
    dst[10] = static_cast<uint8_t>((ssrc_ >> 8) & 0xFF);
    dst[11] = static_cast<uint8_t>(ssrc_ & 0xFF);
    size_t pos = kFixedHeaderSize;
    if (has_extension_) {
      pos += WriteAbsoluteSendTimeExtension(dst + pos);
    }
    if (chunk_size > 0) {
      std::memcpy(dst + pos, payload, chunk_size);
    }

    if (use_rtp_packet_to_send) {
      auto rtp_packet = std::make_unique<webrtc::RtpPacketToSend>();
      rtp_packet->Build(std::move(wire));
      rtp_packets.emplace_back(std::move(rtp_packet));
    } else {
      auto rtp_packet = std::make_unique<RtpPacket>();
      rtp_packet->Build(std::move(wire));
      rtp_packets.emplace_back(std::move(rtp_packet));
    }
  }

  return rtp_packets;
}
}