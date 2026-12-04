#include "rtp_packetizer_av1.h"

#include "obu_parser.h"

namespace minirtc {
namespace {
using namespace obu;
}  // namespace

RtpPacketizerAv1::RtpPacketizerAv1(uint32_t ssrc)
    : version_(kRtpVersion),
      has_padding_(false),
      has_extension_(false),
      csrc_count_(0),
      marker_(false),
      payload_type_(rtp::PAYLOAD_TYPE::AV1),
      sequence_number_(0),
      timestamp_(0),
      ssrc_(ssrc),
      profile_(0),
      extension_profile_(0),
      extension_len_(0),
      extension_data_(nullptr) {}

RtpPacketizerAv1::~RtpPacketizerAv1() {}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerAv1::Build(
    uint8_t* payload, uint32_t payload_size, uint32_t rtp_timestamp,
    bool use_rtp_packet_to_send) {
  std::vector<std::unique_ptr<RtpPacket>> rtp_packets;
  if (max_payload_size_ > 0) {
    rtp_packets.reserve(payload_size / max_payload_size_ + 2);
  }
  std::vector<Obu> obus = ParseObus(payload, payload_size);
  has_extension_ = HasAbsoluteSendTimeExtension();
  const size_t ext_size = has_extension_ ? AbsoluteSendTimeExtensionSize() : 0;
  const uint32_t active_csrc_count =
      std::min<uint32_t>(csrc_count_, static_cast<uint32_t>(csrcs_.size()));
  const size_t header_size =
      kFixedHeaderSize + static_cast<size_t>(active_csrc_count) * 4 + ext_size;

  auto EmitPacket = [&](bool marker, uint8_t aggr_header, const uint8_t* data,
                        size_t data_size) {
    const size_t total_size = header_size + 1 + data_size;
    CopyOnWriteBuffer wire(total_size, total_size + 16);
    uint8_t* dst = wire.MutableData();
    dst[0] = static_cast<uint8_t>((kRtpVersion << 6) | (0 << 5) |
                                  (has_extension_ << 4) | 0);
    dst[1] =
        static_cast<uint8_t>((marker << 7) | rtp::PAYLOAD_TYPE(payload_type_));
    dst[2] = static_cast<uint8_t>((sequence_number_ >> 8) & 0xFF);
    dst[3] = static_cast<uint8_t>(sequence_number_ & 0xFF);
    dst[4] = static_cast<uint8_t>((rtp_timestamp >> 24) & 0xFF);
    dst[5] = static_cast<uint8_t>((rtp_timestamp >> 16) & 0xFF);
    dst[6] = static_cast<uint8_t>((rtp_timestamp >> 8) & 0xFF);
    dst[7] = static_cast<uint8_t>(rtp_timestamp & 0xFF);
    dst[8] = static_cast<uint8_t>((ssrc_ >> 24) & 0xFF);
    dst[9] = static_cast<uint8_t>((ssrc_ >> 16) & 0xFF);
    dst[10] = static_cast<uint8_t>((ssrc_ >> 8) & 0xFF);
    dst[11] = static_cast<uint8_t>(ssrc_ & 0xFF);
    size_t pos = kFixedHeaderSize;
    for (uint32_t i = 0; i < active_csrc_count; ++i) {
      const uint32_t csrc = csrcs_[i];
      dst[pos++] = static_cast<uint8_t>((csrc >> 24) & 0xFF);
      dst[pos++] = static_cast<uint8_t>((csrc >> 16) & 0xFF);
      dst[pos++] = static_cast<uint8_t>((csrc >> 8) & 0xFF);
      dst[pos++] = static_cast<uint8_t>(csrc & 0xFF);
    }
    if (has_extension_) {
      pos += WriteAbsoluteSendTimeExtension(dst + pos);
    }
    dst[pos++] = aggr_header;
    if (data_size > 0) {
      std::memcpy(dst + pos, data, data_size);
    }
    if (use_rtp_packet_to_send) {
      auto pkt = std::make_unique<webrtc::RtpPacketToSend>();
      pkt->Build(std::move(wire));
      rtp_packets.emplace_back(std::move(pkt));
    } else {
      auto pkt = std::make_unique<RtpPacket>();
      pkt->Build(std::move(wire));
      rtp_packets.emplace_back(std::move(pkt));
    }
  };

  for (size_t i = 0; i < obus.size(); ++i) {
    const auto& obu = obus[i];
    if (obu.size <= max_payload_size_) {
      ++sequence_number_;
      bool is_last = (i == (obus.size() - 1));
      int z = (i > 0) ? 1 : 0;
      int y = (!is_last) ? 1 : 0;
      int w = 1;
      // The receiver needs an explicit recovery point. A sequence-header OBU
      // alone is not a reliable keyframe signal, so mark the first packet from
      // the encoder-declared keyframe instead.
      int n = (current_frame_is_key_frame_ && i == 0) ? 1 : 0;
      SetAv1AggrHeader(z, y, w, n);
      EmitPacket(is_last, av1_aggr_header_, obu.payload.data(),
                 obu.payload.size());
    } else {
      size_t packet_num =
          (obu.size + max_payload_size_ - 1) / max_payload_size_;

      for (size_t j = 0; j < packet_num; ++j) {
        ++sequence_number_;
        bool is_last = (i == (obus.size() - 1)) && (j == (packet_num - 1));
        size_t offset = j * max_payload_size_;
        size_t size =
            j == (packet_num - 1) ? (obu.size - offset) : max_payload_size_;

        int z = (i > 0 || j > 0) ? 1 : 0;
        int y = (!is_last) ? 1 : 0;
        int w = 1;
        int n = (current_frame_is_key_frame_ && i == 0 && j == 0) ? 1 : 0;
        SetAv1AggrHeader(z, y, w, n);
        EmitPacket(is_last, av1_aggr_header_, obu.payload.data() + offset,
                   size);
      }
    }
  }

  return rtp_packets;
}

}  // namespace minirtc
