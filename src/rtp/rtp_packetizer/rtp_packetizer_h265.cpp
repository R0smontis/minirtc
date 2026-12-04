#include "rtp_packetizer_h265.h"

#include <algorithm>
#include <cstring>

#include "byte_io.h"

namespace minirtc {
namespace {

// Locate either Annex B start-code length. NVENC supplies one access unit.
const uint8_t* FindNal(const uint8_t* p, const uint8_t* end,
                       const uint8_t** start_code) {
  while (end - p >= 3) {
    const void* found = std::memchr(p, 0, static_cast<size_t>(end - p - 2));
    if (!found) break;
    p = static_cast<const uint8_t*>(found);
    if (p[1] == 0) {
      if (p[2] == 1) {
        *start_code = p;
        return p + 3;
      }
      if (end - p >= 4 && p[2] == 0 && p[3] == 1) {
        *start_code = p;
        return p + 4;
      }
    }
    ++p;
  }
  *start_code = end;
  return end;
}

}  // namespace

bool RtpPacketizerH265::AppendPacket(Packets& packets, uint32_t timestamp,
                                     bool to_send, bool marker, bool padding,
                                     const uint8_t* prefix, size_t prefix_size,
                                     const uint8_t* data, size_t size) {
  const bool has_ext = HasAbsoluteSendTimeExtension();
  const size_t ext_size = has_ext ? AbsoluteSendTimeExtensionSize() : 0;
  const size_t total_size = kFixedHeaderSize + ext_size + prefix_size + size;
  CopyOnWriteBuffer wire(total_size, total_size + 16);
  uint8_t* dst = wire.MutableData();
  dst[0] = static_cast<uint8_t>(0x80 | (padding ? 0x20 : 0) |
                                (has_ext ? 0x10 : 0));
  dst[1] = static_cast<uint8_t>((marker ? 0x80 : 0) |
                                (padding ? rtp::H265 - 1 : rtp::H265));
  ByteWriter<uint16_t>::WriteBigEndian(dst + 2, ++sequence_);
  ByteWriter<uint32_t>::WriteBigEndian(dst + 4, timestamp);
  ByteWriter<uint32_t>::WriteBigEndian(dst + 8, ssrc_);
  size_t pos = kFixedHeaderSize;
  if (has_ext) {
    pos += WriteAbsoluteSendTimeExtension(dst + pos);
  }
  if (prefix_size > 0) {
    std::memcpy(dst + pos, prefix, prefix_size);
    pos += prefix_size;
  }
  if (padding) {
    if (size > 0) {
      std::memset(dst + pos, 0, size);
      dst[pos + size - 1] = 1;
    }
  } else if (size > 0) {
    std::memcpy(dst + pos, data, size);
  }
  std::unique_ptr<RtpPacket> packet;
  if (to_send)
    packet = std::make_unique<webrtc::RtpPacketToSend>();
  else
    packet = std::make_unique<RtpPacket>();
  if (!packet->Build(std::move(wire))) return false;
  packets.push_back(std::move(packet));
  return true;
}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerH265::Build(
    uint8_t* frame, uint32_t size, uint32_t timestamp, bool to_send) {
  std::lock_guard<std::mutex> lock(mutex_);
  Packets packets;
  if (!frame || !size || max_payload_size_ <= 3) return packets;
  packets.reserve(size / max_payload_size_ + 4);
  const uint8_t* end = frame + size;
  const uint8_t* start_code;
  const uint8_t* nal = FindNal(frame, end, &start_code);
  while (nal < end) {
    const uint8_t* next = FindNal(nal, end, &start_code);
    const size_t length = start_code - nal;
    if (length < 3 || (nal[0] & 0x80) || !(nal[1] & 7)) return {};
    const uint8_t type = (nal[0] >> 1) & 63;
    if (type >= 48) return {};
    // An AUD makes the start unambiguous even if the previous frame was lost
    // or the marker packet arrives before the parameter sets.
    if (packets.empty() && type != 35) {
      constexpr uint8_t aud[] = {35 << 1, 1, 0x50};
      if (!AppendPacket(packets, timestamp, to_send, false, false, nullptr, 0,
                        aud, sizeof(aud)))
        return {};
    }
    // Some producers place their AUD after the parameter sets. The synthetic
    // leading AUD already delimits that access unit on the wire.
    if (type == 35 && !packets.empty()) {
      if (next == end) return {};
      nal = next;
      continue;
    }
    if (length <= max_payload_size_) {
      if (!AppendPacket(packets, timestamp, to_send, next == end, false,
                        nullptr, 0, nal, length))
        return {};
    } else {
      for (size_t offset = 2; offset < length;) {
        const size_t bytes =
            std::min<size_t>(length - offset, max_payload_size_ - 3);
        const bool last = offset + bytes == length;
        const uint8_t fu[] = {static_cast<uint8_t>((nal[0] & 0x81) | (49 << 1)),
                              nal[1],
                              static_cast<uint8_t>((offset == 2 ? 0x80 : 0) |
                                                   (last ? 0x40 : 0) | type)};
        if (!AppendPacket(packets, timestamp, to_send, last && next == end,
                          false, fu, sizeof(fu), nal + offset, bytes))
          return {};
        offset += bytes;
      }
    }
    nal = next;
  }
  return packets;
}

std::vector<std::unique_ptr<RtpPacket>> RtpPacketizerH265::BuildPadding(
    uint32_t size, uint32_t timestamp, bool to_send) {
  std::lock_guard<std::mutex> lock(mutex_);
  Packets packets;
  while (size) {
    const uint32_t bytes = std::min(size, max_payload_size_);
    if (!AppendPacket(packets, timestamp, to_send, false, true, nullptr, 0,
                      nullptr, bytes))
      return {};
    size -= bytes;
  }
  return packets;
}

}  // namespace minirtc
