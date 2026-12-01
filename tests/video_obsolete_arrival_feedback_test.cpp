// SPDX-License-Identifier: LGPL-3.0-only
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <set>
#include <utility>

#include "congestion_control_feedback.h"
#include "rtp_video_receiver.h"

using namespace minirtc;

int main() {
  using Feedback = webrtc::rtcp::CongestionControlFeedback;
  std::mutex mutex;
  std::condition_variable changed;
  std::set<std::pair<uint32_t, uint16_t>> received;
  unsigned frames = 0;
  constexpr uint8_t media = 1, auxiliary = 2;
  RtpVideoReceiver receiver(std::make_shared<SystemClock>());
  receiver.SetMediaConfig(media, auxiliary, rtp::H265);
  receiver.SetVideoJitterBufferDisabled(true);
  receiver.SetOnReceiveCompleteFrame([&](std::unique_ptr<ReceivedFrame>) {
    std::lock_guard lock(mutex);
    ++frames;
    changed.notify_all();
  });
  receiver.SetSendDataFunc([&](const char* data, size_t size) {
    const uint8_t* bytes = reinterpret_cast<const uint8_t*>(data);
    RtcpCommonHeader header;
    while (size && header.Parse(bytes, size)) {
      if (header.type() == Feedback::kPacketType &&
          header.fmt() == Feedback::kFeedbackMessageType) {
        Feedback report;
        if (!report.Parse(header)) return -1;
        std::lock_guard lock(mutex);
        for (const auto& p : report.packets()) {
          if (p.arrival_time_offset.IsFinite()) received.emplace(p.ssrc, p.sequence_number);
        }
        changed.notify_all();
      }
      size -= header.packet_size();
      bytes = header.NextPacket();
    }
    return 0;
  });
  const auto send = [&](uint8_t ssrc, uint8_t seq, uint16_t timestamp,
                        uint8_t payload_type, bool marker, uint8_t payload) {
    const uint8_t bytes[] = {0x80, static_cast<uint8_t>((marker ? 0x80 : 0) | payload_type),
        0, seq, 0, 0, static_cast<uint8_t>(timestamp >> 8), static_cast<uint8_t>(timestamp),
        0, 0, 0, ssrc, payload, 1, 0x42};
    RtpPacket packet;
    if (!packet.Build(bytes, sizeof(bytes))) return false;
    receiver.InsertRtpPacket(packet);
    return true;
  };
  const auto keyframe = [&](uint8_t seq, uint16_t timestamp) {
    return send(media, seq, timestamp, rtp::H265, false, 35 << 1) &&
           send(media, seq + 1, timestamp, rtp::H265, true, 19 << 1);
  };
  const auto wait_for = [&](const auto& condition) {
    std::unique_lock lock(mutex);
    return changed.wait_for(lock, std::chrono::seconds(2), condition);
  };
  if (!keyframe(10, 1500) || !keyframe(14, 4500)) return 1;
  receiver.Start();
  if (!wait_for([&] { return frames == 2 && received.count({media, 15}); })) {
    std::fputs("later keyframe was not delivered and acknowledged\n", stderr);
    return 1;
  }
  // 12 arrives after its frame was abandoned, 13 stays missing. The repair
  // packet arrives on the negotiated auxiliary SSRC without a local FEC decoder.
  if (!send(media, 12, 3000, rtp::H265, true, 1 << 1) ||
      !send(auxiliary, 21, 3000, rtp::PAYLOAD_TYPE::RS_FEC, false, 0x4d)) return 1;
  if (!wait_for([&] { return received.count({media, 12}) && received.count({auxiliary, 21}); })) {
    std::fputs("transport feedback omitted a delivered late or repair packet\n", stderr);
    return 1;
  }
  receiver.Stop();
  std::lock_guard lock(mutex);
  if (frames != 2 || received.count({media, 13})) {
    std::fputs("obsolete media was presented or a missing packet acknowledged\n", stderr);
    return 1;
  }
  std::puts("video_obsolete_arrival_feedback_test: passed");
}
