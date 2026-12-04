
/*
 *  Copyright (c) 2024 The WebRTC project authors. All Rights Reserved.
 *
 *  Use of this source code is governed by a BSD-style license
 *  that can be found in the LICENSE file in the root of the source
 *  tree. An additional intellectual property rights grant can be found
 *  in the file PATENTS.  All contributing project authors may
 *  be found in the AUTHORS file in the root of the source tree.
 */

#include "congestion_control_feedback_tracker.h"

#include <algorithm>
#include <cstdint>
#include <tuple>
#include <vector>

#include "api/units/time_delta.h"
#include "api/units/timestamp.h"
#include "congestion_control_feedback.h"
#include "rtp_packet_received.h"

namespace minirtc {
namespace webrtc {

void CongestionControlFeedbackTracker::ReceivedPacket(
    const RtpPacketReceived& packet) {
  int64_t unwrapped_sequence_number =
      unwrapper_.Unwrap(packet.SequenceNumber());
  if (last_sequence_number_in_feedback_ &&
      unwrapped_sequence_number < *last_sequence_number_in_feedback_ + 1) {
    last_sequence_number_in_feedback_ = unwrapped_sequence_number - 1;
  }
  if (history_ring_.empty()) {
    history_ring_.resize(kMaxHistorySize);
  }
  HistorySlot& slot =
      history_ring_[static_cast<size_t>(unwrapped_sequence_number) &
                    kHistoryMask];
  if (slot.unwrapped_seq != unwrapped_sequence_number) {
    slot.unwrapped_seq = unwrapped_sequence_number;
    slot.arrival_time = packet.arrival_time();
    slot.ecn = packet.ecn();
  } else {
    if (packet.arrival_time() < slot.arrival_time) {
      slot.arrival_time = packet.arrival_time();
    }
    if (packet.ecn() == EcnMarking::kCe) {
      slot.ecn = EcnMarking::kCe;
    }
  }
  if (!packets_.empty()) {
    const PacketInfo& prev = packets_.back();
    if (unwrapped_sequence_number < prev.unwrapped_sequence_number ||
        (unwrapped_sequence_number == prev.unwrapped_sequence_number &&
         packet.arrival_time() < prev.arrival_time)) {
      packets_sorted_ = false;
    }
  }
  packets_.push_back({packet.Ssrc(), unwrapped_sequence_number,
                      packet.arrival_time(), packet.ecn()});
}

void CongestionControlFeedbackTracker::AddPacketsToFeedback(
    Timestamp feedback_time,
    std::vector<rtcp::CongestionControlFeedback::PacketInfo>& packet_feedback) {
  if (packets_.empty()) {
    return;
  }
  if (!packets_sorted_) {
    std::sort(packets_.begin(), packets_.end(),
              [](const PacketInfo& a, const PacketInfo& b) {
                return std::tie(a.unwrapped_sequence_number, a.arrival_time) <
                       std::tie(b.unwrapped_sequence_number, b.arrival_time);
              });
  }
  if (!last_sequence_number_in_feedback_) {
    last_sequence_number_in_feedback_ =
        packets_.front().unwrapped_sequence_number - 1;
  }
  const int64_t span = packets_.back().unwrapped_sequence_number -
                       *last_sequence_number_in_feedback_;
  if (span > 0 && span <= 4096) {
    packet_feedback.reserve(packet_feedback.size() +
                            static_cast<size_t>(span));
  }

  auto packet_it = packets_.begin();
  uint32_t ssrc = packet_it->ssrc;
  for (int64_t sequence_number = *last_sequence_number_in_feedback_ + 1;
       sequence_number <= packets_.back().unwrapped_sequence_number;
       ++sequence_number) {
    EcnMarking ecn = EcnMarking::kNotEct;
    TimeDelta arrival_time_offset = TimeDelta::MinusInfinity();
    if (!history_ring_.empty()) {
      const HistorySlot& slot =
          history_ring_[static_cast<size_t>(sequence_number) & kHistoryMask];
      if (slot.unwrapped_seq == sequence_number) {
        arrival_time_offset = feedback_time - slot.arrival_time;
        ecn = slot.ecn;
      }
    }

    if (sequence_number == packet_it->unwrapped_sequence_number) {
      TimeDelta offset_current = feedback_time - packet_it->arrival_time;
      if (arrival_time_offset.IsFinite()) {
        arrival_time_offset = std::min(arrival_time_offset, offset_current);
      } else {
        arrival_time_offset = offset_current;
      }
      if (packet_it->ecn == EcnMarking::kCe) {
        ecn = EcnMarking::kCe;
      } else if (ecn == EcnMarking::kNotEct) {
        ecn = packet_it->ecn;
      }
      ++packet_it;
      while (packet_it != packets_.end() &&
             packet_it->unwrapped_sequence_number == sequence_number) {
        // According to RFC 8888:
        // If duplicate copies of a particular RTP packet are received, then
        // the arrival time of the first copy to arrive MUST be reported. If
        // any of the copies of the duplicated packet are ECN-CE marked, then
        // an ECN-CE mark MUST be reported for that packet; otherwise, the ECN
        // mark of the first copy to arrive is reported.
        TimeDelta candidate_offset = feedback_time - packet_it->arrival_time;
        if (arrival_time_offset.IsFinite()) {
          arrival_time_offset = std::min(arrival_time_offset, candidate_offset);
        } else {
          arrival_time_offset = candidate_offset;
        }
        if (packet_it->ecn == EcnMarking::kCe) {
          ecn = EcnMarking::kCe;
        }
        LOG_DEBUG("Received duplicate packet ssrc:{} seq:{} ecn:{}", ssrc,
                 static_cast<uint16_t>(sequence_number), static_cast<int>(ecn));
        ++packet_it;
      }
    }  // else - the packet has not been received yet.
    packet_feedback.push_back({ssrc, static_cast<uint16_t>(sequence_number),
                               arrival_time_offset, ecn});
  }
  last_sequence_number_in_feedback_ = packets_.back().unwrapped_sequence_number;
  packets_.clear();
  packets_sorted_ = true;
}

}  // namespace webrtc
}  // namespace minirtc
