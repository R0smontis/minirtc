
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
  if (highest_received_seq_ != std::numeric_limits<int64_t>::min() &&
      highest_received_seq_ - unwrapped_sequence_number >=
          static_cast<int64_t>(kMaxHistorySize)) {
    // Older than the retained ring window; recording it would collide with a
    // newer slot or rewind feedback across already-evicted packets.
    return;
  }
  if (highest_received_seq_ == std::numeric_limits<int64_t>::min() ||
      unwrapped_sequence_number > highest_received_seq_) {
    highest_received_seq_ = unwrapped_sequence_number;
  }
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
  if (unwrapped_sequence_number > slot.unwrapped_seq) {
    slot.unwrapped_seq = unwrapped_sequence_number;
    slot.arrival_time = packet.arrival_time();
    slot.ecn = packet.ecn();
  } else if (unwrapped_sequence_number == slot.unwrapped_seq) {
    if (packet.arrival_time() < slot.arrival_time) {
      slot.arrival_time = packet.arrival_time();
      if (slot.ecn != EcnMarking::kCe) {
        slot.ecn = packet.ecn();
      }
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
  int64_t start_seq = *last_sequence_number_in_feedback_ + 1;
  if (highest_received_seq_ != std::numeric_limits<int64_t>::min()) {
    const int64_t min_retained =
        highest_received_seq_ - static_cast<int64_t>(kMaxHistorySize) + 1;
    if (start_seq < min_retained) {
      start_seq = min_retained;
    }
  }
  const int64_t end_seq = packets_.back().unwrapped_sequence_number;
  if (start_seq <= end_seq) {
    const int64_t span = end_seq - start_seq + 1;
    if (span > 0 && span <= 4096) {
      packet_feedback.reserve(packet_feedback.size() +
                              static_cast<size_t>(span));
    }

    auto packet_it = packets_.begin();
    const uint32_t ssrc = packet_it->ssrc;
    while (packet_it != packets_.end() &&
           packet_it->unwrapped_sequence_number < start_seq) {
      ++packet_it;
    }
    for (int64_t sequence_number = start_seq; sequence_number <= end_seq;
         ++sequence_number) {
      EcnMarking ecn = EcnMarking::kNotEct;
      Timestamp earliest_arrival = Timestamp::PlusInfinity();
      if (!history_ring_.empty()) {
        const HistorySlot& slot =
            history_ring_[static_cast<size_t>(sequence_number) & kHistoryMask];
        if (slot.unwrapped_seq == sequence_number) {
          earliest_arrival = slot.arrival_time;
          ecn = slot.ecn;
        }
      }

      if (packet_it != packets_.end() &&
          sequence_number == packet_it->unwrapped_sequence_number) {
        // RFC 8888 section 3.1: report the arrival time of the first copy to
        // arrive (largest feedback_time - arrival_time). If any copy is
        // ECN-CE marked, report ECN-CE; otherwise report the first copy's ECN.
        bool duplicate_logged = false;
        while (packet_it != packets_.end() &&
               packet_it->unwrapped_sequence_number == sequence_number) {
          const bool was_received = earliest_arrival.IsFinite();
          if (packet_it->arrival_time < earliest_arrival) {
            earliest_arrival = packet_it->arrival_time;
            if (ecn != EcnMarking::kCe) {
              ecn = packet_it->ecn;
            }
          } else if (!was_received && ecn == EcnMarking::kNotEct) {
            ecn = packet_it->ecn;
          }
          if (packet_it->ecn == EcnMarking::kCe) {
            ecn = EcnMarking::kCe;
          }
          if (was_received && !duplicate_logged) {
            duplicate_logged = true;
            LOG_DEBUG("Received duplicate packet ssrc:{} seq:{} ecn:{}", ssrc,
                      static_cast<uint16_t>(sequence_number),
                      static_cast<int>(ecn));
          }
          ++packet_it;
        }
      }  // else - the packet has not been received yet.
      const TimeDelta arrival_time_offset = earliest_arrival.IsFinite()
                                                ? (feedback_time - earliest_arrival)
                                                : TimeDelta::MinusInfinity();
      packet_feedback.push_back({ssrc, static_cast<uint16_t>(sequence_number),
                                 arrival_time_offset, ecn});
    }
  }
  if (!max_sequence_number_in_feedback_ ||
      end_seq > *max_sequence_number_in_feedback_) {
    max_sequence_number_in_feedback_ = end_seq;
  }
  last_sequence_number_in_feedback_ = *max_sequence_number_in_feedback_;
  packets_.clear();
  packets_sorted_ = true;
}

}  // namespace webrtc
}  // namespace minirtc
