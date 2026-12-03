/*
 * @Author: DI JUNKUN
 * @Date: 2025-02-12
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _NACK_REQUESTER_H_
#define _NACK_REQUESTER_H_

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include "api/clock/clock.h"
#include "api/units/timestamp.h"
#include "histogram.h"
#include "rtc_base/numerics/sequence_number_util.h"

namespace minirtc {

using namespace webrtc;

class NackRequester {
 private:
  // Which fields to consider when deciding which packet to nack in
  // GetNackBatch.
  enum NackFilterOptions { kSeqNumOnly, kTimeOnly };

  struct NackInfo {
    NackInfo(uint16_t seq_num, uint16_t send_at_seq_num,
             Timestamp created_at_time);

    uint16_t seq_num;
    uint16_t send_at_seq_num;
    Timestamp created_at_time;
    Timestamp sent_at_time;
    Timestamp last_send_attempt_time;
    int retries;
    bool send_pending;
    // Width of the contiguous missing-sequence run this packet was part of
    // when first inserted into the NACK list. Isolated 1-2 packet gaps are
    // prime candidates for in-flight FEC recovery; wider bursts are not.
    uint16_t missing_run = 1;
  };

 public:
  explicit NackRequester(std::shared_ptr<Clock> clock);
  ~NackRequester();

 public:
  enum class PacketSource { kOriginal, kRtx, kFec, kObsoleteOriginal };
  std::vector<uint16_t> OnReceivedPacket(uint16_t seq_num, PacketSource source);

  std::vector<uint16_t> ProcessNacks();
  void OnNackBatchSent(const std::vector<uint16_t>& nack_batch,
                       bool send_successful);
  bool ConsumeKeyFrameRequest();
  bool HasPendingNacks() const { return !nack_list_.empty(); }
  std::optional<Timestamp> FirstMissingTime(
      std::optional<uint16_t> through_sequence = std::nullopt) const;
  int64_t RttMs() const { return rtt_.ms(); }
  bool HasRttSample() const { return has_rtt_sample_; }
  void UpdateRtt(int64_t rtt_ms);
  void ClearUpTo(uint16_t seq_num);
  // FEC-aware first-NACK coordination. While active, isolated 1-2 packet
  // gaps incur a small extra hold-off so trailing in-flight FEC repairs can
  // satisfy the loss before a redundant NACK+RTX round trip fires. Burst
  // losses (missing_run >= 3) bypass the hold-off entirely. Called from the
  // serialized receive path under the same lock as the packet handlers.
  void SetFecActive(bool active) { fec_active_ = active; }

 private:
  void AddPacketsToNack(uint16_t seq_num_start, uint16_t seq_num_end);
  std::vector<uint16_t> GetNackBatch(NackFilterOptions options);
  void UpdateReorderingStatistics(uint16_t seq_num);
  int WaitNumberOfPackets(float probability) const;
  // First-NACK delay, scaled by the measured RTT. Called with the requester
  // state consistent (same thread as the packet handlers).
  TimeDelta SendNackDelay() const;
  // Per-entry first-NACK delay. When FEC is active and the packet was lost
  // as part of an isolated small gap (missing_run <= 2, well within the FEC
  // per-block recovery floor), the first NACK is held off long enough for
  // trailing in-flight repair packets of the same frame to arrive and clear
  // the loss without a redundant RTX. Burst losses and the no-FEC path keep
  // the legacy RTT-scaled first-NACK delay so RTX fast-lane recovery is not
  // delayed.
  TimeDelta FirstNackDelay(const NackInfo& info) const;

 private:
  std::shared_ptr<Clock> clock_;
  std::map<uint16_t, NackInfo, DescendingSeqNumComp<uint16_t>> nack_list_;
  std::set<uint16_t, DescendingSeqNumComp<uint16_t>> recovered_list_;
  Histogram reordering_histogram_;
  bool initialized_;
  TimeDelta rtt_;
  bool has_rtt_sample_;
  bool keyframe_request_pending_;
  uint16_t newest_seq_num_;
  // True while the video FEC receiver is active; see SetFecActive. Guards
  // the small-gap first-NACK hold-off so the legacy behavior is preserved
  // bit-for-bit when FEC is off.
  bool fec_active_ = false;
};
}  // namespace minirtc

#endif
