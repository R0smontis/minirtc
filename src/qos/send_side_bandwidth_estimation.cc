/*
 *  Copyright (c) 2012 The WebRTC project authors. All Rights Reserved.
 *
 *  Use of this source code is governed by a BSD-style license
 *  that can be found in the LICENSE file in the root of the source
 *  tree. An additional intellectual property rights grant can be found
 *  in the file PATENTS.  All contributing project authors may
 *  be found in the AUTHORS file in the root of the source tree.
 */

#include "send_side_bandwidth_estimation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "api/transport/bandwidth_usage.h"
#include "api/transport/network_types.h"
#include "api/units/data_rate.h"
#include "api/units/time_delta.h"
#include "api/units/timestamp.h"
#include "bwe_defines.h"
#include "log.h"

namespace minirtc {
namespace webrtc {
namespace {
constexpr TimeDelta kBweIncreaseInterval = TimeDelta::Millis(1000);
constexpr TimeDelta kBweDecreaseInterval = TimeDelta::Millis(300);
constexpr TimeDelta kStartPhase = TimeDelta::Millis(2000);
constexpr int kLimitNumPackets = 20;
constexpr TimeDelta kDirectDeliveryWindow = TimeDelta::Millis(600);
constexpr DataRate kDefaultMaxBitrate = DataRate::BitsPerSec(1000000000);
constexpr TimeDelta kLowBitrateLogPeriod = TimeDelta::Millis(10000);
constexpr TimeDelta kRtcEventLogPeriod = TimeDelta::Millis(5000);
// Expecting that RTCP feedback is sent uniformly within [0.5, 1.5]s intervals.
constexpr TimeDelta kMaxRtcpFeedbackInterval = TimeDelta::Millis(5000);

constexpr float kDefaultLowLossThreshold = 0.02f;
constexpr float kDefaultHighLossThreshold = 0.1f;
constexpr DataRate kDefaultBitrateThreshold = DataRate::Zero();

}  // namespace

void LinkCapacityTracker::UpdateDelayBasedEstimate(
    Timestamp at_time, DataRate delay_based_bitrate) {
  if (delay_based_bitrate < last_delay_based_estimate_) {
    capacity_estimate_bps_ =
        std::min(capacity_estimate_bps_, delay_based_bitrate.bps<double>());
    last_link_capacity_update_ = at_time;
  }
  last_delay_based_estimate_ = delay_based_bitrate;
}

void LinkCapacityTracker::OnStartingRate(DataRate start_rate) {
  if (last_link_capacity_update_.IsInfinite())
    capacity_estimate_bps_ = start_rate.bps<double>();
}

void LinkCapacityTracker::OnRateUpdate(std::optional<DataRate> acknowledged,
                                       DataRate target, Timestamp at_time) {
  if (!acknowledged) return;
  DataRate acknowledged_target = std::min(*acknowledged, target);
  if (acknowledged_target.bps() > capacity_estimate_bps_) {
    TimeDelta delta = at_time - last_link_capacity_update_;
    double alpha =
        delta.IsFinite() ? exp(-(delta / TimeDelta::Seconds(10))) : 0;
    capacity_estimate_bps_ = alpha * capacity_estimate_bps_ +
                             (1 - alpha) * acknowledged_target.bps<double>();
  }
  last_link_capacity_update_ = at_time;
}

void LinkCapacityTracker::OnRttBackoff(DataRate backoff_rate,
                                       Timestamp at_time) {
  capacity_estimate_bps_ =
      std::min(capacity_estimate_bps_, backoff_rate.bps<double>());
  last_link_capacity_update_ = at_time;
}

DataRate LinkCapacityTracker::estimate() const {
  return DataRate::BitsPerSec(capacity_estimate_bps_);
}

RttBasedBackoff::RttBasedBackoff()
    : disabled_(false),
      configured_limit_(TimeDelta::Seconds(3)),
      drop_fraction_(0.8),
      drop_interval_(TimeDelta::Seconds(1)),
      bandwidth_floor_(DataRate::KilobitsPerSec(5)),
      rtt_limit_(TimeDelta::PlusInfinity()),
      // By initializing this to plus infinity, we make sure that we never
      // trigger rtt backoff unless packet feedback is enabled.
      last_propagation_rtt_update_(Timestamp::PlusInfinity()),
      last_propagation_rtt_(TimeDelta::Zero()),
      last_packet_sent_(Timestamp::MinusInfinity()) {
  if (!disabled_) {
    rtt_limit_ = configured_limit_;
  }
}

void RttBasedBackoff::UpdatePropagationRtt(Timestamp at_time,
                                           TimeDelta propagation_rtt) {
  if (!at_time.IsFinite() || !propagation_rtt.IsFinite() ||
      propagation_rtt < TimeDelta::Zero() ||
      (last_propagation_rtt_update_.IsFinite() &&
       at_time < last_propagation_rtt_update_))
    return;
  last_propagation_rtt_update_ = at_time;
  last_propagation_rtt_ = propagation_rtt;
}

bool RttBasedBackoff::IsRttAboveLimit() const {
  return !disabled_ && CorrectedRtt() > rtt_limit_;
}

TimeDelta RttBasedBackoff::CorrectedRtt() const {
  if (!last_packet_sent_.IsFinite() ||
      !last_propagation_rtt_update_.IsFinite())
    return TimeDelta::Zero();
  // Avoid timeout when no packets are being sent.
  TimeDelta timeout_correction = std::max(
      last_packet_sent_ - last_propagation_rtt_update_, TimeDelta::Zero());
  return timeout_correction + last_propagation_rtt_;
}

RttBasedBackoff::~RttBasedBackoff() = default;

SendSideBandwidthEstimation::SendSideBandwidthEstimation()
    : lost_packets_since_last_loss_update_(0),
      expected_packets_since_last_loss_update_(0),
      current_target_(DataRate::Zero()),
      last_logged_target_(DataRate::Zero()),
      min_bitrate_configured_(kCongestionControllerMinBitrate),
      max_bitrate_configured_(kDefaultMaxBitrate),
      last_low_bitrate_log_(Timestamp::MinusInfinity()),
      has_decreased_since_last_fraction_loss_(false),
      last_loss_feedback_(Timestamp::MinusInfinity()),
      last_loss_packet_report_(Timestamp::MinusInfinity()),
      last_fraction_loss_(0),
      last_logged_fraction_loss_(0),
      last_round_trip_time_(TimeDelta::Zero()),
      receiver_limit_(DataRate::PlusInfinity()),
      delay_based_limit_(DataRate::PlusInfinity()),
      time_last_decrease_(Timestamp::MinusInfinity()),
      first_report_time_(Timestamp::MinusInfinity()),
      low_loss_threshold_(kDefaultLowLossThreshold),
      high_loss_threshold_(kDefaultHighLossThreshold),
      bitrate_threshold_(kDefaultBitrateThreshold),
      loss_based_state_(LossBasedState::kDelayBasedEstimate),
      disable_receiver_limit_caps_only_(false) {
}

SendSideBandwidthEstimation::~SendSideBandwidthEstimation() {}

void SendSideBandwidthEstimation::OnRouteChange(
    double loss_recovery_max_increase, bool public_direct) {
  public_direct_ = public_direct;
  ResetDirectRecovery();
  loss_based_bwe_ = std::make_unique<LossBasedBweV2>(loss_recovery_max_increase);
  loss_based_state_ = LossBasedState::kDelayBasedEstimate;
  acknowledged_rate_.reset();
  loss_test_active_ = false;
  loss_test_upward_ = false;
  loss_test_start_ = Timestamp::MinusInfinity();
  loss_test_last_update_ = Timestamp::MinusInfinity();
  next_loss_test_time_ = Timestamp::MinusInfinity();
  loss_test_samples_ = 0;
  rate_ceiling_.reset();
  min_bitrate_history_.clear();
  link_capacity_ = LinkCapacityTracker();
  rtt_backoff_ = RttBasedBackoff();
  lost_packets_since_last_loss_update_ = 0;
  expected_packets_since_last_loss_update_ = 0;
  current_target_ = DataRate::Zero();
  min_bitrate_configured_ = kCongestionControllerMinBitrate;
  max_bitrate_configured_ = kDefaultMaxBitrate;
  last_low_bitrate_log_ = Timestamp::MinusInfinity();
  has_decreased_since_last_fraction_loss_ = false;
  last_loss_feedback_ = Timestamp::MinusInfinity();
  last_loss_packet_report_ = Timestamp::MinusInfinity();
  last_fraction_loss_ = 0;
  last_logged_fraction_loss_ = 0;
  last_round_trip_time_ = TimeDelta::Zero();
  receiver_limit_ = DataRate::PlusInfinity();
  delay_based_limit_ = DataRate::PlusInfinity();
  time_last_decrease_ = Timestamp::MinusInfinity();
  first_report_time_ = Timestamp::MinusInfinity();
}

void SendSideBandwidthEstimation::ResetDirectRecovery() {
  if (direct_.previous_ceiling) rate_ceiling_ = direct_.previous_ceiling;
  direct_ = DirectRecovery{};
}

DataRate SendSideBandwidthEstimation::PublicDirectIncrease(
    Timestamp now, DataSize delivered, bool healthy, BandwidthUsage delay_state,
    DataRate limit) {
  if (!public_direct_) return DataRate::Zero();
  // A quiet desktop, a delayed feedback batch or a probe cannot validate
  // sustainable throughput. Do not bank elapsed time across these gaps.
  const bool gap = now - direct_.last_feedback > TimeDelta::Millis(350);
  direct_.last_feedback = now;
  // Near an observed queue limit let ordinary AIMD test the margin.
  // This guard expires even if capacity subsequently increases silently.
  if (delay_state == BandwidthUsage::kBwOverusing && acknowledged_rate_) {
    direct_.saturation = *acknowledged_rate_;
    direct_.saturation_until = now + TimeDelta::Seconds(5);
  }
  // last_fraction_loss_ is in Q8. Require both the settled reports and
  // the most recent interval to stay near or below one percent.
  const bool confirmed =
      healthy && !gap && !delivered.IsZero() && acknowledged_rate_ &&
      last_fraction_loss_ <= 2 && !IsRttAboveLimit() && !loss_test_active_ &&
      delay_state == BandwidthUsage::kBwNormal &&
      loss_based_state_ != LossBasedState::kDecreasing;
  if (direct_.previous_ceiling) {
    if (!confirmed) {
      rate_ceiling_ = direct_.previous_ceiling;
      direct_.previous_ceiling.reset();
      direct_.retry_after = now + TimeDelta::Seconds(6);
    } else if (now >= direct_.trial_until) {
      direct_.previous_ceiling.reset();
    }
  }
  if (!confirmed) {
    direct_.start = Timestamp::MinusInfinity();
    direct_.bytes = DataSize::Zero();
    return DataRate::Zero();
  }
  if (!direct_.start.IsFinite()) {
    direct_.start = now;
    return DataRate::Zero();
  }
  direct_.bytes += delivered;
  const TimeDelta elapsed = now - direct_.start;
  // A long path needs time for the previous step's losses to settle
  // before the next increase can be considered safe.
  const auto feedback_horizon =
      last_round_trip_time_ + PacketLossTracker::GracePeriod(last_round_trip_time_);
  const auto delivery_window =
      std::max(kDirectDeliveryWindow, feedback_horizon * 2);
  if (elapsed < delivery_window) return DataRate::Zero();
  const DataRate received = std::min(*acknowledged_rate_, direct_.bytes / elapsed);
  direct_.start = now;
  direct_.bytes = DataSize::Zero();
  const DataRate base = std::min(current_target_, limit);
  if (base.IsZero() || received < base * 0.85) return DataRate::Zero();

  // Remember delivery, not a configured rate or a short startup probe.
  const DataRate verified = std::min(received, base);
  if (verified >= direct_.proven ||
      now - direct_.proven_at > TimeDelta::Seconds(45)) {
    direct_.proven = verified;
    direct_.proven_at = now;
  }
  // Reclaim previously delivered capacity faster than exploring new ground.
  // Keep the proposal close to current receipts even after a large drop.
  const DataRate step =
      std::max(base * 1.05, std::min(base * 1.18, direct_.proven * 0.90));
  DataRate proposed = std::min({step, received * 1.25, limit,
                                max_bitrate_configured_, receiver_limit_});
  if (now < direct_.saturation_until)
    proposed = std::min(proposed, direct_.saturation);
  if (proposed <= base) return DataRate::Zero();
  // A sensitivity test can have verified a temporarily restricted uplink.
  // Reopen it only one measured step at a time, never above the proposal.
  if (rate_ceiling_ && proposed > *rate_ceiling_) {
    if (direct_.previous_ceiling || now < direct_.retry_after ||
        base < *rate_ceiling_ * 0.98)
      return *rate_ceiling_;
    direct_.previous_ceiling = rate_ceiling_;
    // Near a verified ceiling, allow two full measurement and feedback
    // cycles. A small overshoot can take over a second to fill a queue.
    const auto observation = proposed < direct_.proven * 0.90
                                 ? delivery_window
                                 : (delivery_window + feedback_horizon) * 2;
    direct_.trial_until = now + observation;
    rate_ceiling_ = proposed;
  }
  return proposed;
}

void SendSideBandwidthEstimation::SetBitrates(
    std::optional<DataRate> send_bitrate, DataRate min_bitrate,
    DataRate max_bitrate, Timestamp at_time) {
  SetMinMaxBitrate(min_bitrate, max_bitrate);
  if (send_bitrate) {
    link_capacity_.OnStartingRate(*send_bitrate);
    SetSendBitrate(*send_bitrate, at_time);
  }
}

void SendSideBandwidthEstimation::SetSendBitrate(DataRate bitrate,
                                                 Timestamp at_time) {
  // Reset to avoid being capped by the estimate.
  delay_based_limit_ = DataRate::PlusInfinity();
  UpdateTargetBitrate(bitrate, at_time);
  // Clear last sent bitrate history so the new value can be used directly
  // and not capped.
  min_bitrate_history_.clear();
}

void SendSideBandwidthEstimation::SetMinMaxBitrate(DataRate min_bitrate,
                                                   DataRate max_bitrate) {
  min_bitrate_configured_ =
      std::max(min_bitrate, kCongestionControllerMinBitrate);
  if (max_bitrate > DataRate::Zero() && max_bitrate.IsFinite()) {
    max_bitrate_configured_ = std::max(min_bitrate_configured_, max_bitrate);
  } else {
    max_bitrate_configured_ = kDefaultMaxBitrate;
  }
  loss_based_bwe_->SetMinMaxBitrate(min_bitrate_configured_,
                                   max_bitrate_configured_);
}

int SendSideBandwidthEstimation::GetMinBitrate() const {
  return min_bitrate_configured_.bps<int>();
}

DataRate SendSideBandwidthEstimation::target_rate() const {
  DataRate target = current_target_;
  if (!disable_receiver_limit_caps_only_)
    target = std::min(target, receiver_limit_);
  return std::max(min_bitrate_configured_, target);
}

LossBasedState SendSideBandwidthEstimation::loss_based_state() const {
  return loss_based_state_;
}

bool SendSideBandwidthEstimation::IsRttAboveLimit() const {
  return rtt_backoff_.IsRttAboveLimit();
}

DataRate SendSideBandwidthEstimation::GetEstimatedLinkCapacity() const {
  return link_capacity_.estimate();
}

void SendSideBandwidthEstimation::UpdateReceiverEstimate(Timestamp at_time,
                                                         DataRate bandwidth) {
  // TODO(srte): Ensure caller passes PlusInfinity, not zero, to represent no
  // limitation.
  receiver_limit_ = bandwidth.IsZero() ? DataRate::PlusInfinity() : bandwidth;
  ApplyTargetLimits(at_time);
}

void SendSideBandwidthEstimation::UpdateDelayBasedEstimate(Timestamp at_time,
                                                           DataRate bitrate) {
  link_capacity_.UpdateDelayBasedEstimate(at_time, bitrate);
  // TODO(srte): Ensure caller passes PlusInfinity, not zero, to represent no
  // limitation.
  delay_based_limit_ = bitrate.IsZero() ? DataRate::PlusInfinity() : bitrate;
  ApplyTargetLimits(at_time);
}

void SendSideBandwidthEstimation::SetAcknowledgedRate(
    std::optional<DataRate> acknowledged_rate, Timestamp at_time) {
  acknowledged_rate_ = acknowledged_rate;
  if (acknowledged_rate)
    loss_based_bwe_->SetAcknowledgedBitrate(*acknowledged_rate);
}

void SendSideBandwidthEstimation::UpdateLossBasedEstimator(
    const PacketLossTracker::SettledSample& sample, Timestamp at_time,
    BandwidthUsage delay_detector_state, bool in_alr,
    bool has_transport_feedback) {
  loss_based_bwe_->UpdateBandwidthEstimate(
      sample, delay_based_limit_, in_alr,
      delay_detector_state == BandwidthUsage::kBwOverusing);
  UpdateEstimate(at_time);
  if (has_transport_feedback) {
    UpdateRateSensitivityTest(at_time, last_fraction_loss_ / 255.0f,
                              delay_detector_state, in_alr);
  }
}

void SendSideBandwidthEstimation::UpdateRateSensitivityTest(
    Timestamp at_time, float loss, BandwidthUsage delay_state, bool in_alr) {
  // The loss tracker publishes on a one-second cadence; wait past one full
  // window before sampling the lower/higher rate.
  constexpr TimeDelta kSettle = TimeDelta::Millis(2000);
  constexpr TimeDelta kTestDuration = TimeDelta::Millis(2600);

  if (loss_test_active_) {
    const bool risk =
        in_alr || delay_state == BandwidthUsage::kBwOverusing ||
        loss >= 0.20f || rtt_backoff_.IsRttAboveLimit();
    const bool feedback_gap =
        loss_test_last_update_.IsFinite() &&
        at_time - loss_test_last_update_ > TimeDelta::Millis(500);
    if (risk || feedback_gap) {
      // A real backoff or a sparse-feedback window must win. Cancel without a
      // capacity conclusion; leave the target UpdateEstimate just produced.
      loss_test_active_ = false;
      loss_test_samples_ = 0;
      if (loss_test_upward_)
        rate_ceiling_ = loss_test_baseline_ceiling_;
      ApplyTargetLimits(at_time);
      return;
    }
    // Hold the controlled rate for the whole window; the ordinary estimator
    // may publish anything, but the test must exercise the chosen rate.
    UpdateTargetBitrate(loss_test_test_target_, at_time);
    loss_test_last_update_ = at_time;
    const TimeDelta elapsed = at_time - loss_test_start_;
    if (!loss_test_upward_ && elapsed <= TimeDelta::Millis(500)) {
      // A fresh drop can still be climbing when the test starts. Keep the
      // pre-test maximum as the baseline so the comparison is not anchored to
      // the first low sample of a large loss transition.
      loss_test_baseline_loss_ = std::max(loss_test_baseline_loss_, loss);
    }
    if (elapsed >= kSettle && elapsed <= kTestDuration) {
      loss_test_lowest_loss_ = std::min(loss_test_lowest_loss_, loss);
      ++loss_test_samples_;
    }
    if (elapsed < kTestDuration) return;

    if (loss_test_samples_ < 4) {
      // Do not turn one late sample into a capacity conclusion.
      loss_test_active_ = false;
      loss_test_samples_ = 0;
      if (loss_test_upward_)
        rate_ceiling_ = loss_test_baseline_ceiling_;
      ApplyTargetLimits(at_time);
      return;
    }
    loss_test_active_ = false;
    loss_test_samples_ = 0;
    if (loss_test_upward_) {
      // Accept headroom only if the higher rate did not add material loss.
      if (loss_test_lowest_loss_ <= loss_test_baseline_loss_ + 0.015f) {
        rate_ceiling_ = loss_test_test_target_;
        next_loss_test_time_ = at_time + TimeDelta::Seconds(5);
      } else {
        rate_ceiling_ = loss_test_baseline_ceiling_;
        next_loss_test_time_ = at_time + TimeDelta::Seconds(20);
      }
    } else {
      // A measured reduction in loss confirms a rate-dependent constraint.
      if (loss_test_lowest_loss_ <= loss_test_baseline_loss_ - 0.03f) {
        rate_ceiling_ = loss_test_test_target_;
        // The 10% test can still overshoot a public uplink. Discount the
        // residual loss once, only after proving that loss tracks rate.
        if (public_direct_ && loss_test_lowest_loss_ > 0) {
          rate_ceiling_ = loss_test_test_target_ *
                          (0.99 - std::min(0.10f, loss_test_lowest_loss_));
        }
        next_loss_test_time_ = at_time + TimeDelta::Seconds(10);
      } else {
        // Loss did not respond to rate: random/inherent. Undo the dip.
        rate_ceiling_.reset();
        UpdateTargetBitrate(loss_test_baseline_target_, at_time);
        next_loss_test_time_ = at_time + TimeDelta::Seconds(10);
      }
    }
    ApplyTargetLimits(at_time);
    return;
  }

  if (in_alr || loss >= 0.20f ||
      delay_state == BandwidthUsage::kBwOverusing ||
      rtt_backoff_.IsRttAboveLimit()) {
    return;
  }

  if (!public_direct_ && rate_ceiling_ && loss <= 0.02f &&
      at_time >= next_loss_test_time_ &&
      current_target_ >= *rate_ceiling_ * 0.98) {
    // Low loss at the verified ceiling: raise the ceiling by 5% and check
    // that the extra rate does not add loss. This is the recovery path after a
    // real capacity increase.
    const DataRate target = *rate_ceiling_ * 1.05;
    if (target > GetUpperLimit()) return;
    loss_test_active_ = true;
    loss_test_upward_ = true;
    loss_test_start_ = at_time;
    loss_test_last_update_ = at_time;
    loss_test_samples_ = 0;
    loss_test_baseline_ceiling_ = *rate_ceiling_;
    loss_test_baseline_loss_ = loss;
    loss_test_lowest_loss_ = 1.0f;
    loss_test_test_target_ = target;
    rate_ceiling_ = target;
    UpdateTargetBitrate(target, at_time);
    return;
  }

  if (first_report_time_.IsInfinite() ||
      at_time - first_report_time_ < TimeDelta::Seconds(3) ||
      at_time < next_loss_test_time_ ||
      current_target_ <= min_bitrate_configured_ * 2) {
    return;
  }

  if (loss >= 0.05f && delay_state != BandwidthUsage::kBwOverusing) {
    // A short 10% dip gives the loss estimator a controlled rate change.
    // Random loss does not move; a policer or shallow bottleneck does.
    loss_test_active_ = true;
    loss_test_upward_ = false;
    loss_test_start_ = at_time;
    loss_test_last_update_ = at_time;
    loss_test_samples_ = 0;
    loss_test_baseline_target_ = current_target_;
    loss_test_baseline_loss_ = loss;
    loss_test_lowest_loss_ = 1.0f;
    loss_test_test_target_ = current_target_ * 0.9;
    UpdateTargetBitrate(loss_test_test_target_, at_time);
  }
}

void SendSideBandwidthEstimation::UpdatePacketsLost(int64_t packets_lost,
                                                    int64_t number_of_packets,
                                                    Timestamp at_time) {
  last_loss_feedback_ = at_time;
  if (first_report_time_.IsInfinite()) first_report_time_ = at_time;

  // Check sequence number diff and weight loss report
  if (number_of_packets > 0) {
    int64_t expected =
        expected_packets_since_last_loss_update_ + number_of_packets;

    // Don't generate a loss rate until it can be based on enough packets.
    if (expected < kLimitNumPackets) {
      // Accumulate reports.
      expected_packets_since_last_loss_update_ = expected;
      lost_packets_since_last_loss_update_ += packets_lost;
      return;
    }

    has_decreased_since_last_fraction_loss_ = false;
    int64_t lost_q8 =
        std::max<int64_t>(lost_packets_since_last_loss_update_ + packets_lost,
                          0)
        << 8;
    last_fraction_loss_ = std::min<int>(lost_q8 / expected, 255);

    // Reset accumulators.
    lost_packets_since_last_loss_update_ = 0;
    expected_packets_since_last_loss_update_ = 0;
    last_loss_packet_report_ = at_time;
    UpdateEstimate(at_time);
  }
}

void SendSideBandwidthEstimation::UpdateRtt(TimeDelta rtt, Timestamp at_time) {
  // Update RTT if we were able to compute an RTT based on this RTCP.
  // FlexFEC doesn't send RTCP SR, which means we won't be able to compute RTT.
  if (rtt > TimeDelta::Zero()) last_round_trip_time_ = rtt;
}

void SendSideBandwidthEstimation::UpdateEstimate(Timestamp at_time) {
  if (rtt_backoff_.IsRttAboveLimit()) {
    // Process ticks alone must not keep reducing an idle sender. Outstanding
    // data remains guarded by CWND/queue limits; another send resumes backoff.
    if (at_time - time_last_decrease_ >= rtt_backoff_.drop_interval_ &&
        rtt_backoff_.last_packet_sent_ > time_last_decrease_ &&
        current_target_ > rtt_backoff_.bandwidth_floor_) {
      time_last_decrease_ = at_time;
      DataRate new_bitrate =
          std::max(current_target_ * rtt_backoff_.drop_fraction_,
                   rtt_backoff_.bandwidth_floor_);
      link_capacity_.OnRttBackoff(new_bitrate, at_time);
      UpdateTargetBitrate(new_bitrate, at_time);
      return;
    }
    // TODO(srte): This is likely redundant in most cases.
    ApplyTargetLimits(at_time);
    return;
  }
  // We trust the REMB and/or delay-based estimate during the first 2 seconds if
  // we haven't had any packet loss reported, to allow startup bitrate probing.
  if (last_fraction_loss_ == 0 && IsInStartPhase(at_time) &&
      !loss_based_bwe_->ReadyToUseInStartPhase()) {
    DataRate new_bitrate = current_target_;
    // TODO(srte): We should not allow the new_bitrate to be larger than the
    // receiver limit here.
    if (receiver_limit_.IsFinite())
      new_bitrate = std::max(receiver_limit_, new_bitrate);
    if (delay_based_limit_.IsFinite())
      new_bitrate = std::max(delay_based_limit_, new_bitrate);

    if (new_bitrate != current_target_) {
      min_bitrate_history_.clear();
      min_bitrate_history_.push_back(std::make_pair(at_time, current_target_));
      UpdateTargetBitrate(new_bitrate, at_time);
      return;
    }
  }
  UpdateMinHistory(at_time);
  if (loss_based_bwe_->IsReady()) {
    const auto result = loss_based_bwe_->GetLossBasedResult();
    loss_based_state_ = result.state;
    UpdateTargetBitrate(result.bandwidth_estimate, at_time);
    return;
  }
  if (last_loss_packet_report_.IsInfinite()) {
    // No feedback received.
    // TODO(srte): This is likely redundant in most cases.
    ApplyTargetLimits(at_time);
    return;
  }

  TimeDelta time_since_loss_packet_report = at_time - last_loss_packet_report_;
  if (time_since_loss_packet_report < 1.2 * kMaxRtcpFeedbackInterval) {
    // We only care about loss above a given bitrate threshold.
    float loss = last_fraction_loss_ / 256.0f;
    // We only make decisions based on loss when the bitrate is above a
    // threshold. This is a crude way of handling loss which is uncorrelated
    // to congestion.
    // LOG_WARN("loss: [{}]", loss);
    if (current_target_ < bitrate_threshold_ || loss <= low_loss_threshold_) {
      // Loss < 2%: Increase rate by 8% of the min bitrate in the last
      // kBweIncreaseInterval.
      // Note that by remembering the bitrate over the last second one can
      // rampup up one second faster than if only allowed to start ramping
      // at 8% per second rate now. E.g.:
      //   If sending a constant 100kbps it can rampup immediately to 108kbps
      //   whenever a receiver report is received with lower packet loss.
      //   If instead one would do: current_bitrate_ *= 1.08^(delta time),
      //   it would take over one second since the lower packet loss to achieve
      //   108kbps.
      DataRate new_bitrate = DataRate::BitsPerSec(
          min_bitrate_history_.front().second.bps() * 1.08 + 0.5);

      // Add 1 kbps extra, just to make sure that we do not get stuck
      // (gives a little extra increase at low rates, negligible at higher
      // rates).
      new_bitrate += DataRate::BitsPerSec(1000);
      // LOG_WARN("new_bitrate: [{}]", ToString(new_bitrate).c_str());
      UpdateTargetBitrate(new_bitrate, at_time);
      return;
    } else if (current_target_ > bitrate_threshold_) {
      if (loss <= high_loss_threshold_) {
        // Loss between 2% - 10%: Do nothing.
      } else {
        // Loss > 10%: Limit the rate decreases to once a kBweDecreaseInterval
        // + rtt.
        if (!has_decreased_since_last_fraction_loss_ &&
            (at_time - time_last_decrease_) >=
                (kBweDecreaseInterval + last_round_trip_time_)) {
          time_last_decrease_ = at_time;

          // Reduce rate:
          //   newRate = rate * (1 - 0.5*lossRate);
          //   where packetLoss = 256*lossRate;
          DataRate new_bitrate = DataRate::BitsPerSec(
              (current_target_.bps() *
               static_cast<double>(512 - last_fraction_loss_)) /
              512.0);
          has_decreased_since_last_fraction_loss_ = true;
          // LOG_WARN("new_bitrate: [{}]", ToString(new_bitrate).c_str());
          UpdateTargetBitrate(new_bitrate, at_time);
          return;
        }
      }
    }
  }
  // TODO(srte): This is likely redundant in most cases.
  ApplyTargetLimits(at_time);
}

void SendSideBandwidthEstimation::UpdatePropagationRtt(
    Timestamp at_time, TimeDelta propagation_rtt) {
  rtt_backoff_.UpdatePropagationRtt(at_time, propagation_rtt);
}

void SendSideBandwidthEstimation::OnSentPacket(const SentPacket& sent_packet) {
  // Only feedback-triggering packets will be reported here.
  if (!sent_packet.send_time.IsFinite() ||
      sent_packet.send_time < rtt_backoff_.last_packet_sent_)
    return;
  // Begin the feedback clock with the first packet, including when no report
  // ever arrives. An empty previous flight also starts a fresh waiting period:
  // idle desktop time must not look like a feedback blackout after resuming.
  // The adapter includes this packet in data_in_flight. Zero means unknown for
  // callers without in-flight accounting, not proof that the path has drained.
  const bool previous_flight_empty =
      sent_packet.size > DataSize::Zero() &&
      sent_packet.data_in_flight > DataSize::Zero() &&
      sent_packet.data_in_flight <= sent_packet.size;
  if (rtt_backoff_.last_propagation_rtt_update_.IsInfinite() ||
      previous_flight_empty) {
    rtt_backoff_.UpdatePropagationRtt(sent_packet.send_time,
                                    rtt_backoff_.last_propagation_rtt_);
  }
  rtt_backoff_.last_packet_sent_ = sent_packet.send_time;
}

bool SendSideBandwidthEstimation::IsInStartPhase(Timestamp at_time) const {
  return first_report_time_.IsInfinite() ||
         at_time - first_report_time_ < kStartPhase;
}

void SendSideBandwidthEstimation::UpdateMinHistory(Timestamp at_time) {
  // Remove old data points from history.
  // Since history precision is in ms, add one so it is able to increase
  // bitrate if it is off by as little as 0.5ms.
  while (!min_bitrate_history_.empty() &&
         at_time - min_bitrate_history_.front().first + TimeDelta::Millis(1) >
             kBweIncreaseInterval) {
    min_bitrate_history_.pop_front();
  }

  // Typical minimum sliding-window algorithm: Pop values higher than current
  // bitrate before pushing it.
  while (!min_bitrate_history_.empty() &&
         current_target_ <= min_bitrate_history_.back().second) {
    min_bitrate_history_.pop_back();
  }

  min_bitrate_history_.push_back(std::make_pair(at_time, current_target_));
}

DataRate SendSideBandwidthEstimation::GetUpperLimit() const {
  DataRate upper_limit = delay_based_limit_;
  if (disable_receiver_limit_caps_only_) {
    upper_limit = std::min(upper_limit, receiver_limit_);
  }
  return std::min(upper_limit, max_bitrate_configured_);
}

void SendSideBandwidthEstimation::MaybeLogLowBitrateWarning(DataRate bitrate,
                                                            Timestamp at_time) {
  if (at_time - last_low_bitrate_log_ > kLowBitrateLogPeriod) {
    LOG_WARN(
        "Estimated available bandwidth {} is below configured min bitrate {}",
        ToString(bitrate), ToString(min_bitrate_configured_));
    last_low_bitrate_log_ = at_time;
  }
}

void SendSideBandwidthEstimation::UpdateTargetBitrate(DataRate new_bitrate,
                                                      Timestamp at_time) {
  new_bitrate = std::min(new_bitrate, GetUpperLimit());
  if (rate_ceiling_) new_bitrate = std::min(new_bitrate, *rate_ceiling_);
  if (new_bitrate < min_bitrate_configured_) {
    MaybeLogLowBitrateWarning(new_bitrate, at_time);
    new_bitrate = min_bitrate_configured_;
  }
  current_target_ = new_bitrate;
  link_capacity_.OnRateUpdate(acknowledged_rate_, current_target_, at_time);
}

void SendSideBandwidthEstimation::ApplyTargetLimits(Timestamp at_time) {
  UpdateTargetBitrate(current_target_, at_time);
}

}  // namespace webrtc
}  // namespace minirtc
