#include "fec_adaptation_controller.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace minirtc {
const char *FecDecisionName(FecDecision reason) {
  switch (reason) {
  case FecDecision::kOff:
    return "off";
  case FecDecision::kFixed:
    return "fixed";
  case FecDecision::kStartup:
    return "startup";
  case FecDecision::kHealthy:
    return "healthy";
  case FecDecision::kLoss:
    return "loss";
  case FecDecision::kCongested:
    return "congested";
  case FecDecision::kStale:
    return "stale";
  case FecDecision::kInsufficientSamples:
    return "insufficient-samples";
  }
  return "unknown";
}
void FecFeedbackTracker::Prune(int64_t now_ms) {
  while (!packets_.empty() &&
         (packets_.size() > kMaxPackets ||
          now_ms - packets_.begin()->second.sent_ms > 5000 ||
          now_ms < packets_.begin()->second.sent_ms))
    packets_.erase(packets_.begin());
}
void FecFeedbackTracker::Register(int64_t id, uint32_t ssrc, FecPacketKind kind,
                                  size_t bytes, size_t payload_bytes,
                                  int64_t now_ms) {
  packets_.insert_or_assign(
      id, Packet{ssrc, kind, bytes, std::min(bytes, payload_bytes), now_ms});
  Prune(now_ms);
}
void FecFeedbackTracker::Commit(int64_t id) {
  auto it = packets_.find(id);
  if (it != packets_.end())
    it->second.committed = true;
}
void FecFeedbackTracker::Remove(int64_t id) { packets_.erase(id); }
void FecFeedbackTracker::Feedback(int64_t id, bool received, int64_t now_ms) {
  auto it = packets_.find(id);
  if (it == packets_.end())
    return;
  auto &p = it->second;
  // Repeated loss reports cannot refresh freshness or grow the denominator.
  if (p.first_feedback_ms >= 0 && (!received || p.received))
    return;
  if (p.first_feedback_ms < 0)
    p.first_feedback_ms = now_ms;
  p.received |= received;
  p.generation = ++generation_;
}
std::map<uint32_t, FecFeedbackSnapshot>
FecFeedbackTracker::Snapshot(int64_t now_ms, int64_t rtt_ms) {
  Prune(now_ms);
  struct SsrcAccum {
    uint32_t ssrc = 0;
    FecFeedbackSnapshot snap{};
    size_t run = 0;
    size_t payloads = 0;
    size_t media_bytes = 0;
  };
  std::vector<SsrcAccum> accums;
  accums.reserve(4);
  auto find_or_add = [&](uint32_t ssrc) -> SsrcAccum& {
    for (auto& a : accums) {
      if (a.ssrc == ssrc) return a;
    }
    accums.push_back(SsrcAccum{ssrc});
    return accums.back();
  };
  // Wait after a negative report for reordering, but do not wait a full RTT.
  const int64_t grace = std::clamp<int64_t>(rtt_ms / 4, 20, 100);
  const int64_t end = now_ms - grace;
  for (const auto& entry : packets_) {
    const auto& p = entry.second;
    if (!p.committed)
      continue;
    auto& acc = find_or_add(p.ssrc);
    auto& s = acc.snap;
    if (now_ms - p.sent_ms < 1000 && now_ms >= p.sent_ms) {
      s.sent_bps[static_cast<size_t>(p.kind)] += int64_t(p.bytes) * 8;
      if (p.kind == FecPacketKind::kMedia) {
        acc.payloads += p.payload;
        acc.media_bytes += p.bytes;
      }
    }
    if (p.kind != FecPacketKind::kMedia)
      continue;
    // Original observation time stays unchanged on a late positive report.
    s.last_feedback_ms = std::max(s.last_feedback_ms, p.first_feedback_ms);
    s.feedback_generation = std::max(s.feedback_generation, p.generation);
    if (p.first_feedback_ms < end - 1000 || p.first_feedback_ms > end ||
        p.first_feedback_ms < 0) {
      acc.run = 0;
      continue;
    }
    ++s.samples;
    if (!p.received) {
      ++s.lost;
      s.max_loss_run = std::max(s.max_loss_run, ++acc.run);
    } else {
      acc.run = 0;
    }
  }
  std::map<uint32_t, FecFeedbackSnapshot> result;
  for (auto& acc : accums) {
    if (acc.media_bytes)
      acc.snap.payload_fraction = double(acc.payloads) / acc.media_bytes;
    result.emplace(acc.ssrc, acc.snap);
  }
  return result;
}
void FecFeedbackTracker::Reset() {
  packets_.clear();
  ++generation_;
}

void FecAdaptationController::Reset() { *this = FecAdaptationController(); }
FecProtectionConfig
FecAdaptationController::Update(FecMode mode, const FecNetworkSnapshot &n) {
  if (mode != mode_ || (last_update_ms_ >= 0 && n.now_ms < last_update_ms_)) {
    const auto version = version_;
    Reset();
    version_ = version;
    mode_ = mode;
  }
  // Urgent congestion/zero budget bypasses the normal control cadence.
  const bool urgent = n.congested || n.queue_ms >= 100 || n.transport_bps <= 0;
  if (!urgent && last_update_ms_ >= 0 && n.now_ms - last_update_ms_ < 200)
    return current_;
  const bool falling =
      previous_bitrate_ > 0 && n.transport_bps < previous_bitrate_ * 8 / 10;
  const bool growing_queue =
      n.queue_ms >= 40 && n.queue_ms > previous_queue_ms_ + 10;
  if (urgent || falling || growing_queue)
    congestion_until_ms_ = n.now_ms + 1000;
  previous_bitrate_ = n.transport_bps;
  previous_queue_ms_ = n.queue_ms;
  last_update_ms_ = n.now_ms;
  FecDecision reason = FecDecision::kStartup;
  double desired = ratio_;
  const auto &f = n.feedback;
  const int64_t stale_ms =
      std::max<int64_t>(2000, 3 * std::clamp<int64_t>(n.rtt_ms, 0, 2000));
  const bool fresh = f.last_feedback_ms >= 0 &&
                     n.now_ms >= f.last_feedback_ms &&
                     n.now_ms - f.last_feedback_ms <= stale_ms;
  if (mode == FecMode::kOff) {
    desired = 0;
    reason = FecDecision::kOff;
  } else if (urgent || n.now_ms < congestion_until_ms_) {
    const bool repair_needed =
        fresh && f.samples >= 40 && f.loss_rate() >= 0.02;
    const bool blocked =
        n.congested || n.queue_ms >= 250 || n.transport_bps <= 0;
    // Keep a small repair share inside the existing transport budget. A
    // transient local queue or bitrate decrease must not latch FEC at zero
    // throughout a keyframe recovery episode with actual packet loss.
    desired = blocked ? 0 : repair_needed ? 0.10 : std::min(ratio_, 0.05);
    reason = FecDecision::kCongested;
  } else if (mode == FecMode::kFixed) {
    desired = 0.25;
    reason = FecDecision::kFixed;
  } else if (!fresh || f.samples < 40) {
    desired = std::min(ratio_, 0.10);
    reason = !fresh ? FecDecision::kStale : FecDecision::kInsufficientSamples;
  } else {
    const double p = f.loss_rate();
    if (continuous_curve_enabled_) {
      // Continuous protection curve replacing the six coarse tiers. The
      // tier boundaries produced stepwise over/under-protection: a loss
      // reading of 2.9% bought 10% protection while 3.1% bought 15% — a
      // 50% spend jump for a 0.2 pp measurement difference — and anything
      // below 1.5% got nothing at all. The curve is linear-in-loss through
      // the operational band with the same endpoints, plus quantization to
      // whole-percent steps so the candidate/confirmation hysteresis below
      // still sees stable targets instead of tracking noise.
      //
      //   p < 0.5%        -> 0       (clean-path floor, unchanged)
      //   0.5%..2%        -> 5%      (entry step, matches first tier)
      //   2%..10%         -> 2.5x p  (5% at p=2% continuous to 25% at 10%)
      //   p >= 10%        -> 25%..35% (heavy tail: 25% + (p-10%), cap 35%)
      //
      // The r/k multiplier of 2.5x inside the band reflects that measured
      // loss is the UNCONDITIONAL rate while bursts cluster (max_loss_run
      // evidence in the same snapshot), and a broken frame costs a keyframe
      // — roughly 100x one FEC packet. The heavy-tail extension beyond 25%
      // requires the matching cap lift in AllocateFecBudget/rtp_fec, both
      // gated on the same env flag.
      double raw;
      if (p < 0.005) {
        raw = 0.0;
      } else if (p < 0.02) {
        raw = 0.05;
      } else if (p < 0.10) {
        raw = 2.5 * p;
      } else {
        raw = std::min(0.35, 0.25 + (p - 0.10));
      }
      if (p >= 0.005 && (n.rtt_ms >= 100 || f.max_loss_run >= 3))
        raw = std::min(0.35, raw + 0.05);
      // Quantize to whole-percent steps: smaller movements are noise for
      // the hysteresis machinery, not signal.
      desired = std::floor(raw * 100.0 + 0.5) / 100.0;
    } else {
      // Conservative initial bands, exercised by erasure/trace tests. These
      // are deployment tuning parameters, not a guarantee that r/k == loss.
      desired = p < 0.005   ? 0
                : p < 0.015 ? 0.05
                : p < 0.03  ? 0.10
                : p < 0.05  ? 0.15
                : p < 0.08  ? 0.20
                            : 0.25;
      if (p >= 0.005 && (n.rtt_ms >= 100 || f.max_loss_run >= 3))
        desired = std::min(0.25, desired + 0.05);
    }
    // A short RTT gives retransmission a chance, but never disables all
    // protection solely on RTT. There is no remote playout deadline feedback.
    reason = desired == 0 ? FecDecision::kHealthy : FecDecision::kLoss;
  }
  const bool immediate = mode != FecMode::kAdaptive || !fresh ||
                         f.samples < 40 || reason == FecDecision::kCongested;
  if (immediate) {
    ratio_ = desired;
    candidate_ = -1;
    confirmation_count_ = 0;
  } else if (desired != ratio_) {
    if (candidate_ != desired) {
      candidate_ = desired;
      candidate_since_ms_ = n.now_ms;
      confirmation_count_ = 0;
    }
    if (f.feedback_generation != last_feedback_generation_)
      ++confirmation_count_;
    if ((desired > ratio_ && confirmation_count_ >= 2) ||
        (desired < ratio_ && n.now_ms - candidate_since_ms_ >= 3000 &&
         confirmation_count_ >= 2)) {
      ratio_ = desired;
      candidate_ = -1;
    }
  } else {
    candidate_ = -1;
    confirmation_count_ = 0;
  }
  last_feedback_generation_ = f.feedback_generation;
  current_.version = ++version_;
  current_.source_ratio = ratio_;
  current_.keyframe_priority = mode == FecMode::kAdaptive;
  current_.reason = reason;
  return current_;
}

FecProtectionConfig AllocateFecBudget(FecProtectionConfig c, int64_t bps,
                                      double fraction,
                                      double measured_protection_fraction) {
  bps = std::clamp<int64_t>(bps, 0, 1000000000);
  // The 0.35 ceiling exists only for the continuous curve's heavy tail;
  // the legacy ladder never produces ratios above 0.25 anyway, so the cap
  // is behavior-identical for it.
  const double cap = ContinuousFecCurveEnabled() ? 0.35 : 0.25;
  c.source_ratio =
      std::isfinite(c.source_ratio) ? std::clamp(c.source_ratio, 0.0, cap) : 0;
  fraction = std::isfinite(fraction) ? std::clamp(fraction, 0.05, 1.0) : 0.94;
  const double protection = std::clamp(
      std::max(std::isfinite(measured_protection_fraction)
                   ? measured_protection_fraction : 0.0,
               c.source_ratio / (1 + c.source_ratio)), 0.0, 0.5);
  const int64_t media = std::max(bps - bps / 2,
                               static_cast<int64_t>(bps * (1 - protection)));
  // Keep the requested FEC/source ratio inside the combined allowance. The
  // remaining measured protection cost is reserved for retransmissions.
  c.fec_bitrate_bps = std::min<int64_t>(bps - media,
                                      media * c.source_ratio);
  c.rtx_bitrate_bps = bps - media - c.fec_bitrate_bps;
  c.media_bitrate_bps = static_cast<int64_t>(media * fraction);
  return c;
}
void FecRateBudget::Refill(int64_t now_ms) {
  if (last_ms_ >= 0 && now_ms >= last_ms_ && rate_bps_ > 0)
    credit_ = std::min(
        max_credit_, credit_ + double(std::min<int64_t>(now_ms - last_ms_, 1000)) *
                              rate_bps_ / 8000);
  if (now_ms < last_ms_)
    credit_ = 0;
  last_ms_ = now_ms;
}
void FecRateBudget::SetMaxBurstBytes(size_t bytes) {
  max_credit_ = static_cast<double>(bytes);
  credit_ = std::min(credit_, max_credit_);
}
void FecRateBudget::SetRate(int64_t bps, int64_t now_ms) {
  Refill(now_ms);
  bps = std::clamp<int64_t>(bps, 0, 1000000000);
  if (rate_bps_ > 0 && bps < rate_bps_)
    credit_ *= double(bps) / rate_bps_;
  if (!bps)
    credit_ = 0;
  rate_bps_ = bps;
}
bool FecRateBudget::Consume(size_t bytes, int64_t now_ms) {
  if (rate_bps_ < 0)
    return true;
  Refill(now_ms);
  if (bytes > credit_)
    return false;
  credit_ -= bytes;
  return true;
}
} // namespace minirtc
