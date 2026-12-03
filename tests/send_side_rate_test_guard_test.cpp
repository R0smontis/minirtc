// Narrow regression for the send-side rate-sensitivity test state machine.
//
// It drives the real SendSideBandwidthEstimation directly (no CongestionControl
// or network model) and checks that the controlled target test cannot mask a
// real RTT/severe-loss backoff, cannot run in an application-limited window,
// and cannot turn a feedback gap plus one late sample into a capacity result.
//
// Build/run:
//   xmake b send_side_rate_test_guard_test
//   xmake r send_side_rate_test_guard_test

#include <cstdint>
#include <cstdio>
#include <optional>

#include "send_side_bandwidth_estimation.h"

using namespace minirtc;
using namespace minirtc::webrtc;

namespace {
constexpr int64_t kMbps = 1'000'000;
Timestamp T(int64_t ms) {
  return Timestamp::Millis(1'000'000 + ms);
}

int failures = 0;

void Check(bool condition, const char* scenario, const char* what,
           int64_t actual_bps, int64_t bound_bps) {
  std::printf("%-16s %-32s actual=%7.3f Mbps bound=%7.3f Mbps\n", scenario,
              what, actual_bps / 1e6, bound_bps / 1e6);
  if (!condition) ++failures;
}

struct Harness {
  SendSideBandwidthEstimation bwe;

  void Start(int64_t target_bps = 10 * kMbps, int64_t acked_bps = 9 * kMbps,
             int64_t delay_bps = 20 * kMbps) {
    bwe.SetBitrates(DataRate::BitsPerSec(target_bps),
                    DataRate::BitsPerSec(300'000),
                    DataRate::BitsPerSec(80 * kMbps), T(0));
    bwe.UpdateDelayBasedEstimate(T(0), DataRate::BitsPerSec(delay_bps));
    bwe.SetAcknowledgedRate(DataRate::BitsPerSec(acked_bps), T(0));
    // 6% baseline loss: above the 5% test threshold but below the legacy 10%
    // decrease threshold, so the target is stable before the test.
    bwe.UpdatePacketsLost(6, 100, T(0));
  }

  void Feedback(int64_t ms, BandwidthUsage delay = BandwidthUsage::kBwNormal,
                bool in_alr = false, int lost = -1, int total = -1) {
    if (lost >= 0) bwe.UpdatePacketsLost(lost, total, T(ms));
    TransportPacketsFeedback feedback;
    feedback.feedback_time = T(ms);
    bwe.UpdateLossBasedEstimator(feedback, delay, std::nullopt, in_alr);
  }

  int64_t Target() const { return bwe.target_rate().bps(); }
};

void ScenarioRttBackoff() {
  Harness h;
  h.Start();
  h.Feedback(3000);
  Check(h.Target() > 8'500'000, "rtt-backoff", "test started", h.Target(),
        8'500'000);
  h.bwe.UpdatePropagationRtt(T(4000), TimeDelta::Millis(3500));
  SentPacket sent;
  sent.send_time = T(4000);
  sent.size = DataSize::Bytes(1200);
  sent.data_in_flight = DataSize::Bytes(1200);
  sent.sequence_number = 1;
  h.bwe.OnSentPacket(sent);
  h.Feedback(4000);
  // UpdateEstimate must be allowed to apply the 0.8 RTT backoff.
  Check(h.Target() <= 8'000'000, "rtt-backoff",
        "target after RTT backoff <= 8M", h.Target(), 8'000'000);
  h.Feedback(5600);
  Check(h.Target() <= 8'000'000, "rtt-backoff",
        "RTT backoff not undone at test end", h.Target(), 8'000'000);
}

void ScenarioSevereLoss() {
  Harness h;
  h.Start();
  h.Feedback(3000);
  Check(h.Target() > 8'500'000, "severe-loss", "test started", h.Target(),
        8'500'000);
  h.Feedback(4000, BandwidthUsage::kBwNormal, false, 30, 100);
  Check(h.Target() <= 8'000'000, "severe-loss",
        "target after 30% loss <= 8M", h.Target(), 8'000'000);
  h.Feedback(5600);
  Check(h.Target() <= 8'000'000, "severe-loss",
        "severe loss not undone at test end", h.Target(), 8'000'000);
}

void ScenarioDelayOveruseStaleCeiling() {
  Harness h;
  h.Start();
  h.Feedback(3000);
  h.bwe.UpdateDelayBasedEstimate(T(4000), DataRate::BitsPerSec(8 * kMbps));
  h.Feedback(4000, BandwidthUsage::kBwOverusing);
  Check(h.Target() <= 8'050'000, "delay-overuse",
        "delay cap respected during test", h.Target(), 8'050'000);
  h.Feedback(5000, BandwidthUsage::kBwOverusing, false, 0, 100);
  h.Feedback(5600, BandwidthUsage::kBwOverusing);
  // Capacity recovers. A capacity conclusion taken while overusing would
  // leave a stale ceiling below the normal low-loss ramp.
  h.bwe.UpdateDelayBasedEstimate(T(6000), DataRate::BitsPerSec(20 * kMbps));
  h.Feedback(6000, BandwidthUsage::kBwNormal, false, 0, 100);
  h.Feedback(7000, BandwidthUsage::kBwNormal, false, 0, 100);
  h.Feedback(8000, BandwidthUsage::kBwNormal, false, 0, 100);
  h.Feedback(9000, BandwidthUsage::kBwNormal, false, 0, 100);
  Check(h.Target() >= 9'500'000, "delay-overuse",
        "no stale ceiling after recovery", h.Target(), 9'500'000);
}

void ScenarioInAlr() {
  Harness h;
  // Real light-load desktop: high encoder target, ~4.4 Mbps delivered.
  h.Start(53 * kMbps, 4'400'000, 80 * kMbps);
  h.Feedback(3000, BandwidthUsage::kBwNormal, /*in_alr=*/true);
  Check(h.Target() >= 52 * kMbps, "in-alr",
        "no target step while application-limited", h.Target(), 52 * kMbps);
}

void ScenarioFeedbackGapWithOneSample() {
  Harness h;
  h.Start();
  h.Feedback(3000);
  // No feedback for 2.4 s, then one low-loss sample. The test window is
  // 2.0-2.6 s; a single sample must not become a capacity result.
  h.Feedback(5400, BandwidthUsage::kBwNormal, false, 0, 100);
  Check(h.Target() >= 9'500'000, "feedback-gap",
        "gap aborts test, no capacity hold", h.Target(), 9'500'000);
  h.Feedback(5600);
  Check(h.Target() >= 9'500'000, "feedback-gap",
        "no capacity conclusion after gap", h.Target(), 9'500'000);
}
}  // namespace

int main() {
  ScenarioRttBackoff();
  ScenarioSevereLoss();
  ScenarioDelayOveruseStaleCeiling();
  ScenarioInAlr();
  ScenarioFeedbackGapWithOneSample();
  if (failures) {
    std::printf("send_side_rate_test_guard_test: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("send_side_rate_test_guard_test: passed");
  return 0;
}
