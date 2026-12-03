// Deterministic regression for probe-only transport feedback on a quiet
// desktop stream.
//
// A periodic ALR probe is a short high-rate burst. If its packet spacing is
// fed to the delay trendline together with sparse media packets, the burst
// tail looks like a standing queue. The delay-based controller then ignores
// the valid high probe result, backs off to the acknowledged media rate, and
// the encoder's low static-content output becomes a self-imposed capacity
// ceiling. Probe reports must be applied as capacity measurements without
// replaying their spacing into the media delay detector.
//
// The remaining cases keep the evidence honest: a low probe on a loaded
// stream still applies, and a real delay ramp made of media packets must
// still reduce the target.
//
// Build/run:
//   xmake b delay_based_bwe_probe_test
//   xmake r delay_based_bwe_probe_test

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "delay_based_bwe.h"

using namespace minirtc;
using namespace minirtc::webrtc;

namespace {
constexpr int64_t kStartBps = 8'000'000;
constexpr int64_t kMediaBps = 350'000;
constexpr int64_t kProbeBps = 12'000'000;
constexpr int kProbePackets = 40;
constexpr int kPacketBytes = 1200;

Timestamp T(int64_t ms) { return Timestamp::Millis(1'000'000 + ms); }

int failures = 0;

void Expect(bool condition, const char* scenario, const char* what,
            int64_t actual, int64_t bound) {
  std::printf("%-28s %-38s actual=%7.3f Mbps bound=%7.3f Mbps\n", scenario,
              what, actual / 1e6, bound / 1e6);
  if (!condition) ++failures;
}

PacketResult Packet(int64_t seq, int64_t send_ms, double delay_ms,
                    int probe_id = -1, int min_probes = -1,
                    int min_bytes = -1) {
  PacketResult result;
  result.sent_packet.sequence_number = seq;
  result.sent_packet.send_time = T(send_ms);
  result.sent_packet.size = DataSize::Bytes(kPacketBytes);
  result.receive_time = T(send_ms + static_cast<int64_t>(delay_ms));
  if (probe_id >= 0) {
    result.sent_packet.pacing_info =
        PacedPacketInfo(probe_id, min_probes, min_bytes);
  }
  return result;
}

class Driver {
 public:
  Driver() {
    bwe_.SetStartBitrate(DataRate::BitsPerSec(kStartBps));
    bwe_.SetMinBitrate(DataRate::BitsPerSec(300'000));
  }

  // Sparse static desktop: ~350 kbps of media, 5 ms one-way delay, feedback
  // every 50 ms. Two packets per report reach the acknowledged-rate floor.
  void RunMedia(int64_t duration_ms, int64_t start_ms = 0,
                double queue_delay_ms = 0.0, bool in_alr = true) {
    for (int64_t elapsed = 0; elapsed < duration_ms; elapsed += 50) {
      TransportPacketsFeedback feedback;
      feedback.feedback_time = T(start_ms + elapsed + 50);
      feedback.data_in_flight = DataSize::Bytes(2 * kPacketBytes);
      for (int i = 0; i < 2; ++i) {
        feedback.packet_feedbacks.push_back(Packet(
            seq_++, start_ms + elapsed + i * 27, 5.0 + queue_delay_ms));
      }
      auto result = bwe_.IncomingPacketFeedbackVector(
          feedback, DataRate::BitsPerSec(kMediaBps), std::nullopt, in_alr);
      if (result.updated) last_target_bps_ = result.target_bitrate.bps();
    }
    now_ms_ = start_ms + duration_ms;
  }

  DelayBasedBwe::Result ProbeBurst(int64_t probe_bps = kProbeBps,
                                   bool in_alr = true) {
    TransportPacketsFeedback feedback;
    feedback.feedback_time = T(now_ms_ + 50);
    feedback.data_in_flight = DataSize::Bytes(kProbePackets * kPacketBytes);
    for (int i = 0; i < kProbePackets; ++i) {
      // The first quarter arrives at the path's 5 ms delay. The rest queues
      // 3 ms per packet up to 90 ms, a shallow burst that must not be read as
      // sustained congestion.
      const double delay_ms = 5.0 + std::max(0.0, (i - 10) * 3.0);
      feedback.packet_feedbacks.push_back(
          Packet(seq_++, now_ms_ + i * 2, delay_ms, /*probe_id=*/7,
                 /*min_probes=*/5, /*min_bytes=*/12'000));
    }
    auto result = bwe_.IncomingPacketFeedbackVector(
        feedback, DataRate::BitsPerSec(kMediaBps),
        DataRate::BitsPerSec(probe_bps), in_alr);
    now_ms_ += 50;
    if (result.updated) last_target_bps_ = result.target_bitrate.bps();
    return result;
  }

  int64_t LastTargetBps() const { return last_target_bps_; }

 private:
  DelayBasedBwe bwe_;
  int64_t seq_ = 1;
  int64_t now_ms_ = 0;
  int64_t last_target_bps_ = kStartBps;
};

void ProbeBurstDoesNotMaskCapacity() {
  Driver driver;
  driver.RunMedia(5000);
  const auto probe = driver.ProbeBurst();
  Expect(probe.updated, "probe-only-feedback", "probe result applied",
         driver.LastTargetBps(), kProbeBps);
  std::printf("%-28s %-38s actual=%s bound=%s\n", "probe-only-feedback",
              "reported as a probe", probe.probe ? "yes" : "no", "yes");
  if (!probe.probe) ++failures;
  Expect(driver.LastTargetBps() >= 11'000'000, "probe-only-feedback",
         "target follows probe >= 11 Mbps", driver.LastTargetBps(),
         11'000'000);

  // Media continues after the burst. The burst must not leave a delayed
  // trendline that keeps reducing the target to the media rate.
  for (int i = 0; i < 10; ++i) driver.RunMedia(50);
  Expect(driver.LastTargetBps() >= 10'000'000, "probe-only-feedback",
         "target after burst >= 10 Mbps", driver.LastTargetBps(),
         10'000'000);
}

void LowProbeDoesNotCollapseApplicationLimited() {
  Driver driver;
  driver.RunMedia(5000);
  const auto probe = driver.ProbeBurst(/*probe_bps=*/2'000'000);
  Expect(!probe.probe, "low-probe-alr", "low probe not adopted", 0, 0);
  Expect(driver.LastTargetBps() >= 7'000'000, "low-probe-alr",
         "target stays >= 7 Mbps", driver.LastTargetBps(), 7'000'000);

  // The same low probe is real evidence when the application is sending at
  // the estimate, so the guard must not hide a genuine capacity reduction.
  Driver loaded;
  loaded.RunMedia(5000, 0, 0.0, /*in_alr=*/false);
  const auto applied = loaded.ProbeBurst(/*probe_bps=*/2'000'000,
                                         /*in_alr=*/false);
  std::printf("%-28s %-38s actual=%s bound=%s\n", "low-probe-loaded",
              "low probe adopted", applied.probe ? "yes" : "no", "yes");
  if (!applied.probe) ++failures;
  Expect(loaded.LastTargetBps() <= 2'100'000, "low-probe-loaded",
         "target follows probe <= 2.1 Mbps", loaded.LastTargetBps(), 2'100'000);
}

void MediaDelayStillBacksOff() {
  Driver driver;
  driver.RunMedia(3000);
  // A real standing queue: each report's media packets arrive progressively
  // later. This is not a probe, so the delay controller must still react.
  for (int i = 0; i < 30; ++i) {
    driver.RunMedia(50, 3000 + i * 50, /*queue_delay_ms=*/5.0 + i * 2.0);
  }
  Expect(driver.LastTargetBps() < 7'000'000, "media-delay",
         "media delay backs off < 7 Mbps", driver.LastTargetBps(),
         7'000'000);
}

}  // namespace

int main() {
  ProbeBurstDoesNotMaskCapacity();
  LowProbeDoesNotCollapseApplicationLimited();
  MediaDelayStillBacksOff();
  if (failures) {
    std::printf("delay_based_bwe_probe_test: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("delay_based_bwe_probe_test: passed");
  return 0;
}
