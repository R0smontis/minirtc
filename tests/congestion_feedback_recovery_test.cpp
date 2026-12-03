// Replay RFC 8888 gap reports and late receipts through the production sender.
// Probe traffic is omitted to isolate how ordinary media feedback sets the rate.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <iterator>
#include <limits>
#include <utility>

#include "congestion_control.h"

using namespace minirtc;
using namespace minirtc::webrtc;

namespace {

constexpr int64_t kPacketBytes = 1200;
constexpr int64_t kMissing = std::numeric_limits<int64_t>::max();

Timestamp T(int64_t ms) { return Timestamp::Millis(1'000'000 + ms); }

enum class Traffic { kClean, kReorder, kDrop };

class Replay {
 public:
  Replay(int rtt_ms, bool relay) : half_rtt_ms_(rtt_ms / 2) {
    if (relay) controller_.SetRelayPath(true, T(0));
  }

  void SetCap(int64_t bps) {
    controller_.SetMaxTargetBitrate(DataRate::BitsPerSec(bps));
  }

  void Start() { Apply(controller_.OnProcessInterval({T(0)})); }

  void AdvanceTo(int64_t end_ms, Traffic traffic) {
    for (; now_ms_ <= end_ms; ++now_ms_) {
      credit_ += std::min<int64_t>(8'000'000, target_bps * 94 / 100);
      while (credit_ >= kPacketBytes * 8000) {
        credit_ -= kPacketBytes * 8000;
        Send(traffic);
      }
      if (now_ms_ % 50 == 0) Feedback();
      if (now_ms_ % 100 == 0)
        Apply(controller_.OnProcessInterval({T(now_ms_)}));
    }
  }

  int64_t target_bps = 0;
  float settled_loss = 0.0f;
  int corrected = 0;

 private:
  struct Pending {
    SentPacket sent;
    int64_t receive_ms;
    bool reported_lost = false;
  };

  void Send(Traffic traffic) {
    SentPacket sent;
    sent.sequence_number = ++sequence_;
    sent.send_time = T(now_ms_);
    sent.size = DataSize::Bytes(kPacketBytes);
    const bool affected = sequence_ % 2 == 0;
    // Both delays fit the RTT-scaled grace period, including 50 ms reporting
    // quantization. A gap can nevertheless straddle a loss observation.
    const int reorder_ms = half_rtt_ms_ < 10 ? 125 : 180;
    const int64_t receive_ms =
        affected && traffic == Traffic::kDrop ? kMissing
        : now_ms_ + half_rtt_ms_ +
              (affected && traffic == Traffic::kReorder ? reorder_ms : 0);
    pending_.push_back({sent, receive_ms});
    controller_.OnSentPacket(kPacketBytes, sent.send_time,
                             PacedPacketInfo::kNotAProbe, true,
                             DataSize::Bytes(kPacketBytes * pending_.size()));
  }

  void Feedback() {
    TransportPacketsFeedback report;
    report.feedback_time = T(now_ms_);
    const int64_t cutoff = now_ms_ - half_rtt_ms_;
    for (const auto& packet : pending_) {
      if (packet.receive_ms <= cutoff)
        highest_received_ = packet.sent.sequence_number;
    }
    auto it = pending_.begin();
    while (it != pending_.end() && it->sent.sequence_number <= highest_received_) {
      PacketResult result;
      result.sent_packet = it->sent;
      if (it->receive_ms <= cutoff) {
        result.receive_time = T(it->receive_ms);
        corrected += it->reported_lost;
        report.packet_feedbacks.push_back(result);
        it = pending_.erase(it);
      } else {
        if (!it->reported_lost) report.packet_feedbacks.push_back(result);
        it->reported_lost = true;
        if (it->receive_ms == kMissing)
          it = pending_.erase(it);
        else
          ++it;
      }
    }
    report.data_in_flight =
        DataSize::Bytes(kPacketBytes * std::distance(it, pending_.end()));
    Apply(controller_.OnTransportPacketsFeedback(std::move(report)));
  }

  void Apply(const NetworkControlUpdate& update) {
    if (update.target_rate) {
      target_bps = update.target_rate->target_rate.bps();
      settled_loss = update.target_rate->network_estimate.loss_rate_ratio;
    }
  }

  CongestionControl controller_{StartingBitrates{}, true, RelayQosConfig{}};
  const int half_rtt_ms_;
  int64_t now_ms_ = 1;
  int64_t credit_ = 0;
  int64_t sequence_ = 0;
  int64_t highest_received_ = 0;
  std::deque<Pending> pending_;
};

bool Check(bool condition, const char* name, int64_t before, int64_t after) {
  std::printf("%s %s, rate %lld -> %lld bps\n", condition ? "PASS" : "FAIL",
              name, static_cast<long long>(before), static_cast<long long>(after));
  return condition;
}

bool Reordering(int rtt_ms, bool relay, const char* name) {
  Replay replay(rtt_ms, relay);
  replay.Start();
  replay.SetCap(8'000'000);
  replay.AdvanceTo(1250, Traffic::kClean);
  const auto baseline = replay.target_bps;
  replay.AdvanceTo(10'500, Traffic::kReorder);
  return Check(replay.corrected > 100 && replay.settled_loss == 0.0f &&
                   replay.target_bps >= baseline * 8 / 10,
               name, baseline, replay.target_bps);
}

bool RecoverFromLoss() {
  Replay replay(10, false);
  replay.Start();
  replay.SetCap(8'000'000);
  replay.AdvanceTo(1250, Traffic::kClean);
  const auto baseline = replay.target_bps;
  replay.AdvanceTo(10'500, Traffic::kDrop);
  const auto reduced = replay.target_bps;
  const bool backed_off = Check(replay.settled_loss > 0.35f && reduced <= 400'000,
                                "persistent loss backs off", baseline, reduced);
  replay.AdvanceTo(19'000, Traffic::kClean);
  const bool recovered = Check(replay.settled_loss == 0.0f &&
                                   replay.target_bps >= reduced * 2,
                               "fresh ACKs recover the floor", reduced,
                               replay.target_bps);
  return backed_off && recovered;
}

bool StartupCap() {
  Replay replay(10, false);
  replay.SetCap(300'000);
  replay.Start();
  const auto initial = replay.target_bps;
  replay.AdvanceTo(1000, Traffic::kClean);
  const bool held = Check(initial == 300'000 && replay.target_bps == 300'000,
                          "pre-start cap holds through ACKs", initial,
                          replay.target_bps);
  replay.SetCap(2'000'000);
  replay.AdvanceTo(9500, Traffic::kClean);
  const bool lifted = Check(replay.target_bps > 400'000 &&
                                replay.target_bps <= 2'000'000,
                            "lifted cap permits growth", initial,
                            replay.target_bps);
  return held && lifted;
}

}  // namespace

int main() {
  const bool lan = Reordering(10, false, "LAN reordered receipts");
  const bool wan = Reordering(110, false, "WAN reordered receipts");
  const bool relay = Reordering(110, true, "relay reordered receipts");
  const bool recovery = RecoverFromLoss();
  const bool cap = StartupCap();
  return lan && wan && relay && recovery && cap ? 0 : 1;
}
