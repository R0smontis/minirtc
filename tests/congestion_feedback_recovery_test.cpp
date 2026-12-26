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
  Replay(int rtt_ms, NetworkPath path) : half_rtt_ms_(rtt_ms / 2) {
    controller_.SetNetworkPath(path, T(0));
  }

  void SetCap(int64_t bps) {
    controller_.SetMaxTargetBitrate(DataRate::BitsPerSec(bps));
  }
  void SetRtt(int rtt_ms) { half_rtt_ms_ = rtt_ms / 2; }

  void SwitchPath(NetworkPath path) {
    Apply(controller_.SetNetworkPath(path, T(now_ms_)));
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
  int64_t pacing_bps = 0;
  bool low_rtt_direct = false;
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
    if (update.pacer_config) {
      pacing_bps = update.pacer_config->data_rate().bps();
      low_rtt_direct = update.pacer_config->low_rtt_direct;
    }
  }

  CongestionControl controller_{StartingBitrates{}, true, RelayQosConfig{}};
  int half_rtt_ms_;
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

bool Reordering(int rtt_ms, NetworkPath path, const char* name) {
  Replay replay(rtt_ms, path);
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
  Replay replay(10, NetworkPath::kPublicDirect);
  replay.Start();
  replay.SetCap(8'000'000);
  replay.AdvanceTo(1250, Traffic::kClean);
  const auto baseline = replay.target_bps;
  replay.AdvanceTo(10'500, Traffic::kDrop);
  const auto reduced = replay.target_bps;
  const bool backed_off = Check(replay.settled_loss > 0.35f && reduced <= 400'000,
                                "persistent loss backs off", baseline, reduced);
  const bool paced = Check(replay.pacing_bps >= reduced * 110 / 100 &&
                               replay.pacing_bps <= reduced * 114 / 100,
                           "public direct reduces burst rate during loss",
                           reduced, replay.pacing_bps);
  replay.AdvanceTo(19'000, Traffic::kClean);
  const bool recovered = Check(replay.settled_loss == 0.0f &&
                                   replay.target_bps >= reduced * 2,
                               "fresh ACKs recover the floor", reduced,
                               replay.target_bps);
  return backed_off && paced && recovered;
}

bool StartupCap() {
  Replay replay(10, NetworkPath::kPublicDirect);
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

bool LowRttDirectPacing() {
  Replay direct_lan(10, NetworkPath::kLan);
  direct_lan.Start();
  direct_lan.SetCap(8'000'000);
  direct_lan.AdvanceTo(1250, Traffic::kClean);
  const bool lan_boosted =
      Check(direct_lan.target_bps > 0 && direct_lan.low_rtt_direct &&
                direct_lan.pacing_bps >= direct_lan.target_bps * 38 / 10 &&
                direct_lan.pacing_bps <= direct_lan.target_bps * 42 / 10,
            "direct low-RTT uses 4.0x pacing + low_rtt_direct",
            direct_lan.target_bps, direct_lan.pacing_bps);
  Replay jittering_lan(10, NetworkPath::kLan);
  jittering_lan.Start();
  jittering_lan.SetCap(8'000'000);
  jittering_lan.AdvanceTo(1250, Traffic::kClean);
  jittering_lan.SetRtt(16);
  jittering_lan.AdvanceTo(5000, Traffic::kClean);
  const bool jitter_holds_boost =
      Check(jittering_lan.low_rtt_direct,
            "direct pacing keeps its profile through 15-25 ms RTT jitter",
            jittering_lan.target_bps, jittering_lan.pacing_bps);
  jittering_lan.SetRtt(26);
  jittering_lan.AdvanceTo(8750, Traffic::kClean);
  const bool sustained_rtt_exits_boost =
      Check(!jittering_lan.low_rtt_direct,
            "direct pacing exits after sustained RTT exceeds 25 ms",
            jittering_lan.target_bps, jittering_lan.pacing_bps);
  jittering_lan.SetRtt(16);
  jittering_lan.AdvanceTo(12500, Traffic::kClean);
  const bool jitter_does_not_reenter =
      Check(!jittering_lan.low_rtt_direct,
            "direct pacing does not re-enter inside the hysteresis band",
            jittering_lan.target_bps, jittering_lan.pacing_bps);
  jittering_lan.SetRtt(10);
  jittering_lan.AdvanceTo(16250, Traffic::kClean);
  const bool recovered_rtt_reenters =
      Check(jittering_lan.low_rtt_direct,
            "direct pacing re-enters after RTT falls below 15 ms",
            jittering_lan.target_bps, jittering_lan.pacing_bps);

  direct_lan.AdvanceTo(3000, Traffic::kDrop);
  const bool loss_reverts =
      Check(direct_lan.target_bps > 0 && !direct_lan.low_rtt_direct &&
                direct_lan.pacing_bps <= direct_lan.target_bps * 27 / 10,
            "loss reverts pacing to 2.5x and clears low_rtt_direct",
            direct_lan.target_bps, direct_lan.pacing_bps);

  Replay wan(110, NetworkPath::kPublicDirect);
  wan.Start();
  const bool unmeasured_default =
      Check(!wan.low_rtt_direct,
            "unmeasured initial RTT keeps default pacing without low_rtt_direct",
            wan.target_bps, wan.pacing_bps);
  wan.SetCap(8'000'000);
  wan.AdvanceTo(1250, Traffic::kClean);
  const bool wan_default =
      unmeasured_default &&
      Check(wan.target_bps > 0 && !wan.low_rtt_direct &&
                wan.pacing_bps >= wan.target_bps * 13 / 10 &&
                wan.pacing_bps <= wan.target_bps * 14 / 10,
            "public direct uses 1.35x pacing at high RTT", wan.target_bps,
            wan.pacing_bps);

  Replay relay_lan(10, NetworkPath::kRelay);
  relay_lan.Start();
  relay_lan.SetCap(8'000'000);
  relay_lan.AdvanceTo(1250, Traffic::kClean);
  const bool relay_default =
      Check(relay_lan.target_bps > 0 && !relay_lan.low_rtt_direct &&
                relay_lan.pacing_bps >= relay_lan.target_bps * 23 / 10 &&
                relay_lan.pacing_bps <= relay_lan.target_bps * 27 / 10,
            "relay low-RTT keeps 2.5x pacing without low_rtt_direct",
            relay_lan.target_bps, relay_lan.pacing_bps);
  Replay short_wan(10, NetworkPath::kPublicDirect);
  short_wan.Start();
  short_wan.SetCap(8'000'000);
  short_wan.AdvanceTo(1500, Traffic::kClean);
  const bool public_direct =
      Check(!short_wan.low_rtt_direct && short_wan.pacing_bps == 10'800'000,
            "10 ms public link cannot use full-frame LAN pacing",
            short_wan.target_bps, short_wan.pacing_bps);
  short_wan.SwitchPath(NetworkPath::kLan);
  short_wan.AdvanceTo(3000, Traffic::kClean);
  const bool lan_upgrade = short_wan.low_rtt_direct;
  short_wan.SwitchPath(NetworkPath::kPublicDirect);
  const bool reset = Check(
      lan_upgrade && !short_wan.low_rtt_direct &&
          short_wan.pacing_bps == 10'800'000,
      "switching paths resets pacing at equal bitrate",
      short_wan.target_bps, short_wan.pacing_bps);
  return public_direct && reset && lan_boosted && loss_reverts &&
         jitter_holds_boost && sustained_rtt_exits_boost && jitter_does_not_reenter &&
         recovered_rtt_reenters && wan_default && relay_default;
}

bool PublicStartup() {
  CongestionControl cc;
  cc.SetNetworkPath(NetworkPath::kPublicDirect, T(0));
  cc.SetMaxTotalAllocatedBitrate(DataRate::BitsPerSec(10'000'000));
  NetworkAvailability net;
  net.at_time = T(0);
  net.network_available = true;
  cc.OnNetworkAvailability(net);
  cc.OnProcessInterval({T(0)});
  cc.OnSentPacket(kPacketBytes, T(5), PacedPacketInfo::kNotAProbe, true);
  const auto probes = cc.OnProcessInterval({T(100)}).probe_cluster_configs;
  if (probes.size() != 1) return false;
  const auto& probe = probes.front();
  return Check(probe.target_data_rate.bps() == 10'000'000 &&
                   probe.target_duration >= TimeDelta::Millis(30) &&
                   probe.min_probe_delta > TimeDelta::Millis(1),
               "single public startup cluster obeys user cap", 10'000'000,
               probe.target_data_rate.bps());
}

}  // namespace

int main() {
  const bool lan = Reordering(10, NetworkPath::kLan, "LAN reordered receipts");
  const bool wan =
      Reordering(110, NetworkPath::kPublicDirect, "WAN reordered receipts");
  const bool relay = Reordering(110, NetworkPath::kRelay, "relay reordered receipts");
  const bool recovery = RecoverFromLoss();
  const bool cap = StartupCap();
  const bool pacing = LowRttDirectPacing();
  return PublicStartup() && lan && wan && relay && recovery && cap && pacing ? 0 : 1;
}
