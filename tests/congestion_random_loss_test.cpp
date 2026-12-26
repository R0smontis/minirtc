// Deterministic replay of the production send-side congestion controller.
//
// The harness drives the real CongestionControl (delay-based BWE, loss-based
// BWE v2, probe controller, loss tracker) with a paced video sender and
// synthetic transport feedback. It deliberately separates these conditions:
//
//   * random loss with healthy delay/RTT but a high-capacity path (5-18%),
//   * a static desktop encoding ~350 kbps against an 8 Mbps target, with and
//     without random loss, so the encoded output cannot become the estimate,
//   * a low-output stream with a shallow probe-burst queue, plus a no-probe
//     control, so probe spacing cannot become a media delay trend,
//   * near-demand strict policers (6.8 and 7.2 Mbps against 8 Mbps demand),
//   * a 10 -> 6.8 -> 10 Mbps capacity step,
//   * a public uplink dropping from 36 to 10 Mbps, with and without recovery,
//   * real congestion (a 1 Mbps queue/tail-drop bottleneck),
//   * a strict 1 Mbps policer (drop without queue delay) and 25% loss,
//   * no feedback after a warm-up period.
//
// The production controller distinguishes random loss from a rate-dependent
// policer with controlled media-rate steps (2.6 s test: 2.0 s settle plus a
// 0.6 s sample), not extra probe bursts. Probe counters below therefore cover
// startup/ALR clusters only. FEC/RTX protection overhead is not modelled;
// `total` is media plus probe packets.
//
// The assertions are broad on purpose. They pin the control decision (keep
// capacity under random loss; detect rate-dependent loss; back off under real
// congestion; do not ramp without feedback), not a specific estimator value.
//
// Build/run:
//   xmake b congestion_random_loss_test && xmake r congestion_random_loss_test
// or compile the narrow object set listed in the xmake target directly.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <set>
#include <utility>
#include <vector>

#include "congestion_control.h"

using namespace minirtc;
using namespace minirtc::webrtc;

namespace {

constexpr int kPacketBytes = 1200;
constexpr int64_t kBps = 1'000'000;

// SplitMix64-derived uniform values: deterministic across platforms and runs.
struct Rng {
  uint64_t state;
  explicit Rng(uint64_t seed) : state(seed) {}
  double Next() {
    state += 0x9E3779B97F4A7C15ull;
    uint64_t x = state;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return ((x ^ (x >> 31)) >> 11) * (1.0 / 9007199254740992.0);
  }
};

struct Scenario {
  const char* name = "";
  double loss = 0.0;          // independent per-packet loss
  int64_t capacity_bps = 0;   // >0: bottleneck capacity
  bool no_queue = false;      // bottleneck is a strict policer
  int64_t rtt_ms = 10;
  int64_t duration_ms = 30'000;
  int64_t feedback_interval_ms = 50;
  int64_t no_feedback_after_ms = -1;
  // Isolate feedback-driven rate changes from the separate RTT timeout.
  bool feedback_targets_only = false;
  bool closed_loop = true;    // sender follows the controller target
  double sender_scale = 0.94;
  int64_t max_send_bps = 8'000'000;
  // Content/encoder-limited output: the application cannot produce more
  // than this regardless of the network estimate (static desktop content).
  int64_t app_limited_bps = 0;
  // Adds a receive-side ramp to each probe burst. This models a shallow queue
  // absorbing a short probe burst; the spacing must not be treated as
  // sustained media congestion.
  int64_t probe_queue_ramp_ms = 0;
  bool probe_disabled = false;
  NetworkPath path = NetworkPath::kLan;
  int queue_ms = 200;
  int bucket_packets = 2;
  // Optional step changes for capacity-drop/recovery replays. Times are
  // milliseconds after the start; the last matching step wins.
  int64_t step1_ms = -1;
  int64_t capacity_after_step1_bps = 0;
  int64_t step2_ms = -1;
  int64_t capacity_after_step2_bps = 0;
};

struct Stats {
  int64_t peak_target = 0;
  int64_t peak_probe = 0;
  int64_t sent_t28 = 0;
  int64_t sent_at_40s = 0;
  int64_t lost_at_40s = 0;
  int64_t t5 = 0;
  int64_t t10 = 0;
  int64_t t20 = 0;
  int64_t t30 = 0;
  int64_t t50 = 0;
  int64_t final = 0;
  int64_t sent_t5 = 0;
  int64_t sent_t10 = 0;
  int64_t sent_t20 = 0;
  int64_t sent_t30 = 0;
  int64_t sent_t40 = 0;
  int64_t sent_t50 = 0;
  int64_t delivered_t10 = 0;
  int64_t delivered_t20 = 0;
  int64_t delivered_t30 = 0;
  int64_t delivered_t40 = 0;
  int64_t delivered_t50 = 0;
  int64_t total_t10 = 0;
  int64_t total_t20 = 0;
  int64_t total_t30 = 0;
  int64_t total_t40 = 0;
  int64_t total_t50 = 0;
  int64_t probe_t10 = 0;
  int64_t probe_t20 = 0;
  int64_t probe_packets = 0;
  int64_t probe_clusters = 0;
  int64_t probe_duration_ms = 0;
  int64_t min_after_2s = INT64_MAX;
  int64_t sent = 0;
  int64_t lost = 0;
  int64_t queue_drop = 0;
  int64_t probes = 0;
};

struct FeedbackPacket {
  int64_t seq = 0;
  Timestamp send_time = Timestamp::MinusInfinity();
  DataSize size = DataSize::Zero();
  bool received = false;
  Timestamp receive_time = Timestamp::PlusInfinity();
  int probe_id = -1;
  int probe_min_probes = -1;
  int probe_min_bytes = -1;
};

struct ScheduledProbe {
  double due_ms = 0;
  int id = 0;
  int remaining = 0;
  int total = 0;
  int min_probes = 0;
  int min_bytes = 0;
  double interval_ms = 1;
};

class Replay {
 public:
  explicit Replay(Scenario scenario)
      : scenario_(scenario),
        rng_(0x5EED1234ull),
        cc_(StartingBitrates{8'000'000, 1'500'000},
            /*disable_receiver_padding_probing=*/true),
        target_bps_(scenario.path == NetworkPath::kRelay ? 1'500'000 : 8'000'000),
        send_credit_bytes_(0.0),
        next_seq_(1),
        start_ms_(1'000'000),
        outstanding_bytes_(0) {}

  Stats Run() {
    window_start_ms_ = start_ms_;
    cc_.SetNetworkPath(scenario_.path, Timestamp::Millis(start_ms_));
    if (scenario_.path == NetworkPath::kPublicDirect) {
      cc_.SetMaxTotalAllocatedBitrate(
          DataRate::BitsPerSec(scenario_.max_send_bps));
    }
    NetworkAvailability available;
    available.network_available = true;
    available.at_time = Timestamp::Millis(start_ms_);
    auto availability_update = cc_.OnNetworkAvailability(available);
    Apply(availability_update, start_ms_);
    Process(start_ms_);

    const int64_t end = start_ms_ + scenario_.duration_ms;
    for (int64_t now = start_ms_; now < end; ++now) {
      OnTick(now);
    }
    stats_.final = target_bps_;
    return stats_;
  }

 private:
  void Process(int64_t now) {
    ProcessInterval msg;
    msg.at_time = Timestamp::Millis(now);
    auto update = cc_.OnProcessInterval(msg);
    if (scenario_.feedback_targets_only) update.target_rate.reset();
    Apply(update, now);
  }

  void Apply(const NetworkControlUpdate& update, int64_t now) {
    if (update.target_rate) {
      target_bps_ = std::max<int64_t>(5000, update.target_rate->target_rate.bps());
      stats_.peak_target = std::max(stats_.peak_target, target_bps_);
    }
    if (scenario_.probe_disabled) return;
    for (const auto& config : update.probe_cluster_configs) {
      stats_.peak_probe = std::max(stats_.peak_probe, config.target_data_rate.bps());
      if (!scheduled_probe_ids_.insert(config.id).second) continue;
      ScheduledProbe p;
      p.id = config.id;
      const int64_t duration_ms =
          std::max<int64_t>(1, config.target_duration.ms());
      // The pacer sends until both the minimum probe count and the duration's
      // worth of bytes are covered. Model that rather than a fixed 5 packets.
      p.min_bytes = static_cast<int>(
          config.target_data_rate.bps() / 8 * duration_ms / 1000);
      p.min_probes = config.target_probe_count;
      p.remaining = std::max<int>(
          config.target_probe_count,
          static_cast<int>((p.min_bytes + kPacketBytes - 1) / kPacketBytes));
      p.total = p.remaining;
      p.interval_ms =
          std::max(0.05, double(duration_ms) / std::max(1, p.remaining));
      p.due_ms = now;
      ++stats_.probe_clusters;
      stats_.probe_duration_ms += duration_ms;
      probes_.push_back(p);
    }
  }

  int64_t CapacityAt(int64_t now) const {
    const int64_t elapsed = now - start_ms_;
    if (scenario_.step2_ms >= 0 && elapsed >= scenario_.step2_ms)
      return scenario_.capacity_after_step2_bps;
    if (scenario_.step1_ms >= 0 && elapsed >= scenario_.step1_ms)
      return scenario_.capacity_after_step1_bps;
    return scenario_.capacity_bps;
  }

  void SendPacket(int64_t now, int probe_id, int min_probes, int min_bytes,
                  int probe_index = -1, int probe_total = 0) {
    FeedbackPacket packet;
    packet.seq = next_seq_++;
    packet.send_time = Timestamp::Millis(now);
    packet.size = DataSize::Bytes(kPacketBytes);
    packet.probe_id = probe_id;
    packet.probe_min_probes = min_probes;
    packet.probe_min_bytes = min_bytes;

    int64_t queue_delay_ms = 0;
    const int64_t capacity_bps = CapacityAt(now);
    bool drop = rng_.Next() < scenario_.loss;
    if (!drop && capacity_bps > 0) {
      if (scenario_.no_queue) {
        // Strict token-bucket policer: no standing queue, no added delay.
        if (policer_credit_bytes_ >= kPacketBytes) {
          policer_credit_bytes_ -= kPacketBytes;
        } else {
          drop = true;
          ++stats_.queue_drop;
        }
      } else {
        const int64_t capacity_bytes_per_ms = capacity_bps / 8000;
        if (queue_bytes_ + kPacketBytes <= capacity_bytes_per_ms * scenario_.queue_ms) {
          queue_bytes_ += kPacketBytes;
          queue_delay_ms =
              queue_bytes_ / std::max<int64_t>(1, capacity_bytes_per_ms);
        } else {
          drop = true;
          ++stats_.queue_drop;
        }
      }
    }

    if (!drop && probe_id >= 0 && scenario_.probe_queue_ramp_ms > 0 &&
        probe_total > 0) {
      // The first probe packet sees the path latency; later packets queue
      // behind the burst. The ramp is local to the burst and drains before
      // the next media report.
      queue_delay_ms += static_cast<int64_t>(
          scenario_.probe_queue_ramp_ms * probe_index /
          std::max(1, probe_total - 1));
    }

    if (!drop) {
      packet.received = true;
      packet.receive_time =
          Timestamp::Millis(now + scenario_.rtt_ms / 2 + queue_delay_ms);
    } else {
      ++stats_.lost;
    }
    ++stats_.sent;
    if (probe_id >= 0) {
      ++stats_.probes;
      ++stats_.probe_packets;
      window_probe_bytes_ += kPacketBytes;
    } else {
      window_media_bytes_ += kPacketBytes;
      if (!drop) window_delivered_bytes_ += kPacketBytes;
    }
    outstanding_bytes_ += kPacketBytes;
    in_flight_.push_back(packet);
    cc_.OnSentPacket(kPacketBytes, Timestamp::Millis(now), probe_id,
                     /*is_video=*/true,
                     DataSize::Bytes(outstanding_bytes_));
  }

  void SendScheduledProbe(int64_t now) {
    while (!probes_.empty() && probes_.front().due_ms <= now + 0.999) {
      ScheduledProbe& p = probes_.front();
      SendPacket(now, p.id, p.min_probes, p.min_bytes, p.total - p.remaining,
                 p.total);
      --p.remaining;
      p.due_ms += p.interval_ms;
      if (p.remaining <= 0) {
        cc_.OnProbeCompleted(p.id, p.total, Timestamp::Millis(now));
        probes_.pop_front();
      }
    }
  }

  void EmitFeedback(int64_t now) {
    TransportPacketsFeedback feedback;
    feedback.feedback_time = Timestamp::Millis(now);
    // 'now' is sender time. Include the report's return journey as well as
    // the packet's forward journey, while keeping receiver timestamps intact.
    const Timestamp cutoff = Timestamp::Millis(now - scenario_.rtt_ms);
    const Timestamp report_time =
        cutoff + TimeDelta::Millis(scenario_.rtt_ms / 2);
    int64_t reported_bytes = 0;
    for (auto it = in_flight_.begin(); it != in_flight_.end();) {
      if (it->send_time > cutoff) break;
      // A probe burst absorbed by a shallow queue arrives after the feedback
      // that would otherwise cover its send time. Keep it in flight until the
      // arrival actually happens; reporting a future receive time would make
      // the receive-rate sample meaningless.
      if (it->received && it->receive_time > report_time) {
        ++it;
        continue;
      }
      PacketResult result;
      result.sent_packet.sequence_number = it->seq;
      result.sent_packet.send_time = it->send_time;
      result.sent_packet.size = it->size;
      result.sent_packet.data_in_flight = DataSize::Bytes(outstanding_bytes_);
      if (it->probe_id >= 0) {
        result.sent_packet.pacing_info =
            PacedPacketInfo(it->probe_id, it->probe_min_probes,
                            it->probe_min_bytes);
      }
      if (it->received) {
        result.receive_time = it->receive_time;
      }
      // A final loss report also retires the packet from bytes in flight.
      reported_bytes += kPacketBytes;
      feedback.packet_feedbacks.push_back(result);
      it = in_flight_.erase(it);
    }
    outstanding_bytes_ -= reported_bytes;
    feedback.data_in_flight = DataSize::Bytes(outstanding_bytes_);
    if (feedback.packet_feedbacks.empty()) return;

    auto update = cc_.OnTransportPacketsFeedback(std::move(feedback));
    Apply(update, now);
  }

  void OnTick(int64_t now) {
    SendScheduledProbe(now);

    if (scenario_.closed_loop) {
      int64_t offered = std::min<int64_t>(
          scenario_.max_send_bps,
          static_cast<int64_t>(target_bps_ * scenario_.sender_scale));
      if (scenario_.app_limited_bps > 0)
        offered = std::min(offered, scenario_.app_limited_bps);
      send_credit_bytes_ += double(offered) / 8.0 / 1000.0;
    } else {
      send_credit_bytes_ += 8'000'000.0 / 8.0 / 1000.0;
    }

    const int64_t capacity_bps = CapacityAt(now);
    if (capacity_bps > 0) {
      if (scenario_.no_queue) {
        policer_credit_bytes_ = std::min<int64_t>(
            kPacketBytes * scenario_.bucket_packets,
            policer_credit_bytes_ + capacity_bps / 8000);
      } else {
        queue_bytes_ =
            std::max<int64_t>(0, queue_bytes_ - capacity_bps / 8000);
      }
    }

    while (send_credit_bytes_ >= kPacketBytes) {
      send_credit_bytes_ -= kPacketBytes;
      SendPacket(now, -1, -1, -1);
    }

    if (now % 100 == 0) Process(now);
    if (scenario_.feedback_interval_ms > 0 &&
        now % scenario_.feedback_interval_ms == 0 &&
        (scenario_.no_feedback_after_ms < 0 ||
         now - start_ms_ <= scenario_.no_feedback_after_ms)) {
      EmitFeedback(now);
    }

    if (now % 1000 == 0) {
      const int64_t window_ms = now - window_start_ms_;
      const int64_t sent_media_bps =
          window_ms > 0 ? window_media_bytes_ * 8 * 1000 / window_ms : 0;
      const int64_t delivered_bps =
          window_ms > 0 ? window_delivered_bytes_ * 8 * 1000 / window_ms : 0;
      const int64_t total_bps =
          window_ms > 0
              ? (window_media_bytes_ + window_probe_bytes_) * 8 * 1000 / window_ms
              : 0;
      const int64_t probe_bps =
          window_ms > 0 ? window_probe_bytes_ * 8 * 1000 / window_ms : 0;
      const int64_t sample = now - start_ms_;
      if (sample == 5000) stats_.sent_t5 = sent_media_bps;
      if (sample == 10'000) {
        stats_.sent_t10 = sent_media_bps;
        stats_.delivered_t10 = delivered_bps;
        stats_.total_t10 = total_bps;
        stats_.probe_t10 = probe_bps;
      }
      if (sample == 20'000) {
        stats_.sent_t20 = sent_media_bps;
        stats_.delivered_t20 = delivered_bps;
        stats_.total_t20 = total_bps;
        stats_.probe_t20 = probe_bps;
      }
      if (sample == 28'000) stats_.sent_t28 = sent_media_bps;
      if (sample == 30'000) {
        stats_.sent_t30 = sent_media_bps;
        stats_.total_t30 = total_bps;
        stats_.delivered_t30 = delivered_bps;
      }
      if (sample == 40'000) {
        stats_.sent_at_40s = stats_.sent;
        stats_.lost_at_40s = stats_.lost;
        stats_.sent_t40 = sent_media_bps;
        stats_.total_t40 = total_bps;
        stats_.delivered_t40 = delivered_bps;
      }
      if (sample == 50'000) {
        stats_.sent_t50 = sent_media_bps;
        stats_.total_t50 = total_bps;
        stats_.delivered_t50 = delivered_bps;
      }
      window_media_bytes_ = 0;
      window_probe_bytes_ = 0;
      window_delivered_bytes_ = 0;
      window_start_ms_ = now;
    }

    const int64_t elapsed = now - start_ms_;
    if (elapsed == 5000) stats_.t5 = target_bps_;
    if (elapsed == 10'000) stats_.t10 = target_bps_;
    if (elapsed == 20'000) stats_.t20 = target_bps_;
    if (elapsed == 30'000) stats_.t30 = target_bps_;
    if (elapsed == 50'000) stats_.t50 = target_bps_;
    if (elapsed >= 2000)
      stats_.min_after_2s = std::min(stats_.min_after_2s, target_bps_);
  }

  Scenario scenario_;
  Rng rng_;
  CongestionControl cc_;
  int64_t target_bps_;
  double send_credit_bytes_;
  int64_t next_seq_;
  int64_t start_ms_;
  int64_t outstanding_bytes_;
  int64_t queue_bytes_ = 0;
  int64_t policer_credit_bytes_ = 0;
  int64_t window_media_bytes_ = 0;
  int64_t window_probe_bytes_ = 0;
  int64_t window_delivered_bytes_ = 0;
  int64_t window_start_ms_ = 0;
  std::deque<FeedbackPacket> in_flight_;
  std::deque<ScheduledProbe> probes_;
  std::set<int> scheduled_probe_ids_;
  Stats stats_;
};

int failures = 0;

void Expect(bool condition, const char* scenario, const char* what,
            int64_t actual, int64_t bound) {
  if (!condition) {
    std::printf("FAIL %s: %s actual=%lld bound=%lld\n", scenario, what,
                (long long)actual, (long long)bound);
    ++failures;
  }
}

Stats Run(const Scenario& scenario) {
  Replay replay(scenario);
  const Stats stats = replay.Run();
  std::printf(
      "%-18s target[t5,t10,t20,t30,t50]=[%5lld,%5lld,%5lld,%5lld,%5lld] "
      "media_sent[t10,t20,t30]=[%5lld,%5lld,%5lld] "
      "total[t10,t20,t30]=[%5lld,%5lld,%5lld] "
      "probe[t10,t20]=[%4lld,%4lld] "
      "delivered[t10,t20,t30]=[%5lld,%5lld,%5lld] sent=%6lld lost=%5lld "
      "loss=%.2f%% qdrop=%5lld probe_pkts=%lld clusters=%lld probe_ms=%lld\n",
      scenario.name, (long long)(stats.t5 / 1000),
      (long long)(stats.t10 / 1000), (long long)(stats.t20 / 1000),
      (long long)(stats.t30 / 1000), (long long)(stats.t50 / 1000),
      (long long)(stats.sent_t10 / 1000), (long long)(stats.sent_t20 / 1000),
      (long long)(stats.sent_t30 / 1000), (long long)(stats.total_t10 / 1000),
      (long long)(stats.total_t20 / 1000), (long long)(stats.total_t30 / 1000),
      (long long)(stats.probe_t10 / 1000), (long long)(stats.probe_t20 / 1000),
      (long long)(stats.delivered_t10 / 1000),
      (long long)(stats.delivered_t20 / 1000),
      (long long)(stats.delivered_t30 / 1000), (long long)stats.sent,
      (long long)stats.lost,
      stats.sent > 0 ? 100.0 * stats.lost / stats.sent : 0.0,
      (long long)stats.queue_drop, (long long)stats.probe_packets,
      (long long)stats.probe_clusters, (long long)stats.probe_duration_ms);
  return stats;
}

}  // namespace

int main() {
  // Test ACK-driven growth in isolation and with capacity probes enabled.
  struct PublicPath {
    const char* name;
    bool policer;
    bool probes;
    int rtt_ms;
    bool recovers;
  };
  constexpr PublicPath paths[] = {
      {"public-queue", false, false, 10, true},
      {"public-policer", true, false, 10, true},
      {"public-probes", false, true, 10, true},
      {"public-long-rtt", false, true, 140, true},
      {"public-held", false, true, 10, false},
  };
  for (const auto& path : paths) {
    Scenario s;
    s.name = path.name;
    s.path = NetworkPath::kPublicDirect;
    s.rtt_ms = path.rtt_ms;
    s.max_send_bps = 60 * kBps;
    s.capacity_bps = 36 * kBps;
    s.step1_ms = 22'000;
    s.capacity_after_step1_bps = 10 * kBps;
    s.step2_ms = path.recovers ? 28'500 : -1;
    s.capacity_after_step2_bps = 36 * kBps;
    s.duration_ms = 51'000;
    s.no_queue = path.policer;
    s.queue_ms = 22;
    s.bucket_packets = 10;
    s.feedback_interval_ms = 25;
    s.probe_disabled = !path.probes;
    const Stats st = Run(s);
    Expect(st.delivered_t20 >= 27 * kBps, s.name, "fills initial path",
           st.delivered_t20, 27 * kBps);
    Expect(st.sent_t28 < 12 * kBps, s.name, "backs off", st.sent_t28, 12 * kBps);
    if (path.recovers) {
      const auto recovered = std::min(st.delivered_t40, st.delivered_t50);
      Expect(recovered >= 26 * kBps, s.name, "recovers above 26 Mbps",
             recovered, 26 * kBps);
    } else {
      const auto sent = std::max(st.sent_t40, st.sent_t50);
      Expect(sent <= 11 * kBps, s.name, "respects sustained bottleneck",
             sent, 11 * kBps);
      Expect(st.delivered_t50 >= 7 * kBps, s.name, "uses remaining capacity",
             st.delivered_t50, 7 * kBps);
    }
    Expect(st.lost * 100 < st.sent * 4, s.name, "bounded loss during steps",
           st.lost, st.sent * 4 / 100);
    const auto tail_lost = st.lost - st.lost_at_40s;
    const auto tail_sent = st.sent - st.sent_at_40s;
    Expect(tail_lost * 100 < tail_sent, s.name, "settled loss below 1%",
           tail_lost, tail_sent / 100);
  }

  {
    Scenario s;
    s.name = "public-user-cap";
    s.path = NetworkPath::kPublicDirect;
    s.max_send_bps = 33 * kBps;
    s.duration_ms = 21'000;
    const Stats st = Run(s);
    Expect(st.peak_target <= s.max_send_bps && st.peak_probe <= s.max_send_bps,
           s.name, "probe and target obey cap",
           std::max(st.peak_target, st.peak_probe), s.max_send_bps);
    Expect(st.delivered_t20 >= 28 * kBps, s.name, "uses available budget",
           st.delivered_t20, 28 * kBps);
  }
  // A static desktop encodes well below the controller target. With a healthy
  // path this is application-limited, not network-limited: the target must not
  // be ratcheted down to the encoder's output rate.
  {
    Scenario s;
    s.name = "app-limited-static";
    s.app_limited_bps = 350'000;
    s.loss = 0.10;
    s.duration_ms = 31'000;
    const Stats st = Run(s);
    Expect(st.t5 >= 4 * kBps, s.name, "target@5s >= 4Mbps", st.t5,
           4 * kBps);
    Expect(st.t10 >= 4 * kBps, s.name, "target@10s >= 4Mbps", st.t10,
           4 * kBps);
    Expect(st.t20 >= 4 * kBps, s.name, "target@20s >= 4Mbps", st.t20,
           4 * kBps);
    Expect(st.t30 >= 4 * kBps, s.name, "target@30s >= 4Mbps", st.t30,
           4 * kBps);
  }
  {
    Scenario s;
    s.name = "app-limited-loss15";
    s.app_limited_bps = 350'000;
    s.loss = 0.15;
    s.duration_ms = 21'000;
    const Stats st = Run(s);
    Expect(st.t5 >= 4 * kBps, s.name, "target@5s >= 4Mbps", st.t5,
           4 * kBps);
    Expect(st.t10 >= 4 * kBps, s.name, "target@10s >= 4Mbps", st.t10,
           4 * kBps);
    Expect(st.t20 >= 4 * kBps, s.name, "target@20s >= 4Mbps", st.t20,
           4 * kBps);
  }

  {
    Scenario s;
    s.name = "app-loss15-noprobe";
    s.app_limited_bps = 350'000;
    s.loss = 0.15;
    s.probe_disabled = true;
    s.duration_ms = 21'000;
    const Stats st = Run(s);
    Expect(st.t5 >= 4 * kBps, s.name, "target@5s >= 4Mbps", st.t5,
           4 * kBps);
    Expect(st.t10 >= 4 * kBps, s.name, "target@10s >= 4Mbps", st.t10,
           4 * kBps);
    Expect(st.t20 >= 4 * kBps, s.name, "target@20s >= 4Mbps", st.t20,
           4 * kBps);
  }

  // A probe burst absorbed by a shallow queue must not be mistaken for a
  // sustained media delay trend. The stream stays application-limited, so a
  // false overuse would otherwise lock the target to the encoded output.
  {
    Scenario s;
    s.name = "probe-low-load";
    s.app_limited_bps = 350'000;
    s.probe_queue_ramp_ms = 120;
    s.duration_ms = 21'000;
    const Stats st = Run(s);
    Expect(st.t5 >= 4 * kBps, s.name, "target@5s >= 4Mbps", st.t5,
           4 * kBps);
    Expect(st.t10 >= 4 * kBps, s.name, "target@10s >= 4Mbps", st.t10,
           4 * kBps);
    Expect(st.t20 >= 4 * kBps, s.name, "target@20s >= 4Mbps", st.t20,
           4 * kBps);
  }

  // Random loss with a high-capacity, low-latency path: delay evidence says
  // the path is healthy, so loss must not ratchet the media send down.
  {
    Scenario s;
    s.name = "random-10pct";
    s.loss = 0.10;
    s.duration_ms = 60'000;
    const Stats st = Run(s);
    Expect(st.sent_t10 >= 4 * kBps, s.name, "sent@10s >= 4Mbps", st.sent_t10,
           4 * kBps);
    Expect(st.sent_t30 >= 4 * kBps, s.name, "sent@30s >= 4Mbps", st.sent_t30,
           4 * kBps);
    Expect(st.sent_t50 >= 4 * kBps, s.name, "sent@50s >= 4Mbps", st.sent_t50,
           4 * kBps);
    Expect(st.delivered_t20 >= 3 * kBps, s.name,
           "delivered@20s >= 3Mbps", st.delivered_t20, 3 * kBps);
  }
  {
    Scenario s;
    s.name = "random-15pct";
    s.loss = 0.15;
    s.duration_ms = 60'000;
    const Stats st = Run(s);
    Expect(st.sent_t10 >= 4 * kBps, s.name, "sent@10s >= 4Mbps", st.sent_t10,
           4 * kBps);
    Expect(st.sent_t30 >= 4 * kBps, s.name, "sent@30s >= 4Mbps", st.sent_t30,
           4 * kBps);
    Expect(st.sent_t50 >= 4 * kBps, s.name, "sent@50s >= 4Mbps", st.sent_t50,
           4 * kBps);
    Expect(st.delivered_t20 >= 3 * kBps, s.name,
           "delivered@20s >= 3Mbps", st.delivered_t20, 3 * kBps);
  }

  // Relay profile with the same random-loss path: the shared estimator must
  // not fall to the relay start rate's floor merely because loss persists.
  {
    Scenario s;
    s.name = "relay-random-10";
    s.loss = 0.10;
    s.path = NetworkPath::kRelay;
    s.duration_ms = 60'000;
    const Stats st = Run(s);
    Expect(st.sent_t20 >= 1 * kBps, s.name, "sent@20s >= 1Mbps", st.sent_t20,
           1 * kBps);
    Expect(st.sent_t20 <= 8 * kBps, s.name, "sent@20s <= 8Mbps", st.sent_t20,
           8 * kBps);
  }

  // Near-demand policers: capacity is just below the 8 Mbps application
  // demand, so loss is in the same 10-15% band as random loss but is
  // rate-dependent. The controller must not keep treating it as noise.
  for (const auto& step : std::vector<std::pair<const char*, int64_t>>{
           {"policer-6.8M", 6'800'000}, {"policer-7.2M", 7'200'000}}) {
    Scenario s;
    s.name = step.first;
    s.capacity_bps = step.second;
    s.no_queue = true;
    s.duration_ms = 60'000;
    const Stats st = Run(s);
    const bool six_eight = std::strcmp(s.name, "policer-6.8M") == 0;
    Expect(st.sent_t30 <= (six_eight ? 7'000'000 : 7'500'000), s.name,
           "sent@30s at/below policer", st.sent_t30,
           six_eight ? 7'000'000 : 7'500'000);
    Expect(st.delivered_t20 >= (six_eight ? 6'200'000 : 6'900'000), s.name,
           "delivered@20s near policer", st.delivered_t20,
           six_eight ? 6'200'000 : 6'900'000);
    std::printf("  %s cap=%lld kbps steady: media=%lld total=%lld delivered=%lld\n",
                s.name, (long long)(step.second / 1000),
                (long long)(st.sent_t20 / 1000),
                (long long)(st.total_t20 / 1000),
                (long long)(st.delivered_t20 / 1000));
  }

  // Capacity drops from 10 to 6.8 Mbps, then recovers. Demand stays 8 Mbps.
  {
    Scenario s;
    s.name = "policer-step-10-6.8-10";
    s.capacity_bps = 10 * kBps;
    s.no_queue = true;
    s.step1_ms = 10'000;
    s.capacity_after_step1_bps = 6'800'000;
    s.step2_ms = 30'000;
    s.capacity_after_step2_bps = 10 * kBps;
    s.duration_ms = 60'000;
    const Stats st = Run(s);
    std::printf("  step evidence (media/delivered): "
                "t10=%lld/%lld t20=%lld/%lld t30=%lld/%lld "
                "t40=%lld/%lld t50=%lld/%lld\n",
                (long long)(st.sent_t10 / 1000),
                (long long)(st.delivered_t10 / 1000),
                (long long)(st.sent_t20 / 1000),
                (long long)(st.delivered_t20 / 1000),
                (long long)(st.sent_t30 / 1000),
                (long long)(st.delivered_t30 / 1000),
                (long long)(st.sent_t40 / 1000),
                (long long)(st.delivered_t40 / 1000),
                (long long)(st.sent_t50 / 1000),
                (long long)(st.delivered_t50 / 1000));
    // In this run the estimator target is above the 8 Mbps application
    // demand, so the window is application-limited. The production rule now
    // deliberately does not use such a target step as capacity evidence.
    // Keep both sides meaningful: bounded send, delivery near the observed
    // constrained capacity, and a clear rise after the capacity recovers.
    Expect(st.sent_t20 <= 7'000'000, s.name,
           "sent@20s after drop <=7Mbps", st.sent_t20, 7'000'000);
    Expect(st.sent_t30 <= 7'000'000, s.name,
           "sent@30s after drop <=7Mbps", st.sent_t30, 7'000'000);
    Expect(st.sent_t50 <= 8'000'000, s.name,
           "sent@50s after recovery <=8Mbps", st.sent_t50, 8'000'000);
    Expect(st.delivered_t20 >= 5'100'000, s.name,
           "delivered@20s near constrained capacity", st.delivered_t20,
           5'100'000);
    Expect(st.delivered_t30 >= 5'350'000, s.name,
           "delivered@30s near constrained capacity", st.delivered_t30,
           5'350'000);
    Expect(st.delivered_t50 >= 6'000'000, s.name,
           "delivered@50s recovered", st.delivered_t50, 6'000'000);
    Expect(st.delivered_t50 >= st.delivered_t30 + 500'000, s.name,
           "delivered@50s rises >=0.5Mbps above trough", st.delivered_t50,
           st.delivered_t30 + 500'000);
  }

  // Real congestion: a low-capacity tail-drop bottleneck must still back off
  // and track the bottleneck rather than trust the random-loss exception.
  {
    Scenario s;
    s.name = "congestion-1M";
    s.capacity_bps = 1 * kBps;
    const Stats st = Run(s);
    Expect(st.sent_t10 <= 2 * kBps, s.name, "sent@10s <= 2Mbps", st.sent_t10,
           2 * kBps);
    Expect(st.sent_t20 <= 2 * kBps, s.name, "sent@20s <= 2Mbps", st.sent_t20,
           2 * kBps);
    Expect(st.sent_t20 >= 300'000, s.name, "sent@20s >= 300kbps",
           st.sent_t20, 300'000);
  }

  // Random loss plus a queueing bottleneck: delay overuse must block the
  // random-loss exception even though loss is in the 5-15% band.
  {
    Scenario s;
    s.name = "queue-6M-loss10";
    s.loss = 0.10;
    s.capacity_bps = 6 * kBps;
    const Stats st = Run(s);
    Expect(st.sent_t20 <= 5 * kBps, s.name, "sent@20s <= 5Mbps", st.sent_t20,
           5 * kBps);
    Expect(st.delivered_t20 >= 3 * kBps, s.name,
           "delivered@20s >= 3Mbps", st.delivered_t20, 3 * kBps);
  }

  // A strict policer drops without queue delay. Its very high loss is outside
  // the random-loss band, so the loss budget still has to reduce the target.
  {
    Scenario s;
    s.name = "policer-1M";
    s.capacity_bps = 1 * kBps;
    s.no_queue = true;
    const Stats st = Run(s);
    Expect(st.sent_t10 <= 2 * kBps, s.name, "sent@10s <= 2Mbps", st.sent_t10,
           2 * kBps);
    Expect(st.sent_t20 <= 2 * kBps, s.name, "sent@20s <= 2Mbps", st.sent_t20,
           2 * kBps);
  }

  // 25% loss is above loss_threshold_of_high_bandwidth_preference (20%).
  // It is not given the random-loss exception even if delay is healthy.
  {
    Scenario s;
    s.name = "random-25pct";
    s.loss = 0.25;
    const Stats st = Run(s);
    Expect(st.sent_t10 <= 2 * kBps, s.name, "sent@10s <= 2Mbps", st.sent_t10,
           2 * kBps);
  }

  // No feedback after 5 s: the network estimate may reflect the last good
  // sample, but the media send must not keep ramping without delivery
  // evidence.
  {
    Scenario s;
    s.name = "no-feedback";
    s.no_feedback_after_ms = 5000;
    s.feedback_targets_only = true;
    const Stats st = Run(s);
    Expect(st.sent_t20 <= st.sent_t5 + 500'000, s.name,
           "sent@20s <= sent@5s + 0.5Mbps", st.sent_t20,
           st.sent_t5 + 500'000);
    Expect(st.sent_t20 >= 5 * kBps, s.name, "sent@20s >= 5Mbps", st.sent_t20,
           5 * kBps);
    // Also consume the timer updates as the real sender does. After three
    // seconds without a report RTT backoff must win over public recovery.
    s.name = "public-timeout";
    s.path = NetworkPath::kPublicDirect;
    s.feedback_targets_only = false;
    s.max_send_bps = 33 * kBps;
    const Stats timeout = Run(s);
    Expect(timeout.t20 < timeout.t10 && timeout.t10 < timeout.t5,
           s.name, "timer reduces target while ACKs are absent",
           timeout.t20, timeout.t5);
  }

  // Clean path with the same 8 Mbps demand: the media send must stay at the
  // sender's demand.
  {
    Scenario s;
    s.name = "clean-8M";
    const Stats st = Run(s);
    Expect(st.sent_t10 >= 7 * kBps, s.name, "sent@10s >= 7Mbps", st.sent_t10,
           7 * kBps);
  }

  if (failures) {
    std::printf("congestion_random_loss_test: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("congestion_random_loss_test: passed");
  return 0;
}
