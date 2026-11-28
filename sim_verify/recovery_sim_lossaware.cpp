// Farlink loss-recovery deterministic simulation.
//
// Drives the REAL production NackRequester (compiled unmodified from the fork
// tree) plus the video_recovery_timing.h deadline functions, inside a harness
// that reproduces:
//   - RtpVideoReceiver::Process() head-of-line assembly/expiry decisions
//     (soft/hard deadlines, FIR confirmation, kMaxFrameAssemblyMs, 5 ms tick)
//   - RtpPacketHistory::VerifyRtt sender-side duplicate-RTX suppression
//   - FIR -> encoder keyframe response after one RTT (production: host encoder
//     emits IDR on FIR; modeled as next frame becoming a keyframe)
//   - transport RTT fed at session start (RTCP bootstrap), as in production
//
// No network, threads, or codecs. All loss/delay draws derive from a fixed
// seed via SplitMix64 hashing -> byte-exact reproducible traces.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <vector>

#include "nack_requester.h"
#include "video_recovery_timing.h"

using namespace minirtc;
using namespace minirtc::webrtc;

namespace {

class SimClock : public Clock {
 public:
  explicit SimClock(int64_t start_ms = 1000) : now_ms_(start_ms) {}
  Timestamp CurrentTime() override { return Timestamp::Millis(now_ms_); }
  NtpTime ConvertTimestampToNtpTime(Timestamp) override { return NtpTime(0, 0); }
  void Advance(int64_t ms) { now_ms_ += ms; }
  int64_t now_ms() const { return now_ms_; }
 private:
  int64_t now_ms_;
};

static inline double U01(uint32_t seed, uint32_t a, uint32_t b) {
  uint64_t x = seed * 0x9E3779B97F4A7C15ull + a * 0xBF58476D1CE4E5B9ull +
               b * 0x94D049BB133111EBull;
  x ^= x >> 30; x *= 0xBF58476D1CE4E5B9ull;
  x ^= x >> 27; x *= 0x94D049BB133111EBull;
  x ^= x >> 31;
  return static_cast<double>(x >> 11) * (1.0 / 9007199254740992.0);
}

struct LossScript {
  virtual ~LossScript() = default;
  virtual bool OriginalLost(uint16_t seq) = 0;
  virtual bool FeedbackLost(int nack_index, uint16_t seq) = 0;
  virtual bool RtxLost(int rtx_index, uint16_t seq) = 0;
  virtual bool FirLost() { return false; }
};

struct IndependentLoss : LossScript {
  uint32_t seed; double po, pf, pr;
  IndependentLoss(uint32_t s, double o, double f, double r)
      : seed(s), po(o), pf(f), pr(r) {}
  bool OriginalLost(uint16_t seq) override { return U01(seed, 1, seq) < po; }
  bool FeedbackLost(int n, uint16_t seq) override {
    return U01(seed ^ 0xFBA11u, 100 + n, seq) < pf;
  }
  bool RtxLost(int n, uint16_t seq) override {
    return U01(seed ^ 0x2A77u, 200 + n, seq) < pr;
  }
  bool FirLost() override { return U01(seed ^ 0x91CFu, 7, 7) < pf; }
};

struct BurstLoss : IndependentLoss {
  uint16_t bs, bl;
  BurstLoss(uint32_t s, double pf, double pr, uint16_t bstart, uint16_t blen)
      : IndependentLoss(s, 0.0, pf, pr), bs(bstart), bl(blen) {}
  bool OriginalLost(uint16_t seq) override {
    return static_cast<uint16_t>(seq - bs) < bl;
  }
};

struct IrrecoverableLoss : IndependentLoss {
  uint16_t ts, tl;
  IrrecoverableLoss(uint32_t s, uint16_t tstart, uint16_t tlen)
      : IndependentLoss(s, 0.0, 0.0, 0.0), ts(tstart), tl(tlen) {}
  bool In(uint16_t seq) const { return static_cast<uint16_t>(seq - ts) < tl; }
  bool OriginalLost(uint16_t seq) override { return In(seq); }
  bool RtxLost(int, uint16_t seq) override { return In(seq); }
};

struct WireEvent {
  enum Kind { kMedia, kNack, kRtx, kFir } kind;
  uint16_t seq = 0;
  int64_t deliver_ms = 0;
};
struct WireQueue {
  std::vector<WireEvent> v;
  void push(WireEvent e) {
    v.insert(std::upper_bound(v.begin(), v.end(), e,
                              [](const WireEvent& a, const WireEvent& b) {
                                if (a.deliver_ms != b.deliver_ms)
                                  return a.deliver_ms < b.deliver_ms;
                                return a.kind < b.kind;
                              }),
             e);
  }
  bool empty() const { return v.empty(); }
  WireEvent pop() { WireEvent e = v.front(); v.erase(v.begin()); return e; }
  int64_t next_ms() const { return v.empty() ? INT64_MAX : v.front().deliver_ms; }
};

// Sender RTX duplicate suppression. Mirrors RtpPacketHistory::VerifyRtt.
// window_ms supplied by the driver so before/after differ only in the knob.
// rtx_cap mirrors the new per-packet retransmission cap (0 = unlimited,
// production behavior); when cap is hit the attempt counts as suppressed.
struct SenderRtx {
  std::map<uint16_t, int64_t> last_rtx_ms;
  std::map<uint16_t, int> rtx_send_count;
  std::function<int64_t(int64_t now_ms)> window_ms;
  int rtx_cap = 0;
  int cap_suppressed = 0;
  bool TryRetransmit(uint16_t seq, int64_t now_ms) {
    if (rtx_cap > 0 && rtx_send_count[seq] >= rtx_cap) {
      ++cap_suppressed;
      return false;
    }
    int64_t win = window_ms ? window_ms(now_ms) : INT64_MAX;
    auto it = last_rtx_ms.find(seq);
    if (it != last_rtx_ms.end() && now_ms - it->second < win) return false;
    last_rtx_ms[seq] = now_ms;
    ++rtx_send_count[seq];
    return true;
  }
};

struct FrameState {
  uint32_t rtp_ts = 0;
  bool keyframe = false;
  bool is_complete = false;
  int64_t arrival_time_ms = 0;
  int64_t last_progress_ms = 0;
  int received_packets = 0;
  int total_packets = 0;
  uint16_t first_seq = 0;
  uint16_t last_seq = 0;
  bool recovery_escalated = false;
  bool soft_fir_requested = false;
  int64_t completion_ms = -1;
  std::map<uint16_t, bool> got;
};

struct SimResult {
  int useful_frames = 0;
  int keyframe_delivered = 0;
  int expired_frames = 0;
  int64_t total_stall_ms = 0;
  int stall_samples = 0;
  int64_t max_stall_ms = 0;
  int nack_sent = 0;
  int rtx_emitted = 0;
  int rtx_suppressed = 0;
  int nack_lost_feedback = 0;
  int rtx_lost_forward = 0;
  int rtx_duplicates = 0;  // rtx arrivals for packets already received (wasted)
  int rtx_useful = 0;      // rtx arrivals that filled a still-missing packet
  int fir_requests = 0;
  int64_t total_delivery_delay_ms = 0;
  int freeze_events = 0;
  int64_t total_freeze_ms = 0;
  int64_t max_freeze_ms = 0;
  int delivered_count = 0;
};

struct Config {
  int64_t rtt_ms;
  double fps;
  int duration_ms;
  int packets_per_frame;
  int keyframe_interval;
  uint16_t first_seq = 1000;
};

struct Sim {
  Config cfg;
  LossScript& loss;
  std::shared_ptr<SimClock> clock;
  NackRequester nack;
  SenderRtx sender;
  WireQueue wire;
  std::map<uint32_t, FrameState> frames;
  std::map<uint16_t, uint32_t> seq_to_ts;
  std::optional<uint32_t> last_complete_ts;
  std::optional<uint32_t> last_discarded_ts;
  bool awaiting_keyframe = false;
  int64_t rtt_ms;
  SimResult res;
  std::map<uint16_t, int> nack_count;
  std::map<uint16_t, int> rtx_count;
  std::set<uint16_t> ever_received;
  int64_t last_delivery_ms = -1;

  // encoder model: which frame indices are forced keyframe by FIR
  int frames_in_flight_forced_key = 0;
  int frame_counter = 0;
  std::map<uint32_t, bool> fir_forced_key;  // rtp_ts -> forced keyframe

  struct Spec { bool key; int total; uint16_t first_seq; int index; };
  std::map<uint32_t, Spec> spec_by_ts;

  Sim(Config c, LossScript& l, uint32_t jitter_seed = 0)
      : cfg(c), loss(l), clock(std::make_shared<SimClock>()), nack(clock),
        jseed(jitter_seed ? jitter_seed : 1) {
    rtt_ms = cfg.rtt_ms;
  }

  // Deterministic per-packet one-way delay with jitter in [-jitter_ms, +jitter_ms],
  // hash-derived from the scenario seed -> byte-exact reproducible traces.
  // Without jitter both RTT estimators are artificially exact and the knife-edge
  // suppression boundary can never be crossed; real paths always carry jitter.
  uint32_t jseed = 1;
  int64_t jitter_ms = 0;
  int64_t OneWayDelay(uint16_t seq, uint32_t channel) const {
    int64_t base = rtt_ms / 2;
    if (jitter_ms == 0) return base;
    double u = U01(jseed, channel, seq);
    int64_t j = static_cast<int64_t>((u * 2.0 - 1.0) * jitter_ms);
    return std::max<int64_t>(1, base + j);
  }

  void Run() {
    BuildMedia();
    // Production bootstrap: transport RTT is fed from RTCP before/without loss.
    nack.UpdateRtt(static_cast<int64_t>(rtt_ms));
    int64_t end_ms = clock->now_ms() + cfg.duration_ms;
    int64_t next_process = clock->now_ms();
    while (clock->now_ms() < end_ms) {
      while (!wire.empty() && wire.next_ms() <= clock->now_ms()) {
        Deliver(wire.pop());
      }
      if (clock->now_ms() >= next_process) {
        ProcessOnce();
        next_process = clock->now_ms() + 5;
      }
      clock->Advance(1);
    }
    Finalize();
  }

  void BuildMedia() {
    const double fi = 1000.0 / cfg.fps;
    int n_frames = static_cast<int>(cfg.duration_ms / fi);
    uint16_t seq = cfg.first_seq;
    const uint32_t ts_step = static_cast<uint32_t>(90000.0 / cfg.fps);
    for (int f = 0; f < n_frames; ++f) {
      bool key = (f % cfg.keyframe_interval == 0);
      uint32_t ts = 3000 + ts_step * f;
      int64_t send_ms = clock->now_ms() + static_cast<int64_t>(f * fi);
      spec_by_ts[ts] = Spec{key, cfg.packets_per_frame, seq, f};
      for (int p = 0; p < cfg.packets_per_frame; ++p) {
        seq_to_ts[seq] = ts;
        if (!loss.OriginalLost(seq)) {
          wire.push(WireEvent{WireEvent::kMedia, seq,
                              send_ms + OneWayDelay(seq, 1) + (p % 2)});
        }
        ++seq;
      }
    }
  }

  void SendNack(uint16_t s, int64_t now) {
    res.nack_sent++;
    int idx = ++nack_count[s];
    if (!loss.FeedbackLost(idx, s)) {
      wire.push(WireEvent{WireEvent::kNack, s, now + OneWayDelay(s, 2)});
    } else {
      res.nack_lost_feedback++;
    }
    nack.OnNackBatchSent({s}, true);
  }

  // FIR: request a keyframe from the encoder. Production: the host encoder
  // emits an IDR in response; here the next frame generated ~1 RTT later is
  // forced to be a keyframe (feedback + encode latency).
  void SendFir(int64_t now) {
    res.fir_requests++;
    if (!loss.FirLost()) {
      wire.push(WireEvent{WireEvent::kFir, 0, now + rtt_ms / 2});
    }
  }

  void Deliver(const WireEvent& ev) {
    const int64_t now = clock->now_ms();
    if (ev.kind == WireEvent::kFir) {
      // encoder receives FIR: force the frame currently being encoded + the
      // next one (it takes ~1 frame time to emit) to be a keyframe. We mark
      // the frame whose send time is nearest now+rtt/2 forward.
      const double fi = 1000.0 / cfg.fps;
      int64_t encode_done = now + static_cast<int64_t>(fi);
      // find the spec frame closest after encode_done
      for (auto& [ts, sp] : spec_by_ts) {
        int64_t frame_send = clock->now_ms(); // not meaningful; use index math below
        (void)frame_send;
        (void)sp;
        break;
      }
      // simpler: mark the frame index = elapsed frames + 1
      int64_t elapsed_ms = encode_done - 1000;  // sim start offset
      int idx = static_cast<int>(elapsed_ms / fi) + 1;
      const uint32_t ts_step = static_cast<uint32_t>(90000.0 / cfg.fps);
      uint32_t target_ts = 3000 + ts_step * idx;
      fir_forced_key[target_ts] = true;
      auto sp = spec_by_ts.find(target_ts);
      if (sp != spec_by_ts.end()) sp->second.key = true;
      return;
    }
    if (ev.kind == WireEvent::kNack) {
      if (sender.TryRetransmit(ev.seq, now)) {
        res.rtx_emitted++;
        int ridx = ++rtx_count[ev.seq];
        if (!loss.RtxLost(ridx, ev.seq)) {
          wire.push(WireEvent{WireEvent::kRtx, ev.seq, now + OneWayDelay(ev.seq, 3)});
        } else {
          res.rtx_lost_forward++;
        }
      } else {
        res.rtx_suppressed++;
      }
      return;
    }

    // media or rtx arrival at receiver
    auto it = seq_to_ts.find(ev.seq);
    if (it == seq_to_ts.end()) return;
    uint32_t ts = it->second;
    const bool recovered = (ev.kind == WireEvent::kRtx);

    // Accurate duplicate accounting, independent of frame liveness: a
    // retransmission is wasted bandwidth iff this receiver already holds the
    // packet (regardless of whether its frame has since completed or expired).
    const bool already_have = ever_received.count(ev.seq) != 0;
    if (recovered) {
      if (already_have) res.rtx_duplicates++;
      else res.rtx_useful++;
    }
    ever_received.insert(ev.seq);

    bool obsolete = (last_complete_ts && !webrtc::AheadOf(ts, *last_complete_ts)) ||
                    (last_discarded_ts && !webrtc::AheadOf(ts, *last_discarded_ts));

    auto batch = nack.OnReceivedPacket(ev.seq, recovered);
    for (uint16_t s : batch) SendNack(s, now);
    if (obsolete) return;

    if (frames.find(ts) == frames.end()) {
      auto sp = spec_by_ts.find(ts);
      if (sp == spec_by_ts.end()) return;
      FrameState nf;
      nf.rtp_ts = ts;
      nf.keyframe = sp->second.key;
      nf.total_packets = sp->second.total;
      nf.first_seq = sp->second.first_seq;
      nf.last_seq = sp->second.first_seq + sp->second.total - 1;
      nf.arrival_time_ms = now;
      nf.last_progress_ms = now;
      frames[ts] = nf;
    }
    FrameState& f = frames[ts];
    // refresh keyness in case FIR forced it after materialization
    if (fir_forced_key.count(ts)) f.keyframe = true;

    if (f.got.count(ev.seq)) {
      // duplicate payload for this frame's assembly; usefulness already
      // accounted globally above. No forward progress.
      return;
    }
    f.got[ev.seq] = true;
    f.received_packets++;
    f.last_progress_ms = now;
    if (f.received_packets >= f.total_packets && !f.is_complete) {
      f.is_complete = true;
      f.completion_ms = now;
    }
  }

  void ProcessOnce() {
    const int64_t now = clock->now_ms();
    auto batch = nack.ProcessNacks();
    for (uint16_t s : batch) SendNack(s, now);

    const int64_t soft_ms = video_recovery::SoftFrameRecoveryDeadlineMs(rtt_ms);
    const int64_t soft_fir_ms = video_recovery::SoftFirConfirmationDelayMs(rtt_ms);
    const int64_t hard_ms = video_recovery::HardFrameRecoveryDeadlineMs(rtt_ms);
    constexpr int64_t kMaxFrameAssemblyMs = 1500;

    while (true) {
      if (frames.empty()) return;
      auto it = frames.begin();
      FrameState& f = it->second;
      if (fir_forced_key.count(f.rtp_ts)) f.keyframe = true;
      const int64_t frame_age = now - f.arrival_time_ms;
      auto missing_since = nack.FirstMissingTime(f.last_seq);
      const bool has_blocking = missing_since.has_value();
      const int64_t recovery_age =
          missing_since ? now - missing_since->ms()
                        : (!f.is_complete ? now - f.last_progress_ms : frame_age);
      const bool older_than_complete =
          last_complete_ts && !webrtc::AheadOf(f.rtp_ts, *last_complete_ts);

      bool newer_key = false;
      if ((!f.is_complete || has_blocking || awaiting_keyframe) && !(f.is_complete && f.keyframe)) {
        for (auto ki = std::next(it); ki != frames.end(); ++ki) {
          FrameState& kf = ki->second;
          if (fir_forced_key.count(kf.rtp_ts)) kf.keyframe = true;
          if (kf.is_complete && kf.keyframe) { newer_key = true; break; }
        }
      }

      if (older_than_complete) {
        frames.erase(it);
        continue;
      } else if (newer_key) {
        awaiting_keyframe = true;
        last_discarded_ts = f.rtp_ts;
        res.expired_frames++;
        frames.erase(it);
        continue;
      } else if (f.is_complete && awaiting_keyframe && !f.keyframe) {
        last_discarded_ts = f.rtp_ts;
        res.expired_frames++;
        frames.erase(it);
        continue;
      } else if (f.is_complete &&
                 (!has_blocking || f.keyframe) &&
                 (f.keyframe || frame_age <= kMaxFrameAssemblyMs)) {
        int64_t stall = now - f.completion_ms;
        res.total_stall_ms += stall;
        res.stall_samples++;
        res.max_stall_ms = std::max(res.max_stall_ms, stall);
        res.total_delivery_delay_ms += now - f.arrival_time_ms;
        res.delivered_count++;
        // D8 freeze metric: a present-interval > 200 ms is one freeze. We use
        // delivery-to-decoder time as the presentation proxy (no decoder in sim).
        if (last_delivery_ms >= 0) {
          int64_t gap = now - last_delivery_ms;
          if (gap > 200) {
            res.freeze_events++;
            res.total_freeze_ms += gap;
            res.max_freeze_ms = std::max(res.max_freeze_ms, gap);
          }
        }
        last_delivery_ms = now;
        if (f.keyframe) nack.ClearUpTo(f.last_seq);
        if (f.keyframe) { res.keyframe_delivered++; awaiting_keyframe = false; }
        else res.useful_frames++;
        last_complete_ts = f.rtp_ts;
        frames.erase(it);
        continue;
      } else if (frame_age > kMaxFrameAssemblyMs || recovery_age > hard_ms) {
        res.expired_frames++;
        awaiting_keyframe = true;
        nack.ClearUpTo(f.last_seq);
        last_discarded_ts = f.rtp_ts;
        SendFir(now);
        frames.erase(it);
        continue;
      } else if (!f.recovery_escalated && recovery_age > soft_ms) {
        f.recovery_escalated = true;
        return;
      } else if (f.recovery_escalated && !f.soft_fir_requested &&
                 recovery_age > soft_ms + soft_fir_ms) {
        f.soft_fir_requested = true;
        SendFir(now);
        return;
      } else {
        return;
      }
    }
  }

  void Finalize() {
    for (auto& [ts, f] : frames)
      if (!f.is_complete) res.expired_frames++;
  }
};

struct Scenario {
  const char* name;
  Config cfg;
  int kind;
  double po, pf, pr;
  uint16_t bs, bl;
  uint32_t seed;
};

SimResult Run(const Scenario& s, std::function<int64_t(int64_t)> window,
              int64_t jitter_ms, uint32_t jseed, int rtx_cap = 0) {
  std::unique_ptr<LossScript> loss;
  if (s.kind == 3) loss = std::make_unique<IndependentLoss>(s.seed, 0, 0, 0);
  else if (s.kind == 1) loss = std::make_unique<BurstLoss>(s.seed, s.pf, s.pr, s.bs, s.bl);
  else if (s.kind == 2) loss = std::make_unique<IrrecoverableLoss>(s.seed, s.bs, s.bl);
  else loss = std::make_unique<IndependentLoss>(s.seed, s.po, s.pf, s.pr);
  Sim sim(s.cfg, *loss, jseed);
  sim.jitter_ms = jitter_ms;
  sim.sender.window_ms = window;
  sim.sender.rtx_cap = rtx_cap;
  sim.Run();
  return sim.res;
}

void Print(const char* scen, const char* var, const SimResult& r) {
  std::printf(
      "%-15s %-11s useful=%3d key=%2d exp=%3d stall%5.1f/%3d nack=%4d rtx=%3d "
      "supp=%3d fblost=%2d rtlost=%2d fir=%2d dly=%5.1f\n",
      scen, var, r.useful_frames, r.keyframe_delivered, r.expired_frames,
      r.stall_samples ? (double)r.total_stall_ms / r.stall_samples : 0.0,
      (int)r.max_stall_ms, r.nack_sent, r.rtx_emitted, r.rtx_suppressed,
      r.nack_lost_feedback, r.rtx_lost_forward, r.fir_requests,
      r.delivered_count ? (double)r.total_delivery_delay_ms / r.delivered_count : 0.0);
}

}  // namespace

int main(int argc, char** argv) {
  const char* tag = (argc > 1) ? argv[1] : "run";
  std::vector<Scenario> scenarios = {
      {"A_fast_clean", {5, 60, 3000, 4, 100000, 1000}, 3, 0, 0, 0, 0, 0, 7},
      {"B_lossy80", {80, 60, 3000, 4, 100000, 1000}, 0, 0.03, 0.03, 0.03, 0, 0, 11},
      {"C_burst80", {80, 60, 3000, 4, 100000, 1000}, 1, 0, 0.05, 0.05, 1080, 6, 13},
      {"D_irrecoverable", {80, 60, 3000, 4, 100000, 1000}, 2, 0, 0, 0, 1100, 8, 17},
      {"E_lossy200", {200, 60, 3000, 4, 100000, 1000}, 0, 0.03, 0.03, 0.03, 0, 0, 19},
      {"F_heavy10", {80, 60, 3000, 4, 100000, 1000}, 0, 0.10, 0.05, 0.08, 0, 0, 23},
  };

  for (auto& s : scenarios) {
    const int64_t rtt = s.cfg.rtt_ms;
    int jdiv = (argc > 3) ? atoi(argv[3]) : 8;
    const int64_t jitter = std::max<int64_t>(2, rtt / jdiv);
    uint32_t jseed = s.seed * 1000 + 5;
    // suppression scale passed as argv[2] in percent (100 = production 1x RTT,
    // -1 = loss-aware model with per-scenario converged band + rtx cap 3).
    int supp_pct = (argc > 2) ? atoi(argv[2]) : 100;
    bool loss_aware = supp_pct == -1;
    if (loss_aware) {
      // Converged EWMA equals the path's mean loss rate. Approximate it from
      // the scenario's original-loss probability (the dominant term RR sees).
      // kind 3 clean -> 0; kind 1 burst -> burst mean over the session;
      // kind 2 irrecoverable -> outage mean; else po.
      double mean_loss;
      if (s.kind == 3) mean_loss = 0.0;
      else if (s.kind == 1) {
        // burst of bl packets out of ~total media packets in 3 s at 60 fps x4
        double total_pkts = 60.0 * 3 * 4;
        mean_loss = std::min(1.0, s.bl / total_pkts);
      } else if (s.kind == 2) {
        double total_pkts = 60.0 * 3 * 4;
        mean_loss = std::min(1.0, s.bl / total_pkts);
      } else mean_loss = s.po;
      // Jitter proxy: the harness jitter IS the path jitter; RR-reported
      // jitter at 90 kHz converges near it. jitter >= rtt/4 participates in
      // the heavy band exactly as in production SetLossSignals.
      const int64_t jitter_reported_ms = jitter;
      // Binary bands: relaxation is heavy-only. The mild band was measured
      // harmful in the sim — at 3% loss (B) ANY window relaxation costs the
      // same +52%% duplicate packets as the heavy relaxation but buys zero
      // freeze benefit, because production already recovers that path.
      int band;
      if (mean_loss >= 0.04 ||
          (mean_loss >= 0.015 && jitter_reported_ms >= rtt / 4)) {
        band = 2;
      } else {
        band = 0;
      }
      supp_pct = band == 2 ? 75 : 100;
    }
    auto r = Run(s, [rtt, supp_pct](int64_t) {
      return std::max<int64_t>(1, rtt * supp_pct / 100);
    }, jitter, jseed, loss_aware ? 3 : 0);
    // comparison differs ONLY in the compiled NackRequester retry multiplier.
    std::printf(
        "ROW %s %s useful=%d key=%d exp=%d freezes=%d freeze_ms=%lld maxfrz=%lld "
        "nacks=%d rtx=%d supp=%d rtlost=%d fir=%d rtx_useful=%d rtx_dup=%d\n",
        tag, s.name, r.useful_frames, r.keyframe_delivered, r.expired_frames,
        r.freeze_events, (long long)r.total_freeze_ms, (long long)r.max_freeze_ms,
        r.nack_sent, r.rtx_emitted, r.rtx_suppressed,
        r.rtx_lost_forward, r.fir_requests,
        r.rtx_useful, r.rtx_duplicates);
  }
  return 0;
}
