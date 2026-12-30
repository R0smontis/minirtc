/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-14
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _PUNCH_SCHEDULER_H_
#define _PUNCH_SCHEDULER_H_

#include <algorithm>
#include <array>
#include <set>

#include "punch_config.h"
#include "punch_protocol.h"

namespace minirtc {
struct PunchMappingSample {
  uint64_t socket = 0, generation = 0;
  std::string server_ip, mapped_ip;
  uint16_t server_port = 0, mapped_port = 0;
  int64_t received_ms = 0;
  uint32_t sequence = 0;
};
struct PunchMappingSnapshot {
  uint64_t socket = 0, generation = 0;
  std::string local_ip, foundation;
  uint16_t local_port = 0;
  uint32_t component = 1;
  std::vector<PunchMappingSample> samples;
};
enum class PunchMapping { Unknown, StableObserved, DependentObserved };
PunchMapping ClassifyPunchMapping(const PunchMappingSnapshot&,
                                  uint64_t generation, int64_t now_ms,
                                  uint32_t max_age_ms = 15000);
// A selected IPv4 UDP srflx pair identifies the exact STUN base. Wait for
// fresh observations there instead of committing to a different interface
// before trickle gathering finishes. TURN bases may have no matching UDP host.
std::optional<PunchMappingSnapshot> SelectPunchMapping(
    const std::vector<PunchMappingSnapshot>& snapshots,
    const std::string& selected_local_ip, uint16_t selected_local_port,
    uint64_t generation, int64_t now_ms, uint32_t max_age_ms = 15000,
    bool require_selected_base = false);
punch::Json PunchBudgetJson(const PunchConfig&);
std::optional<punch::Json> PunchHello(const PunchMappingSnapshot&,
                                      const PunchConfig&, uint64_t generation,
                                      int64_t now_ms, int64_t remaining_ms,
                                      bool retry = false,
                                      bool multi_anchor = false);
// Inputs are already schema/authentication checked. Agreement is deterministic
// from both HELLOs; each endpoint still enforces its own actual deadline.
std::optional<punch::Json> MakePunchPlan(const punch::Json& offer,
                                         const punch::Json& answer,
                                         bool early_renewal = false);
// Offerer only, on the ICE context. The normal STUN checks and authenticated
// HELLO continue on every renewal. Only the expensive extra socket waves can
// cool down, and only on the same path after repeated silent attempts.
class PunchPathBackoff {
 public:
  using Path = std::array<std::string, 5>;
  bool Allow(const Path& path, int64_t now_ms) {
    if (path != path_) {
      *this = {};
      path_ = path;
    }
    return now_ms >= retry_at_ms_;
  }

  void Complete(bool silent_timeout, int64_t now_ms) {
    if (!silent_timeout) {
      *this = {};
      return;
    }
    failures_ = std::min(failures_ + 1, 5u);
    if (failures_ >= 3)
      retry_at_ms_ = now_ms + (30000LL << (failures_ - 3));
  }

 private:
  Path path_{};
  unsigned failures_ = 0;
  int64_t retry_at_ms_ = 0;
};

using PunchRandom = std::function<bool(uint32_t&)>;
// Sampling without replacement from unexcluded ports in 1024..65535 using:
// 1) peer STUN stride/neighborhood hints first (sub-250 ms hit on sequential CGNAT),
// 2) shuffled equal-width stratified grid (100% deterministic coverage of any
//    contiguous pool-sized CGNAT block),
// 3) shuffled residual stratified refinement for uniform random NATs.
std::vector<uint16_t> SamplePunchPortsWithHints(
    size_t count, const std::set<uint16_t>& exclude,
    const std::vector<uint16_t>& peer_observed_ports,
    const PunchRandom& random);
std::vector<uint16_t> SamplePunchPorts(size_t count,
                                       const std::set<uint16_t>& exclude,
                                       const PunchRandom& random);
// Dyadic Van der Corput comb wave sampler for multi-anchor punching.
// Each wave uses <= 192 probes on a fresh anchor socket so it stays strictly
// below carrier CGNAT per-socket unreplied UDP flow caps (~200/socket), while
// progressively halving the comb gap across waves (336 -> 168 -> 84 -> 42).
std::vector<uint16_t> SampleMultiAnchorWavePorts(
    uint32_t wave, size_t count, uint32_t base_phase,
    const std::set<uint16_t>& exclude,
    const std::vector<uint16_t>& peer_observed_ports,
    const PunchRandom& random);


bool SecurePunchRandom(uint32_t& value);
struct PunchDeadlines {
  int64_t probe = 0, finish = 0;
};
PunchDeadlines MakePunchDeadlines(int64_t now_ms, int64_t original_deadline_ms,
                                  uint32_t duration_ms, uint32_t reserve_ms);
class PunchTokenBucket {
 public:
  PunchTokenBucket(uint32_t rate, uint32_t burst, int64_t now_ms);
  bool Available(int64_t now_ms);
  bool Take(int64_t now_ms);

 private:
  uint32_t rate_, burst_;
  int64_t tokens_, last_;
};
class PunchProbeBudget {
 public:
  static uint32_t ProbeLimit(const PunchConfig& c, uint32_t ack_reserve) {
    return c.probe_packet_budget -
           std::min(ack_reserve, c.probe_packet_budget / 8);
  }
  // Each attempt reserves ACKs inside its packet limit. Retries never reset
  // the rate tokens or extend the deadline negotiated for the relay.
  PunchProbeBudget(const PunchConfig& c, int64_t now_ms, uint32_t attempt_limit,
                   uint32_t ack_reserve)
      : bucket_(c.probe_pps, c.burst_packets, now_ms),
        limit_(c.probe_packet_budget),
        probe_limit_(ProbeLimit(c, ack_reserve)),
        max_rounds_(attempt_limit) {}
  bool Take(int64_t now_ms, bool ack = false) {
    if (!Ready(now_ms, ack) || !bucket_.Take(now_ms)) return false;
    ++attempts_;
    if (!ack) ++probes_;
    return true;
  }
  bool Ready(int64_t now_ms, bool ack = false) {
    return attempts_ < limit_ && (ack || probes_ < probe_limit_) &&
           bucket_.Available(now_ms);
  }
  bool exhausted() const {
    return attempts_ >= limit_ || probes_ >= probe_limit_;
  }
  bool NextAttempt() {
    if (round_ >= max_rounds_) return false;
    ++round_;
    attempts_ = probes_ = 0;
    return true;
  }
  uint32_t probe_limit() const { return probe_limit_; }

 private:
  PunchTokenBucket bucket_;
  uint32_t attempts_ = 0, probes_ = 0, limit_, probe_limit_;
  uint32_t round_ = 1, max_rounds_;
};
// Peek/Commit permits ACKs to consume the shared budget before scheduled
// probes.
class PunchRoundRobin {
 public:
  PunchRoundRobin(const PunchConfig& config, bool pool, size_t count,
                  int64_t start_ms, int64_t probe_deadline_ms);
  std::optional<size_t> Peek(int64_t now_ms);
  void Commit(int64_t now_ms);
  bool done() const { return !count_ || round_ >= rounds_; }

 private:
  size_t count_, index_ = 0;
  uint32_t rounds_, round_ = 0;
  int64_t round_start_, interval_ms_ = 1000;
};
}  // namespace minirtc

#endif
