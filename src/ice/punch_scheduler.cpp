#include "punch_scheduler.h"

#include <openssl/rand.h>

#include <algorithm>
#include <tuple>

#include "nat_traversal.h"

namespace minirtc {
using namespace punch;
namespace {
struct DominantMappedIp {
  std::string ip;
  std::set<std::string> servers;
  std::set<uint16_t> ports;
  int64_t newest_ms = 0;
  std::vector<PunchMappingSample> samples;
};

// Multi-WAN load balancers (e.g. OpenWrt mwan3) can route STUN probes to
// different WAN egress IPs. Grouping by mapped_ip preserves NAT classification
// on the dominant WAN instead of failing closed to Unknown.
std::optional<DominantMappedIp> ExtractDominantMappedIp(
    const PunchMappingSnapshot& s, uint64_t gen, int64_t now, uint32_t age,
    size_t* out_total_distinct_servers = nullptr) {
  if (!s.socket || !gen || s.generation != gen || !s.local_port ||
      !ValidIpv4(s.local_ip) || s.component != 1 || s.foundation.empty() ||
      s.samples.size() < 2 || s.samples.size() > 32)
    return std::nullopt;
  std::map<std::string, DominantMappedIp> by_ip;
  std::set<std::string> all_servers;
  for (const auto& sample : s.samples) {
    if (sample.socket != s.socket || sample.generation != gen ||
        sample.received_ms > now || now - sample.received_ms > age ||
        !IsPublicIpv4ForPrediction(sample.server_ip) || !sample.server_port ||
        !IsPublicIpv4ForPrediction(sample.mapped_ip) || !sample.mapped_port)
      return std::nullopt;
    all_servers.insert(sample.server_ip);
    auto& group = by_ip[sample.mapped_ip];
    group.ip = sample.mapped_ip;
    group.servers.insert(sample.server_ip);
    group.ports.insert(sample.mapped_port);
    group.newest_ms = std::max(group.newest_ms, sample.received_ms);
    group.samples.push_back(sample);
  }
  if (out_total_distinct_servers) *out_total_distinct_servers = all_servers.size();
  if (all_servers.size() < 2 || by_ip.empty()) return std::nullopt;
  auto best = by_ip.begin();
  for (auto it = std::next(best); it != by_ip.end(); ++it) {
    const auto lhs = std::make_tuple(it->second.servers.size(),
                                     it->second.newest_ms, it->second.ip);
    const auto rhs = std::make_tuple(best->second.servers.size(),
                                     best->second.newest_ms, best->second.ip);
    if (lhs > rhs) best = it;
  }
  return best->second;
}
}  // namespace

PunchMapping ClassifyPunchMapping(const PunchMappingSnapshot& s, uint64_t gen,
                                  int64_t now, uint32_t age) {
  size_t total_servers = 0;
  const auto dominant =
      ExtractDominantMappedIp(s, gen, now, age, &total_servers);
  if (!dominant || total_servers < 2) return PunchMapping::Unknown;
  if (dominant->servers.size() < 2) {
    // Every STUN destination exited a different WAN IP (multi-WAN balancing):
    // external mapping depends on destination, so classify as dependent.
    return PunchMapping::DependentObserved;
  }
  return dominant->ports.size() == 1 ? PunchMapping::StableObserved
                                     : PunchMapping::DependentObserved;
}
std::optional<PunchMappingSnapshot> SelectPunchMapping(
    const std::vector<PunchMappingSnapshot>& snapshots,
    const std::string& selected_ip, uint16_t selected_port, uint64_t gen,
    int64_t now, uint32_t age, bool require_selected_base) {
  using Rank = std::tuple<int, int, int64_t, std::string, uint16_t, std::string,
                          uint64_t>;
  std::optional<Rank> best;
  std::optional<PunchMappingSnapshot> chosen;
  for (const auto& source : snapshots) {
    if (require_selected_base && (source.local_ip != selected_ip ||
                                  source.local_port != selected_port))
      continue;
    auto snapshot = source;
    snapshot.samples.erase(
        std::remove_if(
            snapshot.samples.begin(), snapshot.samples.end(),
            [&](const auto& sample) { return now - sample.received_ms > age; }),
        snapshot.samples.end());
    const auto mapping = ClassifyPunchMapping(snapshot, gen, now, age);
    if (mapping == PunchMapping::Unknown) continue;
    const bool same_ip = snapshot.local_ip == selected_ip;
    const int path =
        same_ip ? (snapshot.local_port == selected_port ? 0 : 1) : 2;
    const auto oldest =
        std::min_element(snapshot.samples.begin(), snapshot.samples.end(),
                         [](const auto& a, const auto& b) {
                           return a.received_ms < b.received_ms;
                         });
    // Route affinity wins over mapping class. Within that preference, a stable
    // mapping can anchor a dependent peer; fresher samples leave more time to
    // finish. Identity only breaks otherwise equivalent ties, never picks the
    // interface before route affinity as map iteration used to do.
    const Rank rank{path,
                    mapping == PunchMapping::StableObserved ? 0 : 1,
                    -oldest->received_ms,
                    snapshot.local_ip,
                    snapshot.local_port,
                    snapshot.foundation,
                    snapshot.socket};
    if (!best || rank < *best) {
      best = rank;
      chosen = std::move(snapshot);
    }
  }
  return chosen;
}
Json PunchBudgetJson(const PunchConfig& c) {
  return {{"pool_size", c.sockets()},
          {"target_port_count", c.target_port_count},
          {"probe_pps", c.probe_pps},
          {"burst_packets", c.burst_packets},
          {"pool_probe_rounds", c.pool_probe_rounds},
          {"round_duration_ms", c.round_duration_ms},
          {"ice_finish_reserve_ms", c.ice_finish_reserve_ms},
          {"probe_packet_budget", c.probe_packet_budget},
          {"control_packet_budget", c.control_packet_budget},
          {"promoted_endpoint_limit", c.promoted_endpoint_limit}};
}
std::optional<Json> PunchHello(const PunchMappingSnapshot& s,
                               const PunchConfig& c, uint64_t gen, int64_t now,
                               int64_t remaining, bool retry,
                               bool multi_anchor) {
  const PunchConfig effective = multi_anchor ? MultiAnchorPunchConfig(c) : c;
  if (!effective.enabled() || !effective.Validate() || remaining <= 0 ||
      remaining > kPunchRelayUpgradeWindowMs ||
      ClassifyPunchMapping(s, gen, now, effective.mapping_sample_max_age_ms) ==
          PunchMapping::Unknown)
    return {};
  Json samples = Json::array();
  // At most three distinct destinations keep HELLO below the datagram cap.
  // Filter to the dominant mapped_ip when it has >=2 distinct STUN servers so
  // both upgraded and legacy peers classify multi-WAN snapshots cleanly.
  size_t total_servers = 0;
  const auto dominant = ExtractDominantMappedIp(
      s, gen, now, c.mapping_sample_max_age_ms, &total_servers);
  auto ordered =
      (dominant && dominant->servers.size() >= 2) ? dominant->samples : s.samples;
  std::stable_sort(
      ordered.begin(), ordered.end(),
      [](const auto& a, const auto& b) { return a.sequence < b.sequence; });
  std::vector<PunchMappingSample> selected{ordered.front()};
  for (const auto& v : ordered)
    if (v.mapped_port != selected.front().mapped_port) {
      selected.push_back(v);
      break;
    }
  for (const auto& v : ordered) {
    if (selected.size() >= 3) break;
    if (std::none_of(selected.begin(), selected.end(),
                     [&](const auto& x) { return x.server_ip == v.server_ip; }))
      selected.push_back(v);
  }
  for (const auto& v : selected)
    samples.push_back({{"server", v.server_ip},
                       {"server_port", v.server_port},
                       {"ip", v.mapped_ip},
                       {"port", v.mapped_port},
                       {"age_ms", now - v.received_ms},
                       {"sequence", v.sequence}});
  Json hello = {{"base",
                 {{"ip", s.local_ip},
                  {"port", s.local_port},
                  {"socket", s.socket},
                  {"foundation", s.foundation},
                  {"component", s.component}}},
                {"samples", samples},
                {"budget", PunchBudgetJson(effective)},
                {"remaining_ms", remaining},
                {"mode", multi_anchor
                             ? "multi-anchor"
                             : (retry ? "pool-wide-retry" : "pool-wide")}};
  if (ControlPayload(Kind::Hello, hello).empty()) return {};
  return hello;
}
namespace {
PunchMapping ClassifyHello(const Json& h) {
  PunchMappingSnapshot s;
  s.socket = h["base"]["socket"].get<uint64_t>();
  s.generation = 1;
  s.local_ip = h["base"]["ip"];
  s.local_port = h["base"]["port"];
  s.foundation = h["base"]["foundation"];
  for (const auto& v : h["samples"])
    s.samples.push_back({s.socket, 1, v["server"], v["ip"], v["server_port"],
                         v["port"], 15000 - v["age_ms"].get<int64_t>(),
                         v["sequence"]});
  return ClassifyPunchMapping(s, 1, 15000);
}
}  // namespace
std::optional<Json> MakePunchPlan(const Json& offer, const Json& answer,
                                  bool early_renewal) {
  if (ControlPayload(Kind::Hello, offer).empty() ||
      ControlPayload(Kind::Hello, answer).empty() ||
      offer["mode"] != answer["mode"])
    return {};
  const auto a = ClassifyHello(offer), b = ClassifyHello(answer);
  bool anchor_offer;
  if (a == PunchMapping::StableObserved && b == PunchMapping::DependentObserved)
    anchor_offer = true;
  else if (b == PunchMapping::StableObserved &&
           a == PunchMapping::DependentObserved)
    anchor_offer = false;
  else
    return {};
  auto budget = offer["budget"];
  for (auto it = budget.begin(); it != budget.end(); ++it) {
    const auto x = it.value().get<uint32_t>(),
               y = answer["budget"][it.key()].get<uint32_t>();
    it.value() =
        it.key() == "ice_finish_reserve_ms" ? std::max(x, y) : std::min(x, y);
  }
  const auto remaining = std::min(offer["remaining_ms"].get<uint32_t>(),
                                  answer["remaining_ms"].get<uint32_t>());
  const auto reserve = budget["ice_finish_reserve_ms"].get<uint32_t>();
  // Leave room for bounded control retries/allocation; local clocks still own
  // the actual finish deadline, so this is not permission to extend a window.
  const uint32_t setup = early_renewal && offer["mode"] == "multi-anchor"
                             ? 1000u : 3000u;
  if (remaining <= reserve + setup) return {};
  const auto duration = std::min(budget["round_duration_ms"].get<uint32_t>(),
                                 remaining - reserve - setup);
  const auto& anchor = anchor_offer ? offer : answer;
  const auto& pool = anchor_offer ? answer : offer;
  Json plan = {{"anchor", anchor_offer ? "offer" : "answer"},
               {"anchor_endpoint",
                {{"ip", anchor["samples"][0]["ip"]},
                 {"port", anchor["samples"][0]["port"]}}},
               {"peer_ip", pool["samples"][0]["ip"]},
               {"budget", budget},
               {"duration_ms", duration},
               {"offer_hello", Digest(ControlPayload(Kind::Hello, offer))},
               {"answer_hello", Digest(ControlPayload(Kind::Hello, answer))}};
  return ControlPayload(Kind::Prepare, plan).empty()
             ? std::nullopt
             : std::optional<Json>(plan);
}
bool SecurePunchRandom(uint32_t& value) {
  return RAND_bytes(reinterpret_cast<unsigned char*>(&value), sizeof(value)) ==
         1;
}
namespace {
bool UnbiasedRandomIndex(uint64_t bound, const PunchRandom& random,
                         uint64_t& out) {
  if (bound <= 1) {
    out = 0;
    return true;
  }
  const uint64_t range = uint64_t{1} << 32;
  const uint64_t limit = range - range % bound;
  for (unsigned attempt = 0; attempt < 32; ++attempt) {
    uint32_t value = 0;
    if (!random(value)) return false;
    if (value < limit) {
      out = value % bound;
      return true;
    }
  }
  return false;
}

template <typename T>
bool ShuffleRange(std::vector<T>& items, size_t start, size_t end,
                  const PunchRandom& random) {
  for (size_t i = start; i + 1 < end; ++i) {
    uint64_t offset = 0;
    if (!UnbiasedRandomIndex(end - i, random, offset)) return false;
    std::swap(items[i], items[i + static_cast<size_t>(offset)]);
  }
  return true;
}
}  // namespace

std::vector<uint16_t> SamplePunchPortsWithHints(
    size_t count, const std::set<uint16_t>& exclude,
    const std::vector<uint16_t>& peer_observed_ports,
    const PunchRandom& random) {
  if (!count || count > 1024 || !random) return {};
  constexpr uint32_t kPortMin = 1024;
  constexpr uint32_t kPortMax = 65535;
  constexpr uint32_t kPortSpan = kPortMax - kPortMin + 1;

  std::vector<uint8_t> used(65536, 0);
  size_t available_total = 0;
  for (uint32_t p = kPortMin; p <= kPortMax; ++p) {
    if (exclude.count(static_cast<uint16_t>(p))) {
      used[p] = 1;
    } else {
      ++available_total;
    }
  }
  if (count > available_total) return {};

  std::vector<uint16_t> result;
  result.reserve(count);
  auto try_add = [&](int32_t candidate) -> bool {
    if (result.size() >= count || candidate < static_cast<int32_t>(kPortMin) ||
        candidate > static_cast<int32_t>(kPortMax) || used[candidate])
      return false;
    used[candidate] = 1;
    result.push_back(static_cast<uint16_t>(candidate));
    return true;
  };

  // Tier 1: Peer STUN linear-stride & tight neighborhood probes first
  // (up to 48 ports, transmitted within the first ~240 ms at 200 pps).
  if (!peer_observed_ports.empty()) {
    std::vector<uint16_t> hints = peer_observed_ports;
    std::sort(hints.begin(), hints.end());
    hints.erase(std::unique(hints.begin(), hints.end()), hints.end());
    const size_t tier1_cap = std::min<size_t>(count, 48);
    if (hints.size() >= 2) {
      const int32_t step = static_cast<int32_t>(hints.back()) -
                           static_cast<int32_t>(hints[hints.size() - 2]);
      if (step >= 1 && step <= 256) {
        for (int32_t k = 1; k <= 12 && result.size() < tier1_cap; ++k) {
          try_add(static_cast<int32_t>(hints.back()) + k * step);
          if (result.size() < tier1_cap)
            try_add(static_cast<int32_t>(hints.front()) - k * step);
        }
      }
    }
    for (int32_t d = 1; d <= 20 && result.size() < tier1_cap; ++d) {
      for (auto it = hints.rbegin();
           it != hints.rend() && result.size() < tier1_cap; ++it) {
        try_add(static_cast<int32_t>(*it) + d);
        if (result.size() < tier1_cap) try_add(static_cast<int32_t>(*it) - d);
      }
    }
  }

  // Tier 2: Random-phase shuffled comb with stride <= 126 (< pool_size = 128).
  // Unlike independent per-bucket random picks (whose inter-probe gap can reach
  // 2*stride and miss ~30% of contiguous 128-port CGNAT blocks), a fixed-stride
  // random-phase comb guarantees max gap <= 126 across [1024..65535] -> 100%
  // deterministic hit on any contiguous 128-port carrier CGNAT block within
  // ~2.6 s, while preserving exact uniform marginal probability for random NATs.
  // When remaining budget is slightly below 2 * (kPortSpan / 126) (e.g. 992
  // total minus 48 Tier-1 hints = 944), size stride so Tier 2 + Tier 3 both
  // complete across the full [1024..65535] range without starving the top end.
  uint32_t comb_stride = 126;
  uint64_t comb_phase = 0;
  if (result.size() < count) {
    const size_t remaining = count - result.size();
    if (remaining < 512) {
      comb_stride = static_cast<uint32_t>(
          std::max<uint64_t>(1, (kPortSpan + remaining - 1) / remaining));
    } else if (remaining < 1024) {
      const size_t half = remaining / 2;
      comb_stride = static_cast<uint32_t>(
          std::min<uint64_t>(138, std::max<uint64_t>(126, (kPortSpan + half - 1) / half)));
    }
    if (!UnbiasedRandomIndex(comb_stride, random, comb_phase)) return {};
    const size_t tier2_start = result.size();
    for (uint32_t base = kPortMin + static_cast<uint32_t>(comb_phase);
         base <= kPortMax && result.size() < count; base += comb_stride) {
      if (try_add(static_cast<int32_t>(base))) continue;
      // If exact tooth is excluded/used, pick the closest unused port inside
      // this stride window so the max-gap bound holds even across retries.
      for (uint32_t d = 1; d < comb_stride && result.size() < count; ++d) {
        if (base + d <= kPortMax && try_add(static_cast<int32_t>(base + d)))
          break;
        if (base >= kPortMin + d && try_add(static_cast<int32_t>(base - d)))
          break;
      }
    }
    if (!ShuffleRange(result, tier2_start, result.size(), random)) return {};
  }

  // Tier 3: Shuffled half-phase comb (offset +comb_stride/2), cutting the max
  // inter-probe gap in half (~63-69 ports) to defeat packet loss and sparse CGNAT
  // blocks, followed by uniform random fill for any remaining budget.
  if (result.size() < count && comb_stride >= 2) {
    const size_t tier3_start = result.size();
    const uint32_t half_phase =
        (static_cast<uint32_t>(comb_phase) + comb_stride / 2) % comb_stride;
    for (uint32_t base = kPortMin + half_phase;
         base <= kPortMax && result.size() < count; base += comb_stride) {
      if (try_add(static_cast<int32_t>(base))) continue;
      for (uint32_t d = 1; d < comb_stride / 2 && result.size() < count; ++d) {
        if (base + d <= kPortMax && try_add(static_cast<int32_t>(base + d)))
          break;
        if (base >= kPortMin + d && try_add(static_cast<int32_t>(base - d)))
          break;
      }
    }
    if (!ShuffleRange(result, tier3_start, result.size(), random)) return {};
  }

  if (result.size() < count) {
    const size_t need = count - result.size();
    std::vector<uint16_t> pool;
    pool.reserve(available_total - result.size());
    for (uint32_t p = kPortMin; p <= kPortMax; ++p) {
      if (!used[p]) pool.push_back(static_cast<uint16_t>(p));
    }
    if (need > pool.size()) return {};
    for (size_t i = 0; i < need; ++i) {
      uint64_t offset = 0;
      if (!UnbiasedRandomIndex(pool.size() - i, random, offset)) return {};
      std::swap(pool[i], pool[i + static_cast<size_t>(offset)]);
      result.push_back(pool[i]);
    }
  }

  return result;
}

std::vector<uint16_t> SamplePunchPorts(size_t count,
                                       const std::set<uint16_t>& exclude,
                                       const PunchRandom& random) {
  return SamplePunchPortsWithHints(count, exclude, {}, random);
}

std::vector<uint16_t> SampleMultiAnchorWavePorts(
    uint32_t wave, size_t count, uint32_t base_phase,
    const std::set<uint16_t>& exclude,
    const std::vector<uint16_t>& peer_observed_ports,
    const PunchRandom& random) {
  if (!count || count > 512 || !random) return {};
  constexpr uint32_t kPortMin = 1024;
  constexpr uint32_t kPortMax = 65535;
  constexpr uint32_t kPortSpan = kPortMax - kPortMin + 1;
  const uint32_t stride =
      static_cast<uint32_t>(std::max<size_t>(1, kPortSpan / count));
  static constexpr uint32_t kDyadicNum[8] = {0, 4, 2, 6, 1, 5, 3, 7};
  const uint32_t phase =
      (base_phase + (stride * kDyadicNum[wave % 8]) / 8) % stride;

  std::vector<uint8_t> used(65536, 0);
  size_t available_total = 0;
  for (uint32_t p = kPortMin; p <= kPortMax; ++p) {
    if (exclude.count(static_cast<uint16_t>(p)))
      used[p] = 1;
    else
      ++available_total;
  }
  if (count > available_total) return {};

  std::vector<uint16_t> result;
  result.reserve(count);
  auto try_add = [&](int32_t candidate) -> bool {
    if (result.size() >= count || candidate < static_cast<int32_t>(kPortMin) ||
        candidate > static_cast<int32_t>(kPortMax) || used[candidate])
      return false;
    used[candidate] = 1;
    result.push_back(static_cast<uint16_t>(candidate));
    return true;
  };

  if (wave == 0 && !peer_observed_ports.empty()) {
    // Some carriers allocate concurrent blocks to the same subscriber.
    // Check the next positions in *each* observed block before returning
    // to the normal schedule. Keep the same per-socket packet ceiling.
    const size_t hint_cap = std::min<size_t>(count / 4, 48);
    auto hints = peer_observed_ports;
    std::sort(hints.begin(), hints.end());
    hints.erase(std::unique(hints.begin(), hints.end()), hints.end());
    // Response order need not match allocation order. Keep the observed
    // stride only for a consistent sequence, and cover the reverse direction.
    const int32_t step = hints.size() >= 2 ? hints[1] - hints[0] : 0;
    const bool linear = step > 1 && step <= 256 &&
        std::adjacent_find(hints.begin(), hints.end(), [step](int a, int b) {
          return b - a != step;
        }) == hints.end();
    for (int32_t d = 1; d <= 24 && result.size() < hint_cap; ++d) {
      for (auto it = hints.rbegin();
           it != hints.rend() && result.size() < hint_cap; ++it)
        try_add(static_cast<int32_t>(*it) + d);
      if (linear && d <= 6) {
        if (result.size() < hint_cap) try_add(hints.back() + d * step);
        if (result.size() < hint_cap) try_add(hints.front() - d * step);
      }
      if (d % 2 == 0) {
        for (uint16_t port : hints) {
          if (result.size() == hint_cap) break;
          try_add(static_cast<int32_t>(port) - d / 2);
        }
      }
    }
  }

  const size_t comb_start = result.size();
  const size_t comb_slots = count - comb_start;
  const uint32_t eff_stride =
      (comb_start > 0 && comb_slots > 0)
          ? static_cast<uint32_t>(
                std::max<size_t>(1, (kPortSpan + comb_slots - 1) / comb_slots))
          : stride;
  const uint32_t eff_phase = phase % eff_stride;
  for (uint32_t base = kPortMin + eff_phase;
       base <= kPortMax && result.size() < count; base += eff_stride) {

    if (try_add(static_cast<int32_t>(base))) continue;
    for (uint32_t d = 1; d < stride && result.size() < count; ++d) {
      if (base + d <= kPortMax && try_add(static_cast<int32_t>(base + d)))
        break;
      if (base >= kPortMin + d && try_add(static_cast<int32_t>(base - d)))
        break;
    }
  }
  if (!ShuffleRange(result, comb_start, result.size(), random)) return {};

  if (result.size() < count) {
    const size_t need = count - result.size();
    std::vector<uint16_t> pool;
    pool.reserve(available_total - result.size());
    for (uint32_t p = kPortMin; p <= kPortMax; ++p)
      if (!used[p]) pool.push_back(static_cast<uint16_t>(p));
    if (need > pool.size()) return {};
    for (size_t i = 0; i < need; ++i) {
      uint64_t offset = 0;
      if (!UnbiasedRandomIndex(pool.size() - i, random, offset)) return {};
      std::swap(pool[i], pool[i + static_cast<size_t>(offset)]);
      result.push_back(pool[i]);
    }
  }
  return result;
}


PunchDeadlines MakePunchDeadlines(int64_t now, int64_t original,
                                  uint32_t duration, uint32_t reserve) {
  if (now < 0 || original <= now || original - now <= reserve || !duration ||
      duration > 15000 || reserve < 3000 || reserve > 15000)
    return {};
  const auto probe =
      now + std::min<int64_t>(duration, original - now - reserve);
  return {probe, std::min<int64_t>(original, probe + reserve)};
}
PunchTokenBucket::PunchTokenBucket(uint32_t rate, uint32_t burst, int64_t now)
    : rate_(rate), burst_(burst), tokens_(int64_t(burst) * 1000), last_(now) {}
bool PunchTokenBucket::Available(int64_t now) {
  if (now < last_) return false;
  const auto elapsed = std::min<int64_t>(now - last_, 1000 * int64_t(burst_));
  tokens_ =
      std::min<int64_t>(int64_t(burst_) * 1000, tokens_ + elapsed * rate_);
  last_ = now;
  return tokens_ >= 1000;
}
bool PunchTokenBucket::Take(int64_t now) {
  if (!Available(now)) return false;
  tokens_ -= 1000;
  return true;
}
PunchRoundRobin::PunchRoundRobin(const PunchConfig& config, bool pool,
                                 size_t count, int64_t start_ms,
                                 int64_t probe_deadline_ms)
    : count_(count),
      rounds_(pool ? config.pool_probe_rounds : 1),
      round_start_(start_ms) {
  if (rounds_ <= 1) return;
  // The anchor can take ~8 s to reach high ports. Starting all three pool
  // sweeps in the first 2 s leaves no reverse probe after a late matching
  // filter opens. Keep the first sweep immediate and spread the rest across
  // the anchor's send time, leaving a sweep plus dispatch slack at the end.
  const auto send_time_ms = [&](int64_t packets) {
    return (packets * 1000 + config.probe_pps - 1) / config.probe_pps;
  };
  const auto anchor_ms = send_time_ms(
      std::min(config.target_port_count, config.probe_packet_budget));
  const auto latest = probe_deadline_ms - start_ms - send_time_ms(count) - 200;
  interval_ms_ = std::max(interval_ms_, std::min(anchor_ms, latest) /
                                            (rounds_ - 1));
}
std::optional<size_t> PunchRoundRobin::Peek(int64_t now) {
  if (done() || now < round_start_) return {};
  return index_;
}
void PunchRoundRobin::Commit(int64_t now) {
  if (!Peek(now)) return;
  if (index_ == 0) round_start_ = now;
  if (++index_ == count_) {
    index_ = 0;
    ++round_;
    round_start_ = std::max(round_start_ + interval_ms_, now);
  }
}
}  // namespace minirtc
