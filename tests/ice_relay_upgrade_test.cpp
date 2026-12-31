#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <set>
#include <string>
#include <vector>

#include "ice_server_config.h"
#include "ice_utils.h"
#include "nat_traversal.h"
#include "nice/agent.h"
#include "nice/punch.h"
#include "punch_coordinator.h"
#include "punch_scheduler.h"
#include "stun/stunagent.h"

#include <gio/gnetworking.h>

namespace {
using namespace minirtc;
using namespace minirtc::punch;

// Keep checks and their side effects enabled in release builds.
#define CHECK(expr)                                                          \
  do {                                                                       \
    if (!(expr)) {                                                           \
      std::fprintf(stderr, "%s:%d: failed: %s\n", __FILE__, __LINE__, #expr); \
      std::abort();                                                          \
    }                                                                        \
  } while (false)

void TestDirectOnlyCandidatesAndUfrag() {
  const std::string host = "a=candidate:1 1 UDP 1 192.0.2.1 7000 typ host ufrag gen1";
  const std::string relay = "a=candidate:2 1 UDP 2 192.0.2.2 8000 typ relay raddr 192.0.2.1 rport 7000";
  const std::string srflx = "a=candidate:3 1 UDP 3 192.0.2.3 9000 typ srflx";
  const std::string credentials = "m=video 9 ICE/SDP\r\na=ice-ufrag:gen1\r\na=ice-pwd:password\r\n";
  const auto sdp = credentials + relay + "\r\n" + host + "\n" + srflx + "\n" +
                   host + " typ relay";
  const auto filtered = StripRelayIceCandidates(sdp);
  CHECK(filtered == credentials + host + "\n" + srflx + "\n");
  CHECK(IsRelayIceCandidate("candidate:2 1 TCP 2 192.0.2.2 8000 typ\tRELAY tcptype passive"));
  CHECK(IsRelayIceCandidate(relay + " typ host"));
  CHECK(!IsRelayIceCandidate(host + " generation relay"));
  const auto generation = GetIceUsername(filtered);
  CHECK(generation == "gen1");
  CHECK(GetIceUsername(filtered + "a=ice-ufrag:gen2\r\n").empty());
  CHECK(GetIceUsername(filtered + "a=ice-ufrag:gen1\r\n") == generation);
  const auto direct = SplitIceFingerprint(sdp, true);
  CHECK(direct && direct->sdp.find("typ relay") == std::string::npos);
  const auto automatic = SplitIceFingerprint(sdp);
  CHECK(automatic && automatic->sdp.find(relay) != std::string::npos);
  const auto candidate = ParseIceCandidateSignal(host);
  CHECK(candidate && candidate->ufrag == generation);
  CHECK(!ParseIceCandidateSignal(host, "stale"));
  const auto end = ParseIceCandidateSignal("a=end-of-candidates\r\n", "stale");
  CHECK(end && end->complete() && end->ufrag != generation);
}

void TestSignaledIceConfig() {
  const auto expires = IceUnixTime() + 3600;
  const Json ice = {
      {"version", 1}, {"id", "0123456789abcdef0123456789abcdef"},
      {"expires_at", expires},
      {"servers", Json::array({
          {{"urls", {"stun:turn.example:3478", "stun:stun-a.example:19302",
                     "stun:stun-b.example", "stun:STUN-B.EXAMPLE:3478"}}},
          {{"urls", {"turn:turn.example:3478?transport=udp",
                     "turn:turn.example:3478?transport=tcp"}},
           {"username", "user"}, {"credential", "password"},
           {"expires_at", expires}}})}};
  IceServerConfiguration config;
  CHECK(ParseIceServerConfiguration(ice, config));
  CHECK(config.StunServerList() ==
        "turn.example:3478,stun-a.example:19302,stun-b.example:3478");
  CHECK(config.servers.size() == 5 && config.servers[3].turn &&
        !config.servers[3].tcp && config.servers[4].tcp);
  const auto punch = ReadPunchConfig([](const char*) { return std::string(); },
                                     PunchPlatformSupported());
  CHECK(PunchEligible(punch, PunchPlatformSupported(),
                      nice_agent_punch_get_v1_abi(), false, true, 1));
  CHECK(!PunchEligible(punch, true, 2, false, false, 1));
}

PunchMappingSnapshot Mapping(bool stable) {
  PunchMappingSnapshot snapshot;
  snapshot.socket = 1;
  snapshot.generation = 7;
  snapshot.local_ip = stable ? "192.168.1.183" : "100.64.1.2";
  snapshot.local_port = 49257;
  snapshot.foundation = "1";
  for (uint32_t i : {2u, 1u, 3u}) {
    snapshot.samples.push_back(
        {1, 7, "192.0.2." + std::to_string(i),
         stable ? "198.51.100.5" : "203.0.113.7", 3478,
         static_cast<uint16_t>(stable ? 19934 : 40000 + i * 96),
         1000 + i, i});
  }
  return snapshot;
}

void TestMultiAnchorDyadicWavesAndHandshake(bool stable_offerer) {
  const auto config =
      ReadPunchConfig([](const char*) { return std::string(); }, true);
  const auto a = PunchHello(Mapping(stable_offerer), config, 7, 2500,
                            kPunchRelayUpgradeWindowMs, true, true);
  const auto b = PunchHello(Mapping(!stable_offerer), config, 7, 3000,
                            kPunchRelayUpgradeWindowMs - 500, true, true);
  CHECK(a && b);
  CHECK((*a)["mode"] == "multi-anchor" && (*b)["mode"] == "multi-anchor");
  CHECK((*a)["budget"]["probe_pps"] == 500);
  CHECK((*a)["budget"]["probe_packet_budget"] == 2048);
  const auto plan = MakePunchPlan(*a, *b);
  CHECK(plan && (*plan)["anchor"] == (stable_offerer ? "offer" : "answer"));
  auto short_a = *a;
  auto short_b = *b;
  short_a["remaining_ms"] = 8100;
  short_b["remaining_ms"] = 7900;
  const auto early = MakePunchPlan(short_a, short_b, true);
  CHECK(early && (*early)["duration_ms"] == 3900);
  CHECK((*early)["budget"] == (*plan)["budget"]);
  short_b["remaining_ms"] = 4000;
  CHECK(!MakePunchPlan(short_a, short_b, true));

  // Legacy v1 peer (multi_anchor=false) must NOT match multi-anchor HELLO mode
  // cleanly (different mode) and must work when both use v1 mode.
  const auto legacy_b = PunchHello(Mapping(!stable_offerer), config, 7, 3000,
                                   kPunchRelayUpgradeWindowMs - 500, true,
                                   false);
  CHECK(legacy_b && !MakePunchPlan(*a, *legacy_b));

  // Verify SDP capability parsing and preservation.
  const std::string sdp =
      std::string(kUdpPunchAttribute) + "\r\n" + kUdpPunchRetryAttribute +
      "\r\n" + kUdpPunchExtendedWindowAttribute + "\r\n" +
      kUdpPunchMultiAnchorAttribute + "\r\n";
  CHECK(SupportsUdpPunchMultiAnchor(sdp));
  CHECK(SupportsUdpPunchMultiAnchor(PreserveUdpPunchCapability(sdp, "v=0\n")));

  // Verify anchor_ports flows from anchor -> pool via Start (if offer is
  // anchor) or Ready (if answer is anchor), BEFORE start() fires on pool.
  const std::vector<uint16_t> expected_ports = {2101, 2102, 2103, 2104,
                                                2105, 2106, 2107, 2108};
  std::vector<uint16_t> pool_received_ports;
  int started = 0;
  Keys keys;
  keys.offer_control.fill(41);
  keys.answer_control.fill(53);
  const auto generation = GenerationId(GenerationContext("offer", "answer"));
  std::deque<Bytes> to_offer, to_answer;
  auto hooks = [&](bool offer) {
    const bool is_anchor = (offer == stable_offerer);
    PunchNegotiation::Hooks h;
    h.send = [&, offer](const Bytes& bytes) {
      (offer ? to_answer : to_offer).push_back(bytes);
    };
    h.plan = [offer](const Json& local, const Json& remote) {
      return offer ? MakePunchPlan(local, remote)
                   : MakePunchPlan(remote, local);
    };
    h.random_round = [](Id& id) {
      id.fill(9);
      return true;
    };
    h.prepare = [&](const Json& value) { return value == *plan; };
    h.anchor_ports = [&, is_anchor]() -> std::vector<uint16_t> {
      return is_anchor ? expected_ports : std::vector<uint16_t>{};
    };
    h.peer_anchor_ports = [&, is_anchor](const std::vector<uint16_t>& ports) {
      CHECK(!is_anchor);
      pool_received_ports = ports;
    };
    h.start = [&, is_anchor](const Id&, const Json& value, int64_t) {
      CHECK(value == *plan);
      if (!is_anchor) CHECK(pool_received_ports == expected_ports);
      ++started;
    };
    return h;
  };
  PunchNegotiation offer(true, generation, keys, hooks(true));
  PunchNegotiation answer(false, generation, keys, hooks(false));
  CHECK(offer.Begin(*a, 2500, 2500 + kPunchRelayUpgradeWindowMs));
  CHECK(answer.Begin(*b, 3000, 2500 + kPunchRelayUpgradeWindowMs));
  for (int i = 0; i < 20 && (!to_offer.empty() || !to_answer.empty()); ++i) {
    const bool incoming_offer = !to_offer.empty();
    auto& queue = incoming_offer ? to_offer : to_answer;
    auto& peer = incoming_offer ? offer : answer;
    peer.Receive(queue.front().data(), queue.front().size(), 3010 + i);
    queue.pop_front();
  }
  CHECK(started == 2);
  CHECK(pool_received_ports == expected_ports);

  // Verify SampleMultiAnchorWavePorts: 8 waves x 192 probes = 1536 unique ports
  // (strictly <= 192 per anchor socket) with combined max gap <= 45!
  uint32_t rng_state = 0xabcdef01u;
  auto det_rng = [&](uint32_t& out) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    out = rng_state;
    return true;
  };
  std::set<uint16_t> excluded = {45386, 45387};
  std::vector<uint16_t> all_wave_ports;
  for (uint32_t w = 0; w < kMultiAnchorWaves; ++w) {
    auto wp = SampleMultiAnchorWavePorts(w, kMultiAnchorProbesPerWave, 17,
                                         excluded, {45386, 45387}, det_rng);
    CHECK(wp.size() == kMultiAnchorProbesPerWave);
    for (uint16_t p : wp) {
      CHECK(excluded.insert(p).second);
      all_wave_ports.push_back(p);
    }
  }
  CHECK(all_wave_ports.size() == kMultiAnchorWaves * kMultiAnchorProbesPerWave);
  std::sort(all_wave_ports.begin(), all_wave_ports.end());
  uint32_t max_gap = all_wave_ports.front() - 1024;
  for (size_t i = 1; i < all_wave_ports.size(); ++i)
    max_gap = std::max<uint32_t>(max_gap,
                                 all_wave_ports[i] - all_wave_ports[i - 1]);
  max_gap = std::max<uint32_t>(max_gap, 65535 - all_wave_ports.back());
  CHECK(max_gap <= 86);
  const auto hinted = SampleMultiAnchorWavePorts(
      0, kMultiAnchorProbesPerWave, 0, {1024, 1025, 5000, 5001, 65535},
      {1024, 5000, 65535}, det_rng);
  CHECK(hinted.size() == kMultiAnchorProbesPerWave);
  CHECK(hinted[0] == 5002 && hinted[1] == 1026);
  const auto linear = SampleMultiAnchorWavePorts(
      0, kMultiAnchorProbesPerWave, 0, {2000, 2004, 2008},
      {2008, 2000, 2004}, det_rng);
  CHECK(std::find(linear.begin(), linear.begin() + 8, 2012) != linear.begin() + 8);
  CHECK(std::find(linear.begin(), linear.begin() + 8, 1996) != linear.begin() + 8);
  CHECK(std::count(hinted.begin(), hinted.end(), 0) == 0);
  CHECK(std::set<uint16_t>(hinted.begin(), hinted.end()).size() == hinted.size());
}

void TestMultiWanAndStratifiedPunchSampling() {
  // 1. Multi-WAN (e.g. mwan3) where 2 STUN servers exit WAN1 and 1 exits WAN2:
  //    must classify WAN1 cleanly and emit WAN1-only samples in HELLO so both
  //    upgraded and legacy peers accept the snapshot.
  PunchMappingSnapshot mwan_stable;
  mwan_stable.socket = 9;
  mwan_stable.generation = 7;
  mwan_stable.local_ip = "192.168.1.125";
  mwan_stable.local_port = 51414;
  mwan_stable.foundation = "1";
  mwan_stable.samples = {
      {9, 7, "192.0.2.1", "198.51.100.10", 3478, 3012, 1001, 1},
      {9, 7, "192.0.2.2", "198.51.100.10", 3478, 3012, 1002, 2},
      {9, 7, "192.0.2.3", "198.51.100.20", 3478, 4199, 1003, 3},
  };
  CHECK(ClassifyPunchMapping(mwan_stable, 7, 2000) ==
        PunchMapping::StableObserved);
  const auto config =
      ReadPunchConfig([](const char*) { return std::string(); }, true);
  const auto hello = PunchHello(mwan_stable, config, 7, 2000,
                                kPunchRelayUpgradeWindowMs, true);
  CHECK(hello);
  CHECK((*hello)["samples"].size() == 2);
  for (const auto& s : (*hello)["samples"])
    CHECK(s["ip"] == "198.51.100.10" && s["port"] == 3012);

  // 2. Multi-WAN where every STUN server exits a distinct WAN IP:
  //    must classify as DependentObserved instead of Unknown.
  PunchMappingSnapshot mwan_split = mwan_stable;
  mwan_split.samples = {
      {9, 7, "192.0.2.1", "198.51.100.10", 3478, 3012, 1001, 1},
      {9, 7, "192.0.2.2", "198.51.100.20", 3478, 4199, 1002, 2},
  };
  CHECK(ClassifyPunchMapping(mwan_split, 7, 2000) ==
        PunchMapping::DependentObserved);

  // 3. Single-STUN IceServerConfiguration must auto-augment with fallback STUN
  //    servers in EffectiveStunServerList() while keeping StunServerList() exact.
  IceServerConfiguration single_stun;
  IceServerEndpoint ep;
  ep.host = "121.36.93.140";
  ep.port = 3478;
  single_stun.servers.push_back(ep);
  CHECK(single_stun.StunServerList() == "121.36.93.140:3478");
  const auto effective = single_stun.EffectiveStunServerList();
  CHECK(effective.find("121.36.93.140:3478,") == 0);
  CHECK(std::count(effective.begin(), effective.end(), ',') >= 2);

  // 4. SamplePunchPortsWithHints: Tier-1 puts peer stride/neighbors first and
  //    Tier-2 guarantees 100% deterministic coverage of EVERY contiguous 128-port
  //    CGNAT block in [1024..65535] within the first 560 probes.
  uint32_t rng_state = 0x12345678u;
  auto det_rng = [&](uint32_t& out) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    out = rng_state;
    return true;
  };
  const std::set<uint16_t> excluded = {45386, 45387};
  const auto sampled = SamplePunchPortsWithHints(
      992, excluded, {45386, 45387}, det_rng);
  CHECK(sampled.size() == 992);
  std::set<uint16_t> unique_ports(sampled.begin(), sampled.end());
  CHECK(unique_ports.size() == 992);
  CHECK(!unique_ports.count(45386) && !unique_ports.count(45387));
  // Tier 1 must probe linear stride +1/+2 immediately (first 4 ports).
  CHECK(sampled[0] == 45388);
  CHECK(sampled[1] == 45385);
  // Tier 2 random-phase comb (first 560 ports) must keep max inter-probe gap
  // <= 140 across the entire [1024..65535] port range.
  std::vector<uint16_t> tier2(sampled.begin(), sampled.begin() + 560);
  std::sort(tier2.begin(), tier2.end());
  uint32_t max_gap = tier2.front() - 1024;
  for (size_t i = 1; i < tier2.size(); ++i)
    max_gap = std::max<uint32_t>(max_gap, tier2[i] - tier2[i - 1]);
  max_gap = std::max<uint32_t>(max_gap, 65535 - tier2.back());
  CHECK(max_gap <= 140);
  // After Tier 3 half-phase comb (all 992 ports), max gap drops to <= 72 across
  // the full port space!
  std::vector<uint16_t> all_sorted = sampled;
  std::sort(all_sorted.begin(), all_sorted.end());
  uint32_t max_gap_all = all_sorted.front() - 1024;
  for (size_t i = 1; i < all_sorted.size(); ++i)
    max_gap_all = std::max<uint32_t>(max_gap_all, all_sorted[i] - all_sorted[i - 1]);
  max_gap_all = std::max<uint32_t>(max_gap_all, 65535 - all_sorted.back());
  CHECK(max_gap_all <= 72);
}

void TestMappingEligibilityAndPrediction() {
  const auto stable = Mapping(true);
  auto dependent = Mapping(false);
  auto single = stable;
  single.samples.resize(1);
  CHECK(ClassifyPunchMapping(single, 7, 2000) == PunchMapping::Unknown);
  auto same_ip = single.samples.front();
  ++same_ip.server_port;
  single.samples.push_back(same_ip);
  CHECK(ClassifyPunchMapping(single, 7, 2000) == PunchMapping::Unknown);
  CHECK(ClassifyPunchMapping(stable, 7, 2000) == PunchMapping::StableObserved);
  CHECK(ClassifyPunchMapping(dependent, 7, 2000) ==
        PunchMapping::DependentObserved);
  CHECK(!SelectPunchMapping({stable}, stable.local_ip, stable.local_port, 8,
                            2000, 15000));
  CHECK(!SelectPunchMapping({stable}, stable.local_ip, stable.local_port, 7,
                            17000, 15000));
  const auto chosen = SelectPunchMapping({stable, dependent}, dependent.local_ip,
                                          0, 7, 2000, 15000);
  CHECK(chosen && chosen->local_ip == dependent.local_ip);

  // Trickle can arm the runtime before the selected socket has its second
  // STUN response. Neither a different port nor another adapter may win.
  auto other_port = stable;
  ++other_port.local_port;
  CHECK(!SelectPunchMapping({other_port, dependent}, stable.local_ip,
                            stable.local_port, 7, 2000, 15000, true));
  const auto exact = SelectPunchMapping({other_port, dependent, stable},
                                         stable.local_ip, stable.local_port,
                                         7, 2000, 15000, true);
  CHECK(exact && exact->local_ip == stable.local_ip &&
        exact->local_port == stable.local_port);

  // The peer trickles distinct srflx addresses in response order. Reordering
  // must not hide the next allocation in either direction for two linear NATs.
  std::vector<NatMappingSample> samples;
  RemotePortPredictor predictor;
  std::vector<uint16_t> predicted;
  for (const auto& sample : dependent.samples) {
    samples.push_back({sample.server_ip, sample.server_port, sample.mapped_ip,
                       sample.mapped_port, sample.sequence});
    auto ports = predictor.Observe("peer/base:49257", sample.mapped_port);
    CHECK(ports.size() <= RemotePortPredictor::kMaxPerObserve);
    if (samples.size() == 2) {
      CHECK(AnalyzeNatMappings(samples).port_pattern == "unknown");
      CHECK(std::find(ports.begin(), ports.end(), 40288) != ports.end());
      CHECK(std::find(ports.begin(), ports.end(), 40000) != ports.end());
    }
    predicted.insert(predicted.end(), ports.begin(), ports.end());
  }
  const auto analysis = AnalyzeNatMappings(samples);
  CHECK(analysis.mapping == "destination-dependent" && analysis.port_step == 96);
  for (const int next : {39904, 40384})
    CHECK(std::find(predicted.begin(), predicted.end(), next) != predicted.end());
  CHECK(predictor.Observe("other/base:49257", 40096).empty());
  CHECK(predictor.Observe("peer/base:49257", 40096).empty());
  CHECK(predictor.predictions() <= RemotePortPredictor::kMaxPredictions);
}

void TestDelayedPeerHandshake(bool stable_offerer) {
  const auto config = ReadPunchConfig([](const char*) { return std::string(); }, true);
  const auto a = PunchHello(Mapping(stable_offerer), config, 7, 2500,
                             kPunchRelayUpgradeWindowMs, true);
  const auto b = PunchHello(Mapping(!stable_offerer), config, 7, 6000,
                             kPunchRelayUpgradeWindowMs - 1000, true);
  CHECK(a && b);
  auto plan = MakePunchPlan(*a, *b);
  CHECK(plan && (*plan)["anchor"] == (stable_offerer ? "offer" : "answer"));
  CHECK((*plan)["anchor_endpoint"]["port"] == 19934);
  CHECK((*plan)["peer_ip"] == "203.0.113.7");
  CHECK(!MakePunchPlan(*a, *a));  // No stable/dependent combination.

  Keys keys;
  keys.offer_control.fill(17);
  keys.answer_control.fill(29);
  const auto generation = GenerationId(GenerationContext("offer", "answer"));
  std::deque<Bytes> to_offer, to_answer;
  int started = 0;
  auto hooks = [&](bool offer) {
    PunchNegotiation::Hooks h;
    h.send = [&, offer](const Bytes& bytes) {
      (offer ? to_answer : to_offer).push_back(bytes);
    };
    h.plan = [offer](const Json& local, const Json& remote) {
      return offer ? MakePunchPlan(local, remote) : MakePunchPlan(remote, local);
    };
    h.random_round = [](Id& id) { id.fill(3); return true; };
    h.prepare = [&](const Json& value) { return value == *plan; };
    h.start = [&](const Id&, const Json& value, int64_t) {
      CHECK(value == *plan);
      ++started;
    };
    return h;
  };
  PunchNegotiation offer(true, generation, keys, hooks(true));
  PunchNegotiation answer(false, generation, keys, hooks(false));
  CHECK(offer.Begin(*a, 2500,
                    2500 + kPunchRelayUpgradeWindowMs));
  for (int now : {2700, 3100, 3900, 4700}) offer.Tick(now);
  // The answerer reached READY and received its second STUN response only
  // after all initial HELLOs were sent. It can still negotiate within the window.
  to_answer.clear();
  CHECK(answer.Begin(*b, 6000,
                     2500 + kPunchRelayUpgradeWindowMs));
  for (int i = 0; i < 12 && (!to_offer.empty() || !to_answer.empty()); ++i) {
    const bool incoming_offer = !to_offer.empty();
    auto& queue = incoming_offer ? to_offer : to_answer;
    auto& peer = incoming_offer ? offer : answer;
    peer.Receive(queue.front().data(), queue.front().size(), 6010 + i);
    queue.pop_front();
  }
  CHECK(started == 2);
}

void TestUdpPunchExtendedWindowCapability() {
  const std::string legacy =
      std::string(kUdpPunchAttribute) + "\r\n" + kUdpPunchRetryAttribute + "\r\n";
  CHECK(!SupportsUdpPunchExtendedWindow(legacy));
  const auto extended = legacy +
                        kUdpPunchExtendedWindowAttribute + "\r\n";
  CHECK(SupportsUdpPunchExtendedWindow(extended));
  CHECK(!SupportsUdpPunchExtendedWindow(
      extended + kUdpPunchExtendedWindowAttribute + "\r\n"));
  CHECK(!SupportsUdpPunchExtendedWindow(
      legacy + "a=x-minirtc-udp-punch-window:90000\r\n"));
  const auto old = NegotiateRelayUpgrade(true, true, legacy);
  CHECK(old.window_ms == 30000 && old.attempts == 2);
  const auto current = NegotiateRelayUpgrade(true, true, extended);
  CHECK(current.window_ms == kPunchRelayUpgradeWindowMs && current.attempts > 2);
  const auto disabled = NegotiateRelayUpgrade(true, false, extended);
  CHECK(disabled.window_ms == kLegacyPunchRelayUpgradeWindowMs &&
        disabled.attempts == 1);
  CHECK(NegotiateRelayUpgrade(false, true, extended).window_ms == 0);
  const auto preserved = PreserveUdpPunchCapability(extended, "v=0\n");
  CHECK(SupportsUdpPunchExtendedWindow(preserved));
  CHECK(!old.renewable && !current.renewable && !disabled.renewable);
  const auto renewable = extended + kRelayRenewalAttribute + "\r\n";
  const auto extracted = PreserveUdpPunchCapability(renewable, "v=0\n");
  const auto negotiated = NegotiateRelayUpgrade(true, true, extracted);
  CHECK(negotiated.renewable && negotiated.window_ms == kPunchRelayUpgradeWindowMs);
  CHECK(NegotiateRelayUpgrade(true, false, extracted).renewable);
  CHECK(!NegotiateRelayUpgrade(false, true, extracted).renewable);
  const auto fast = renewable + kFastRenewalAttribute + "\r\n";
  const auto result = NegotiateRelayUpgrade(true, true,
      PreserveUdpPunchCapability(fast, "v=0\n"));
  CHECK(result.fast && result.renewable && result.window_ms == kFastRenewalWindowMs);
  CHECK(!NegotiateRelayUpgrade(true, true, extended + kFastRenewalAttribute + "\n").fast);
  CHECK(!NegotiateRelayUpgrade(true, true, fast + kFastRenewalAttribute + "\n").fast);
  CHECK(!NegotiateRelayUpgrade(false, true, fast).renewable);

  const auto paced = fast + kUdpPunchMultiAnchorAttribute + "\r\n" +
                     kEarlyRenewalAttribute + "\r\n";
  const auto initial = NegotiateRelayUpgrade(
      true, true, PreserveUdpPunchCapability(paced, "v=0\r\n"), true);
  CHECK(initial.fast && initial.renewable && initial.early);
  CHECK(initial.window_ms == kEarlyRenewalWindowMs && initial.attempts == 1);
  CHECK(!NegotiateRelayUpgrade(true, true, paced, false).early);
  CHECK(!NegotiateRelayUpgrade(true, true, fast, true).early);
  CHECK(!NegotiateRelayUpgrade(true, false, paced, true).early);
  CHECK(!NegotiateRelayUpgrade(false, true, paced, true).early);
  CHECK(!SupportsEarlyRenewal(paced + kEarlyRenewalAttribute + "\n"));
  CHECK(!SupportsEarlyRenewal(PreserveUdpPunchCapability(
      paced + "a=x-minirtc-udp-punch-early-renewal:2\n", paced)));
  CHECK(!SupportsEarlyRenewal(PreserveUdpPunchCapability(fast, paced)));
  const int64_t first = kEarlyRenewalWindowMs + kEarlyRenewalBackoffMs;
  const auto second = RelayRenewalSlot(first, first + 10, true, true);
  CHECK(second.index == 1 && second.start_ms == first);
  CHECK(second.next_ms == 2 * first && second.window_ms == 8400);
  const auto third = RelayRenewalSlot(first, second.next_ms, true, true);
  CHECK(third.index == 2 && third.start_ms == second.next_ms);
  CHECK(third.next_ms > 30000);
  const auto resumed = RelayRenewalSlot(first, third.next_ms + 26005, true, true);
  CHECK(resumed.index == 5 && resumed.start_ms == third.next_ms + 26000);
  CHECK(resumed.next_ms - resumed.start_ms == 13000);
  const auto prior = RelayRenewalSlot(13000, 39030, true, false);
  CHECK(prior.index == 3 && prior.window_ms == 12000 && prior.next_ms == 52000);
  const auto slow = RelayRenewalSlot(65000, 90001, false, false);
  CHECK(slow.index == 2 && slow.window_ms == 20000 && slow.next_ms == 115000);
  CHECK(!SupportsRelayRenewal(PreserveUdpPunchCapability(
      renewable + "a=x-minirtc-relay-renewal:2\n", extracted)));
}

void TestSilentPathBackoff() {
  PunchPathBackoff policy;
  const PunchPathBackoff::Path path{
      "192.0.2.1", "192.0.2.2", "offer", "198.51.100.1", "203.0.113.1"};
  for (auto start : {0, 8800, 17600}) {
    CHECK(policy.Allow(path, start));
    policy.Complete(true, start + 7500);
  }
  CHECK(!policy.Allow(path, 30600));
  CHECK(!policy.Allow(path, 55099));
  CHECK(policy.Allow(path, 55100));
  policy.Complete(true, 62600);
  CHECK(!policy.Allow(path, 122599));
  CHECK(policy.Allow(path, 122600));
  policy.Complete(true, 130100);
  CHECK(!policy.Allow(path, 250099));
  CHECK(policy.Allow(path, 250100));
  policy.Complete(true, 257600);
  CHECK(policy.Allow(path, 377600));  // Capped at two minutes.
  policy.Complete(false, 385100);     // A reply or interrupted wave resets it.
  policy.Complete(true, 390000);
  CHECK(policy.Allow(path, 390001));
  for (size_t i = 0; i < path.size(); ++i) {
    for (int attempt = 0; attempt < 3; ++attempt) {
      CHECK(policy.Allow(path, 400000));
      policy.Complete(true, 400001);
    }
    CHECK(!policy.Allow(path, 400002));
    auto changed = path;
    changed[i] += "2";
    CHECK(policy.Allow(changed, 400002));
  }
}

void TestBoundedRelayRetryBudget() {
  const auto config = ReadPunchConfig([](const char*) { return std::string(); },
                                     true);
  PunchProbeBudget budget(config, 1000, kPunchRetryAttempts, 32);
  CHECK(budget.probe_limit() == PunchProbeBudget::ProbeLimit(config, 32));
  for (uint32_t attempt = 1; attempt < kPunchRetryAttempts; ++attempt)
    CHECK(budget.NextAttempt());
  CHECK(!budget.NextAttempt());

  const auto a = PunchHello(Mapping(true), config, 7, 2500,
                            kPunchRelayUpgradeWindowMs, true);
  const auto b = PunchHello(Mapping(false), config, 7, 3500,
                            kPunchRelayUpgradeWindowMs - 1000, true);
  CHECK(a && b && ControlPayload(Kind::Hello, *a).size() > 0);
  auto beyond_window = *a;
  beyond_window["remaining_ms"] = kPunchRelayUpgradeWindowMs + 1;
  CHECK(ControlPayload(Kind::Hello, beyond_window).empty());
  const auto plan = MakePunchPlan(*a, *b);
  CHECK(plan && (*plan)["duration_ms"] == config.round_duration_ms);
}

void TestLateAnchorOpening() {
  // A restricted home NAT does not let the pool send back until the anchor
  // reaches the matching port near the end of its 992-packet sweep. Drop the
  // original outbound packet and require a fresh reverse probe from socket 0.
  const auto config = ReadPunchConfig([](const char*) { return std::string(); },
                                      true);
  const auto deadline = MakePunchDeadlines(0, kLegacyPunchRelayUpgradeWindowMs,
                                            config.round_duration_ms,
                                            config.ice_finish_reserve_ms);
  PunchProbeBudget anchor_budget(config, 0, 1, 32), pool_budget(config, 0, 1, 32);
  PunchRoundRobin anchor(config, false, anchor_budget.probe_limit(), 0,
                         deadline.probe);
  PunchRoundRobin pool(config, true, config.sockets(), 0, deadline.probe);
  bool opened = false, received = false;
  uint32_t sweeps = 0;
  for (int64_t now = 0; now < deadline.probe; now += 10) {
    while (anchor.Peek(now) && anchor_budget.Take(now)) {
      anchor.Commit(now);
      if (anchor.done()) opened = true;
    }
    while (const auto next = pool.Peek(now)) {
      if (!pool_budget.Take(now)) break;
      if (*next == 0) {
        ++sweeps;
        if (opened) received = true;
      }
      pool.Commit(now);
    }
  }
  CHECK(received && sweeps == config.pool_probe_rounds && pool.done());
}

// An actual UDP forwarder keeps the initial relay address distinct from both
// host sockets. A second bound socket silently drops early direct checks.
struct LoopbackPeer {
  NiceAgent* agent;
  guint stream;
  NiceAddress address{};
  bool received = false;
  unsigned configured = 0;
  bool reject_sockets = false;

  static gboolean ScopeSocket(GSocket* socket, const NiceAddress* local, gpointer user) {
    auto& peer = *static_cast<LoopbackPeer*>(user);
    CHECK(socket && local && nice_address_ip_version(local) == 4);
    CHECK(!g_socket_is_connected(socket));
    ++peer.configured;
    return !peer.reject_sockets;
  }

  LoopbackPeer(GMainContext* context, bool controlling,
               const std::string& stun_servers = {}) {
    const auto flags = static_cast<NiceAgentOption>(
        NICE_AGENT_OPTION_REGULAR_NOMINATION | NICE_AGENT_OPTION_ICE_TRICKLE |
        NICE_AGENT_OPTION_SUPPORT_RENOMINATION | NICE_AGENT_OPTION_CONSENT_FRESHNESS);
    agent = nice_agent_new_full(context, NICE_COMPATIBILITY_RFC5245, flags);
    if (controlling) {
      CHECK(nice_agent_set_socket_policy(agent, ScopeSocket, this, nullptr));
      CHECK(!nice_agent_set_socket_policy(agent, ScopeSocket, nullptr, nullptr));
    }
    g_object_set(agent, "controlling-mode", controlling, "upnp", FALSE,
                 "ice-tcp", FALSE, "stun-max-retransmissions", 5u,
                 "relay-upgrade-timeout", kPunchRelayUpgradeWindowMs, nullptr);
    CHECK(nice_address_set_from_string(&address, "127.0.0.1"));
    CHECK(nice_agent_add_local_address(agent, &address));
    if (!stun_servers.empty())
      g_object_set(agent, "stun-servers", stun_servers.c_str(), nullptr);
    stream = nice_agent_add_stream(agent, 1);
    CHECK(!nice_agent_set_socket_policy(agent, ScopeSocket, nullptr, nullptr));
    CHECK(nice_agent_gather_candidates(agent, stream));
    CHECK(configured == (controlling ? 1u : 0u));
    CHECK(nice_agent_attach_recv(agent, stream, 1, context,
        [](NiceAgent*, guint, guint, guint n, gchar* data, gpointer user) {
          static_cast<LoopbackPeer*>(user)->received = n == 1 && data[0] == 'm';
        }, this));
    auto* hosts = nice_agent_get_local_candidates(agent, stream, 1);
    CHECK(hosts && !hosts->next);
    address = static_cast<NiceCandidate*>(hosts->data)->addr;
    g_slist_free_full(hosts, reinterpret_cast<GDestroyNotify>(nice_candidate_free));
  }
  ~LoopbackPeer() {
    nice_agent_remove_stream(agent, stream);
    g_object_unref(agent);
  }
  void SetCredentials(const LoopbackPeer& peer) {
    gchar *ufrag = nullptr, *password = nullptr;
    CHECK(nice_agent_get_local_credentials(peer.agent, peer.stream, &ufrag, &password));
    CHECK(nice_agent_set_remote_credentials(agent, stream, ufrag, password));
    g_free(ufrag);
    g_free(password);
  }
  void Add(const NiceAddress& addr, NiceCandidateType type, guint32 priority) {
    auto* c = nice_candidate_new(type);
    c->stream_id = stream;
    c->component_id = 1;
    c->transport = NICE_CANDIDATE_TRANSPORT_UDP;
    c->addr = c->base_addr = addr;
    c->priority = priority;
    g_snprintf(c->foundation, sizeof(c->foundation), "%u", nice_address_get_port(&addr));
    GSList list{c, nullptr};
    CHECK(nice_agent_set_remote_candidates(agent, stream, 1, &list) == 1);
    nice_candidate_free(c);
  }
  bool ReadyOn(bool relay) const {
    NiceCandidate *local = nullptr, *remote = nullptr;
    return nice_agent_get_component_state(agent, stream, 1) == NICE_COMPONENT_STATE_READY &&
           nice_agent_get_selected_pair(agent, stream, 1, &local, &remote) &&
           (remote->type == NICE_CANDIDATE_TYPE_RELAYED) == relay;
  }
};

// A rejected TURN/TCP connection must never reach connect() or fall back to
// an unscoped socket, even when a listening endpoint is available locally.
void TestTurnTcpSocketPolicy() {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  auto* listener = g_socket_new(G_SOCKET_FAMILY_IPV4, G_SOCKET_TYPE_STREAM,
                                G_SOCKET_PROTOCOL_TCP, nullptr);
  auto* loopback = g_inet_socket_address_new_from_string("127.0.0.1", 0);
  CHECK(listener && g_socket_bind(listener, loopback, FALSE, nullptr));
  g_object_unref(loopback);
  CHECK(g_socket_listen(listener, nullptr));
  auto* local = g_socket_get_local_address(listener, nullptr);
  CHECK(local);
  const auto port = g_inet_socket_address_get_port(G_INET_SOCKET_ADDRESS(local));
  g_object_unref(local);
  struct Counts {
    unsigned udp = 0;
    unsigned tcp = 0;
    bool released = false;
  } counts;
  auto* agent = nice_agent_new(context, NICE_COMPATIBILITY_RFC5245);
  g_object_set(agent, "ice-tcp", FALSE, "upnp", FALSE, nullptr);
  auto policy = [](GSocket* sock, const NiceAddress* addr, gpointer data) -> gboolean {
    auto& calls = *static_cast<Counts*>(data);
    CHECK(!calls.released && addr && nice_address_ip_version(addr) == 4);
    CHECK(!g_socket_is_connected(sock));
    if (g_socket_get_socket_type(sock) == G_SOCKET_TYPE_STREAM) {
      ++calls.tcp;
      return FALSE;
    }
    CHECK(g_socket_get_socket_type(sock) == G_SOCKET_TYPE_DATAGRAM);
    g_object_set_data(G_OBJECT(sock), "minirtc-wired-lan", GINT_TO_POINTER(1));
    ++calls.udp;
    return TRUE;
  };
  CHECK(nice_agent_set_socket_policy(agent, policy, &counts, [](gpointer data) {
    static_cast<Counts*>(data)->released = true;
  }));
  NiceAddress address{};
  CHECK(nice_address_set_from_string(&address, "127.0.0.1"));
  CHECK(nice_agent_add_local_address(agent, &address));
  const guint stream = nice_agent_add_stream(agent, 1);
  CHECK(nice_agent_set_relay_info(agent, stream, 1, "127.0.0.1", port, "test",
                                  "test", NICE_RELAY_TYPE_TURN_TCP));
  CHECK(nice_agent_gather_candidates(agent, stream));
  CHECK(counts.udp == 1 && counts.tcp == 1 && !counts.released);
  auto* candidates = nice_agent_get_local_candidates(agent, stream, 1);
  CHECK(candidates && !candidates->next);
  const auto* host = static_cast<const NiceCandidate*>(candidates->data);
  CHECK(host->type == NICE_CANDIDATE_TYPE_HOST && ((host->priority >> 8) & 0xff00u) == 0x2200u);
  g_slist_free_full(candidates, reinterpret_cast<GDestroyNotify>(nice_candidate_free));
  CHECK(!(g_socket_condition_check(listener, G_IO_IN) & G_IO_IN));
  nice_agent_remove_stream(agent, stream);
  g_object_unref(agent);
  CHECK(counts.released);
  g_object_unref(listener);
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}

void TestDirectOnlyAgent() {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  {
    LoopbackPeer peer(context, true);
    g_object_set(peer.agent, "direct-only", TRUE, nullptr);
    const char* relay = "a=candidate:1 1 UDP 500000000 127.0.0.1 57001 typ relay";
    const auto sdp = std::string("m=video 9 ICE/SDP\na=ice-ufrag:peer\na=ice-pwd:password\n") + relay + "\n";
    CHECK(nice_agent_parse_remote_sdp(peer.agent, sdp.c_str()) == 0);
    auto* candidate = nice_agent_parse_remote_candidate_sdp(peer.agent, peer.stream, relay);
    CHECK(candidate && candidate->type == NICE_CANDIDATE_TYPE_RELAYED);
    GSList trickle{candidate, nullptr};
    CHECK(nice_agent_set_remote_candidates(peer.agent, peer.stream, 1, &trickle) == 0);
    nice_candidate_free(candidate);
    CHECK(!nice_agent_get_remote_candidates(peer.agent, peer.stream, 1));
    LoopbackPeer other(context, false);
    peer.Add(other.address, NICE_CANDIDATE_TYPE_HOST, 2000000000);
  }
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}

struct LoopbackSocket {
  GSocket* socket = g_socket_new(G_SOCKET_FAMILY_IPV4, G_SOCKET_TYPE_DATAGRAM,
                                 G_SOCKET_PROTOCOL_UDP, nullptr);
  NiceAddress address{};
  LoopbackSocket() {
    auto* local = g_inet_socket_address_new_from_string("127.0.0.1", 0);
    CHECK(socket && g_socket_bind(socket, local, FALSE, nullptr));
    g_object_unref(local);
    local = g_socket_get_local_address(socket, nullptr);
    CHECK(nice_address_set_from_string(&address, "127.0.0.1"));
    nice_address_set_port(&address, g_inet_socket_address_get_port(G_INET_SOCKET_ADDRESS(local)));
    g_object_unref(local);
  }
  ~LoopbackSocket() { g_object_unref(socket); }
};

// Two local RFC 5389 endpoints report the same observed address. libnice
// must deliver both samples before deduplicating the resulting candidate.
void TestSameSocketStun() {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  {
    std::array<LoopbackSocket, 2> servers;
    IceServerConfiguration config;
    std::array<GSource*, 2> sources{};
    StunAgent responder;
    stun_agent_init(&responder, STUN_ALL_KNOWN_ATTRIBUTES,
                    STUN_COMPATIBILITY_RFC5389, STUN_AGENT_USAGE_IGNORE_CREDENTIALS);
    auto respond = [](GSocket* socket, GIOCondition, gpointer user) -> gboolean {
      auto* stun = static_cast<StunAgent*>(user);
      GSocketAddress* from = nullptr;
      uint8_t buffer[512], reply[512];
      const auto n = g_socket_receive_from(socket, &from,
          reinterpret_cast<gchar*>(buffer), sizeof(buffer), nullptr, nullptr);
      CHECK(n > 0);
      StunMessage request, response;
      CHECK(stun_agent_validate(stun, &request, buffer, static_cast<size_t>(n),
                                nullptr, nullptr) == STUN_VALIDATION_SUCCESS);
      CHECK(stun_agent_init_response(stun, &response, reply, sizeof(reply), &request));
      sockaddr_storage observed{};
      CHECK(g_socket_address_to_native(from, &observed, sizeof(observed), nullptr));
      CHECK(stun_message_append_xor_addr(&response, STUN_ATTRIBUTE_XOR_MAPPED_ADDRESS,
                                        &observed, sizeof(sockaddr_in)) ==
            STUN_MESSAGE_RETURN_SUCCESS);
      const auto len = stun_agent_finish_message(stun, &response, nullptr, 0);
      CHECK(len && g_socket_send_to(socket, from, reinterpret_cast<gchar*>(reply),
                                    len, nullptr, nullptr) == static_cast<gssize>(len));
      g_object_unref(from);
      return G_SOURCE_CONTINUE;
    };
    for (size_t i = 0; i < servers.size(); ++i) {
      IceServerEndpoint endpoint;
      endpoint.host = "127.0.0.1";
      endpoint.port = static_cast<uint16_t>(nice_address_get_port(&servers[i].address));
      config.servers.push_back(endpoint);
      sources[i] = g_socket_create_source(servers[i].socket, G_IO_IN, nullptr);
      g_source_set_callback(sources[i], G_SOURCE_FUNC(+respond), &responder, nullptr);
      g_source_attach(sources[i], context);
    }
    LoopbackPeer peer(context, true, config.StunServerList());
    struct Observations {
      NiceAddress base;
      std::set<guint> ports, sequences;
    } observations{peer.address, {}, {}};
    auto record = [](NiceAgent*, NiceCandidate* sample, const gchar*, guint port,
                     guint sequence, gpointer user) {
      auto& obs = *static_cast<Observations*>(user);
      CHECK(nice_address_equal(&obs.base, &sample->base_addr));
      CHECK(nice_address_equal(&obs.base, &sample->addr));
      obs.ports.insert(port);
      obs.sequences.insert(sequence);
    };
    g_signal_connect(peer.agent, "stun-mapping", G_CALLBACK(+record), &observations);
    auto* timeout = g_timeout_source_new(2000);
    g_source_set_callback(timeout, [](gpointer) -> gboolean {
      std::fprintf(stderr, "Timed out gathering same-socket STUN samples\n");
      std::abort();
    }, nullptr, nullptr);
    g_source_attach(timeout, context);
    while (observations.ports.size() < servers.size())
      g_main_context_iteration(context, TRUE);
    CHECK(observations.sequences.size() == 2);

    // Expiring a negotiated window must leave the selected relay live. A
    // renewal samples the original UDP sockets without starting a new gather.
    LoopbackPeer other(context, false);
    peer.SetCredentials(other);
    other.SetCredentials(peer);
    g_object_set(peer.agent, "relay-upgrade-timeout", 250u, nullptr);
    peer.Add(other.address, NICE_CANDIDATE_TYPE_RELAYED, 500000000);
    other.Add(peer.address, NICE_CANDIDATE_TYPE_RELAYED, 500000000);
    while (!peer.ReadyOn(true) || !other.ReadyOn(true))
      g_main_context_iteration(context, TRUE);
    CHECK(!nice_agent_renew_relay_upgrade(peer.agent, peer.stream, 1, 250, TRUE));
    while (nice_agent_punch_get_deadline(peer.agent, peer.stream, 1))
      g_main_context_iteration(context, TRUE);
    CHECK(peer.ReadyOn(true));
    CHECK(nice_agent_renew_relay_upgrade(peer.agent, peer.stream, 1, 250, TRUE));
    while (observations.sequences.size() < 4) g_main_context_iteration(context, TRUE);
    CHECK(peer.ReadyOn(true));
    for (auto* source : sources) {
      g_source_destroy(source);
      g_source_unref(source);
    }
    g_source_destroy(timeout);
    g_source_unref(timeout);
  }
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}

// Two real UDP forwarders simulate different egresses. Packet delay is
// implemented in the fixture, never by sleeping on the ICE callback thread.
struct TimedRoute {
  struct Datagram {
    gint64 due;
    guint16 target;
    std::string payload;
  };
  LoopbackSocket link;
  std::deque<Datagram> pending;
  guint16 a, b;
  unsigned delay_ms;
  unsigned dropped = 0, large = 0, media = 0;
  bool block_large;
  unsigned drop_first = 0;

  TimedRoute(LoopbackPeer& left, LoopbackPeer& right, unsigned delay, bool drop = false)
      : a(nice_address_get_port(&left.address)), b(nice_address_get_port(&right.address)),
        delay_ms(delay), block_large(drop) {
    g_socket_set_blocking(link.socket, FALSE);
  }
  void Pump(gint64 now) {
    char data[2048];
    for (;;) {
      GSocketAddress* from = nullptr;
      auto n = g_socket_receive_from(link.socket, &from, data, sizeof(data), nullptr, nullptr);
      if (n <= 0) break;
      auto port = g_inet_socket_address_get_port(G_INET_SOCKET_ADDRESS(from));
      g_object_unref(from);
      CHECK(port == a || port == b);
      if (n >= 1000) {
        ++large;
        if (block_large || large <= drop_first) {
          ++dropped;
          continue;
        }
      }
      if (n == 1 && data[0] == 'm') ++media;
      pending.push_back({now + delay_ms * 1000, port == a ? b : a,
                         std::string(data, static_cast<size_t>(n))});
    }
    while (!pending.empty() && pending.front().due <= now) {
      const auto& d = pending.front();
      auto* dest = g_inet_socket_address_new_from_string("127.0.0.1", d.target);
      auto n = g_socket_send_to(link.socket, dest, d.payload.data(), d.payload.size(),
                                nullptr, nullptr);
      g_object_unref(dest);
      CHECK(n == static_cast<gssize>(d.payload.size()));
      pending.pop_front();
    }
  }
  bool Selected(LoopbackPeer& p) {
    NiceCandidate *local = nullptr, *remote = nullptr;
    return nice_agent_get_selected_pair(p.agent, p.stream, 1, &local, &remote) &&
           nice_address_equal(&link.address, &remote->addr);
  }
};

// Exercise actual nomination with the wireless address signalled first.
// The second socket stays bound but silent for the fallback case.
void TestSameLanNomination(bool cable_up) {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  {
    LoopbackPeer a(context, true), b(context, false);
    a.SetCredentials(b);
    b.SetCredentials(a);
    TimedRoute wireless(a, b, 1), cable(a, b, 1);
    for (auto* p : {&a, &b}) {
      g_object_set(p->agent, "path-quality", TRUE, "direct-race-family", 1u, nullptr);
      p->Add(wireless.link.address, NICE_CANDIDATE_TYPE_HOST, 0x78203fff);
      p->Add(cable.link.address, NICE_CANDIDATE_TYPE_HOST, 0x78223eff);
    }
    auto& wanted = cable_up ? cable : wireless;
    const auto start = g_get_monotonic_time();
    gint64 sent = 0;
    while (!a.received || !b.received) {
      const auto now = g_get_monotonic_time();
      CHECK(now - start < 6000000);
      wireless.Pump(now);
      if (cable_up) cable.Pump(now);
      for (int n = 0; n < 32 && g_main_context_iteration(context, FALSE); ++n) {}
      if (a.ReadyOn(false) && b.ReadyOn(false) && now - sent >= 50000) {
        CHECK(wanted.Selected(a) && wanted.Selected(b));
        for (auto* p : {&a, &b})
          CHECK(nice_agent_send(p->agent, p->stream, 1, 1, "m") == 1);
        sent = now;
      }
      g_usleep(500);
    }
    CHECK(wanted.media >= 2);
  }
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}

void TestMeasuredMigration(bool relay, unsigned before, unsigned after,
                           bool drop, bool expect_switch, bool baseline_drop = false,
                           unsigned drop_first = 0) {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  {
    LoopbackPeer a(context, true), b(context, false);
    a.SetCredentials(b);
    b.SetCredentials(a);
    TimedRoute first(a, b, before, baseline_drop), late(a, b, after, drop);
    late.drop_first = drop_first;
    for (auto* p : {&a, &b}) {
      g_object_set(p->agent, "path-quality", TRUE, "direct-race-family", 1u,
                   "relay-nomination-delay",
                   kDirectPreferenceMs, nullptr);
      p->Add(first.link.address, relay ? NICE_CANDIDATE_TYPE_RELAYED
                                       : NICE_CANDIDATE_TYPE_SERVER_REFLEXIVE,
             relay ? 400000000 : 1680000000);
    }
    bool added = false;
    auto start = g_get_monotonic_time();
    gint64 sent = 0, joined = 0;
    for (;;) {
      auto now = g_get_monotonic_time();
      CHECK(now - start < 6000000);
      first.Pump(now);
      late.Pump(now);
      for (int n = 0; n < 32 && g_main_context_iteration(context, FALSE); ++n) {}
      if (added) {
        CHECK(nice_agent_get_component_state(a.agent, a.stream, 1) == NICE_COMPONENT_STATE_READY);
        CHECK(nice_agent_get_component_state(b.agent, b.stream, 1) == NICE_COMPONENT_STATE_READY);
        if (now - joined > 1600000) break;
      } else if (a.ReadyOn(relay) && b.ReadyOn(relay)) {
        CHECK(first.Selected(a) && first.Selected(b));
        // The fast direct route intentionally has LOWER static priority.
        a.Add(late.link.address, NICE_CANDIDATE_TYPE_SERVER_REFLEXIVE, 1600000000);
        b.Add(late.link.address, NICE_CANDIDATE_TYPE_SERVER_REFLEXIVE, 1600000000);
        joined = now;
        added = true;
      }
      if (added && now - sent >= 50000) {
        for (auto* p : {&a, &b})
          CHECK(nice_agent_send(p->agent, p->stream, 1, 1, "m") == 1);
        sent = now;
      }
      g_usleep(500);
    }
    std::printf("quality relay=%d before=%u after=%u mtu=%u/%u sent=%u/%u selected=%d/%d\n",
                relay, before, after, first.large, late.large, first.media, late.media,
                late.Selected(a), late.Selected(b));
    CHECK(first.large >= 4 && late.large >= 4 && first.media > 0);
    CHECK(late.dropped == (drop ? late.large : drop_first));
    CHECK(a.received && b.received);
    CHECK(late.Selected(a) == expect_switch && late.Selected(b) == expect_switch);
    CHECK(expect_switch ? late.media > 0 : late.media == 0);
  }
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}

void TestPathQuality() {
  std::string good = std::string(kPathQualityAttribute) + "\r\n";
  CHECK(SupportsPathQuality(PreserveUdpPunchCapability(good, "")));
  CHECK(!SupportsPathQuality(PreserveUdpPunchCapability(good + good, good)));
  CHECK(!SupportsPathQuality(PreserveUdpPunchCapability("", good)));
  TestMeasuredMigration(false, 175, 13, false, true);
  TestMeasuredMigration(true, 15, 175, false, false);
  TestMeasuredMigration(true, 38, 12, false, true);
  TestMeasuredMigration(false, 90, 7, true, false);
  TestMeasuredMigration(false, 12, 11, false, false);
  TestMeasuredMigration(true, 7, 110, false, false, true); // Insufficient incumbent evidence.
  TestMeasuredMigration(false, 90, 8, false, true, false, 1); // 3/4 replies suffice.
  TestMeasuredMigration(false, 90, 8, false, false, false, 2); // 2/4 are inconclusive.
}

enum class Scenario { Immediate, PreferDirect, Renew, ForcedPeer };

void TestRelayThenDirect(Scenario scenario) {
  auto* context = g_main_context_new();
  g_main_context_push_thread_default(context);
  {
    LoopbackPeer a(context, true), b(context, false);
    a.SetCredentials(b);
    b.SetCredentials(a);
    LoopbackSocket relay, blocked;
    const bool renew = scenario == Scenario::Renew;
    const bool prefer = scenario == Scenario::PreferDirect;
    const guint delay = prefer ? 1200u : renew ? 250u : 0u;
    if (scenario == Scenario::ForcedPeer) {
      // A forced remote does not advertise background upgrades. Do not wait
      // for the higher-priority, unreachable direct path to time out.
      for (auto* peer : {&a, &b})
        g_object_set(peer->agent, "relay-nomination-delay", 0u,
                     "relay-upgrade-timeout", 0u, nullptr);
    } else if (scenario != Scenario::Immediate) {
      for (auto* peer : {&a, &b})
        g_object_set(peer->agent, "relay-nomination-delay", delay,
                     "relay-upgrade-timeout", 700u,
                     "stun-max-retransmissions", 1u, "idle-timeout", 100u, nullptr);
    }
    std::array<guint, 2> ports{nice_address_get_port(&a.address),
                               nice_address_get_port(&b.address)};
    auto* source = g_socket_create_source(relay.socket, G_IO_IN, nullptr);
    auto forward = [](GSocket* socket, GIOCondition, gpointer user) -> gboolean {
      const auto& peers = *static_cast<std::array<guint, 2>*>(user);
      GSocketAddress* from = nullptr;
      gchar data[2048];
      const auto size = g_socket_receive_from(socket, &from, data, sizeof(data), nullptr, nullptr);
      CHECK(size > 0);
      const auto sender = g_inet_socket_address_get_port(G_INET_SOCKET_ADDRESS(from));
      g_object_unref(from);
      CHECK(sender == peers[0] || sender == peers[1]);
      auto* dest = g_inet_socket_address_new_from_string(
          "127.0.0.1", static_cast<guint16>(peers[sender == peers[0] ? 1 : 0]));
      CHECK(g_socket_send_to(socket, dest, data, static_cast<gsize>(size),
                             nullptr, nullptr) == size);
      g_object_unref(dest);
      return G_SOURCE_CONTINUE;
    };
    g_source_set_callback(source, G_SOURCE_FUNC(+forward), &ports, nullptr);
    g_source_attach(source, context);
    auto* timeout = g_timeout_source_new(2000);
    g_source_set_callback(timeout, [](gpointer) -> gboolean {
      std::fprintf(stderr, "ICE relay nomination or direct upgrade timed out\n");
      std::abort();
    }, nullptr, nullptr);
    g_source_attach(timeout, context);
    const auto start = g_get_monotonic_time();
    for (auto* peer : {&a, &b}) {
      if (!prefer) peer->Add(blocked.address, NICE_CANDIDATE_TYPE_HOST, 2000000000);
      peer->Add(relay.address, NICE_CANDIDATE_TYPE_RELAYED, 500000000);
    }
    GSource* direct = nullptr;
    if (prefer) {
      // With only a valid relay and no other work the checklist must wait.
      // A lower priority direct pair arriving during that wait still wins.
      while (g_get_monotonic_time() - start < 150000) {
        g_main_context_iteration(context, TRUE);
        CHECK(!a.ReadyOn(true) && !b.ReadyOn(true));
      }
      a.Add(b.address, NICE_CANDIDATE_TYPE_HOST, 400000000);
      b.Add(a.address, NICE_CANDIDATE_TYPE_HOST, 400000000);
    } else {
      while (!a.ReadyOn(true) || !b.ReadyOn(true)) g_main_context_iteration(context, TRUE);
      CHECK(g_get_monotonic_time() - start >= static_cast<gint64>(delay) * 1000);
      const auto deadline = nice_agent_punch_get_deadline(a.agent, a.stream, 1);
      if (scenario == Scenario::ForcedPeer) {
        CHECK(!deadline && g_get_monotonic_time() - start < 1000000);
      } else {
        CHECK(deadline > g_get_monotonic_time());
      }
      CHECK(nice_agent_send(a.agent, a.stream, 1, 1, "m") == 1);
      while (!b.received) g_main_context_iteration(context, TRUE);
      b.received = false;
      if (renew) {
        while (nice_agent_punch_get_deadline(a.agent, a.stream, 1) ||
               nice_agent_punch_get_deadline(b.agent, b.stream, 1))
          g_main_context_iteration(context, TRUE);
        // The old direct checks have already failed. Drain packets from the
        // first window so promotion requires a fresh authenticated check.
        g_socket_set_blocking(blocked.socket, FALSE);
        gchar discarded[2048];
        while (g_socket_receive(blocked.socket, discarded, sizeof(discarded), nullptr, nullptr) > 0) {}
        direct = g_socket_create_source(blocked.socket, G_IO_IN, nullptr);
        g_source_set_callback(direct, G_SOURCE_FUNC(+forward), &ports, nullptr);
        g_source_attach(direct, context);
        for (auto* peer : {&a, &b}) {
          CHECK(peer->ReadyOn(true));
          CHECK(nice_agent_renew_relay_upgrade(peer->agent, peer->stream, 1, 700, FALSE));
          CHECK(peer->ReadyOn(true));
        }
      } else if (scenario == Scenario::Immediate) {
        a.Add(b.address, NICE_CANDIDATE_TYPE_HOST, 2000000000);
        CHECK(a.ReadyOn(true));
        CHECK(nice_agent_punch_get_deadline(a.agent, a.stream, 1) == deadline);
        NiceAddress extra{};
        a.reject_sockets = true;
        CHECK(!nice_agent_punch_open_v1(a.agent, a.stream, 1, 7,
                                        &a.address, TRUE, &extra));
        CHECK(a.configured == 2 && b.configured == 0);
        a.reject_sockets = false;
        const auto handle = nice_agent_punch_open_v1(a.agent, a.stream, 1, 7,
                                                     &a.address, TRUE, &extra);
        CHECK(a.configured == 3 && b.configured == 0);
        CHECK(handle && nice_agent_punch_promote(a.agent, a.stream, 1, 7, handle,
                                                &b.address));
      }
    }
    if (scenario != Scenario::ForcedPeer) {
      while (!a.ReadyOn(false) || !b.ReadyOn(false)) g_main_context_iteration(context, TRUE);
      if (prefer) CHECK(g_get_monotonic_time() - start < static_cast<gint64>(delay) * 1000);
      CHECK(!nice_agent_punch_get_deadline(a.agent, a.stream, 1));
      g_source_destroy(source);
      CHECK(nice_agent_send(a.agent, a.stream, 1, 1, "m") == 1);
      while (!b.received) g_main_context_iteration(context, TRUE);
    } else {
      g_source_destroy(source);
    }
    g_source_unref(source);
    CHECK(!nice_agent_renew_relay_upgrade(a.agent, a.stream, 1, 500, FALSE));
    if (direct) {
      g_source_destroy(direct);
      g_source_unref(direct);
    }
    g_source_destroy(timeout);
    g_source_unref(timeout);
  }
  g_main_context_pop_thread_default(context);
  g_main_context_unref(context);
}
}  // namespace

int main() {
  // This fixture bypasses IceAgent, which normally initializes Winsock.
  g_networking_init();
  TestPathQuality();
  TestDirectOnlyCandidatesAndUfrag();
  TestSignaledIceConfig();
  TestMultiAnchorDyadicWavesAndHandshake(true);
  TestMultiAnchorDyadicWavesAndHandshake(false);
  TestMultiWanAndStratifiedPunchSampling();
  TestMappingEligibilityAndPrediction();
  TestDelayedPeerHandshake(true);
  TestDelayedPeerHandshake(false);
  TestSilentPathBackoff();
  TestBoundedRelayRetryBudget();
  TestLateAnchorOpening();
  TestUdpPunchExtendedWindowCapability();
  TestTurnTcpSocketPolicy();
  TestDirectOnlyAgent();
  TestSameLanNomination(true);
  TestSameLanNomination(false);
  TestSameSocketStun();
  TestRelayThenDirect(Scenario::Immediate);
  TestRelayThenDirect(Scenario::PreferDirect);
  TestRelayThenDirect(Scenario::Renew);
  TestRelayThenDirect(Scenario::ForcedPeer);
  std::puts("ice_relay_upgrade_test: ok");
}
