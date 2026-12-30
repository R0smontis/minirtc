#include "punch_runtime.h"

#include <openssl/rand.h>

#include <algorithm>

#include "log.h"
#include "nice/interfaces.h"
#include "nice/punch.h"

namespace minirtc {
using namespace punch;
namespace {
constexpr uint32_t kAckReserve = 32;
constexpr int64_t kInterfaceCheckIntervalUs = 100000;
NiceAddress Address(const std::string& ip, uint16_t port) {
  NiceAddress a;
  nice_address_init(&a);
  if (nice_address_set_from_string(&a, ip.c_str()))
    nice_address_set_port(&a, port);
  return a;
}
std::string Ip(const NiceAddress& a) {
  char ip[NICE_ADDRESS_STRING_LEN] = {};
  nice_address_to_string(&a, ip);
  return ip;
}
std::string Nonce(const Probe& p) {
  return std::string(reinterpret_cast<const char*>(p.nonce.data()),
                     p.nonce.size());
}
const char* FamilyName(const NiceAddress& address) {
  const auto version = nice_address_ip_version(&address);
  return version == 4 ? "ipv4" : version == 6 ? "ipv6" : "unknown";
}
bool ParseStunMappedIpv4(const uint8_t* data, size_t size,
                         const std::array<uint8_t, 12>& txid,
                         std::string& out_ip, uint16_t& out_port) {
  if (!data || size < 20 || data[0] != 0x01 || data[1] != 0x01 ||
      data[4] != 0x21 || data[5] != 0x12 || data[6] != 0xa4 ||
      data[7] != 0x42 || !std::equal(txid.begin(), txid.end(), data + 8))
    return false;
  const size_t msg_len = (size_t(data[2]) << 8) | data[3];
  const size_t end = std::min(size, size_t{20} + msg_len);
  bool found_mapped = false;
  for (size_t i = 20; i + 4 <= end;) {
    const uint16_t attr = (uint16_t(data[i]) << 8) | data[i + 1];
    const uint16_t len = (uint16_t(data[i + 2]) << 8) | data[i + 3];
    if (i + 4 + len > end) break;
    const uint8_t* v = data + i + 4;
    if ((attr == 0x0020 || (attr == 0x0001 && !found_mapped)) && len >= 8 &&
        v[1] == 0x01) {
      const bool xored = attr == 0x0020;
      const uint16_t raw_port = (uint16_t(v[2]) << 8) | v[3];
      out_port = xored ? static_cast<uint16_t>(raw_port ^ 0x2112u) : raw_port;
      const uint8_t b0 = xored ? static_cast<uint8_t>(v[4] ^ 0x21u) : v[4];
      const uint8_t b1 = xored ? static_cast<uint8_t>(v[5] ^ 0x12u) : v[5];
      const uint8_t b2 = xored ? static_cast<uint8_t>(v[6] ^ 0xa4u) : v[6];
      const uint8_t b3 = xored ? static_cast<uint8_t>(v[7] ^ 0x42u) : v[7];
      out_ip = std::to_string(b0) + "." + std::to_string(b1) + "." +
               std::to_string(b2) + "." + std::to_string(b3);
      found_mapped = out_port != 0;
      if (xored && found_mapped) return true;
    }
    i += 4 + ((size_t(len) + 3u) & ~size_t{3});
  }
  return found_mapped;
}
}  // namespace
PunchRuntime::PunchRuntime(NiceAgent* a, guint stream, bool offer,
                           uint64_t epoch, const PunchConfig& config,
                           const Keys& keys, Id generation,
                           PunchMappingSnapshot snapshot, int64_t deadline,
                           uint64_t log_id, uint32_t attempt_limit,
                           bool multi_anchor, bool early_renewal,
                           PunchPathBackoff* backoff)
    : agent_(a),
      stream_(stream),
      offer_(offer),
      multi_anchor_(multi_anchor),
      backoff_(offer && multi_anchor && early_renewal ? backoff : nullptr),
      attempt_limit_(attempt_limit),
      epoch_(epoch),
      log_id_(log_id),
      local_config_(config),
      agreed_(config),
      keys_(keys),
      generation_(generation),
      snapshot_(std::move(snapshot)),
      original_deadline_(deadline) {
  base_ = Address(snapshot_.local_ip, snapshot_.local_port);
  base_interface_ = QueryBaseInterface();
  base_interface_alive_ = base_interface_ != 0;
  PunchNegotiation::Hooks hooks;
  hooks.send = [this](const Bytes& b) {
    ++control_tx_;
    const int sent =
        nice_agent_send(agent_, stream_, 1, static_cast<guint>(b.size()),
                        reinterpret_cast<const gchar*>(b.data()));
    if (sent != static_cast<int>(b.size())) ++control_tx_errors_;
  };
  hooks.remote_hello = [this](const Json& hello, int64_t now) {
    LOG_DEBUG("ICE punch session={:016x} event=peer-hello", log_id_);
    int64_t age = 0;
    for (const auto& sample : hello["samples"])
      age = std::max(age, sample["age_ms"].get<int64_t>());
    remote_sample_count_ = static_cast<uint32_t>(hello["samples"].size());
    peer_mapped_ports_.clear();
    for (const auto& sample : hello["samples"]) {
      // Only mappings on the address negotiated for this generation can
      // describe the pool. Multi-WAN observations can include another IP.
      if (sample["ip"] == hello["samples"][0]["ip"])
        peer_mapped_ports_.push_back(sample["port"].get<uint16_t>());
    }
    if (!peer_mapped_ports_.empty())
      peer_mapped_port_ = peer_mapped_ports_.front();
    remote_snapshot_deadline_ =
        now + local_config_.mapping_sample_max_age_ms - age;
  };
  hooks.plan = [this, early_renewal](const Json& local, const Json& remote) {
    auto plan = offer_ ? MakePunchPlan(local, remote, early_renewal)
                       : MakePunchPlan(remote, local, early_renewal);
    // An answerer never opens extra sockets before receiving PREPARE.
    // Re-evaluate both authenticated mappings before suppressing that step.
    if (backoff_ && plan) {
      const PunchPathBackoff::Path path{
          local["base"]["ip"], remote["base"]["ip"], (*plan)["anchor"],
          (*plan)["anchor_endpoint"]["ip"], (*plan)["peer_ip"]};
      if (!backoff_->Allow(path, g_get_monotonic_time() / 1000)) {
        LOG_INFO("ICE punch session={:016x} event=deferred reason=silent-path",
                 log_id_);
        plan.reset();
      }
    }
    return plan;
  };
  hooks.prepare = [this](const Json& p) { return Prepare(p); };
  hooks.poll_prepare = [this]() { return PrepareBatch(); };
  hooks.anchor_ports = [this]() -> std::vector<uint16_t> {
    if (!multi_anchor_ || pool_) return {};
    return anchor_wave_ports_;
  };
  hooks.peer_anchor_ports = [this](const std::vector<uint16_t>& ports) {
    if (multi_anchor_ && pool_ && !ports.empty()) anchor_wave_ports_ = ports;
  };
  hooks.start = [this](const Id& id, const Json&, int64_t t) { Start(id, t); };
  hooks.stage_changed = [this](const char* stage) {
    LOG_DEBUG("ICE punch session={:016x} event=stage stage={}", log_id_, stage);
  };
  hooks.stop = [this](const std::string& reason) { Stop(reason, false); };
  hooks.random_round = [](Id& r) {
    return RAND_bytes(r.data(), static_cast<int>(r.size())) == 1;
  };
  negotiation_ = std::make_unique<PunchNegotiation>(offer, generation, keys,
                                                    std::move(hooks));
}
PunchRuntime::~PunchRuntime() { Stop("disconnect", false); }
bool PunchRuntime::Begin(int64_t now) {
  LOG_DEBUG(
      "ICE punch session={:016x} event=begin sdp_role={} base={}:{} "
      "samples={} remaining_ms={} retry={}",
      log_id_, offer_ ? "offer" : "answer", snapshot_.local_ip,
      snapshot_.local_port, snapshot_.samples.size(), original_deadline_ - now,
      attempt_limit_ > 1);
  auto hello = PunchHello(snapshot_, local_config_, epoch_, now,
                          original_deadline_ - now, attempt_limit_ > 1,
                          multi_anchor_);
  if (!hello) {
    Stop("ineligible", false);
    return false;
  }
  return negotiation_->Begin(*hello, now, original_deadline_);
}
guint PunchRuntime::QueryBaseInterface() {
  const auto started = g_get_monotonic_time();
  const auto index = nice_interfaces_get_if_index_by_addr(&base_);
  last_interface_query_us_ = started;
  return index;
}
bool PunchRuntime::BaseAlive(bool refresh_interface) {
  const auto started = g_get_monotonic_time();
  // Windows interface lookup can take several milliseconds. Refresh it on a
  // bounded interval, and at preparation/probe boundaries. Candidate identity
  // is still checked on every call; backend opens/sends also validate the base.
  if (refresh_interface ||
      started - last_interface_query_us_ >= kInterfaceCheckIntervalUs) {
    base_interface_alive_ = QueryBaseInterface() == base_interface_;
  }
  bool found = false;
  if (base_interface_ && base_interface_alive_) {
    GSList* candidates = nice_agent_get_local_candidates(agent_, stream_, 1);
    for (auto* i = candidates; i; i = i->next) {
      const auto* c = static_cast<NiceCandidate*>(i->data);
      if (c->type == NICE_CANDIDATE_TYPE_HOST &&
          c->transport == NICE_CANDIDATE_TRANSPORT_UDP &&
          nice_address_equal(&c->addr, &base_) &&
          c->foundation == snapshot_.foundation)
        found = true;
    }
    g_slist_free_full(candidates,
                      reinterpret_cast<GDestroyNotify>(nice_candidate_free));
  }
  return found;
}
bool PunchRuntime::Prepare(const Json& p) {
  const auto now = g_get_monotonic_time() / 1000;
  const bool observation_valid =
      ClassifyPunchMapping(snapshot_, epoch_, now,
                           local_config_.mapping_sample_max_age_ms) !=
      PunchMapping::Unknown;
  const auto reject = [this](const char* reason) {
    LOG_DEBUG("ICE punch session={:016x} event=prepare-failed reason={}",
             log_id_, reason);
    return false;
  };
  if (stopped_ || prepare_socket_count_ || !endpoints_.empty())
    return reject("already-prepared");
  if (!BaseAlive(true)) return reject("base-unavailable");
  if (!observation_valid) return reject("local-mapping-unusable");
  if (now >= remote_snapshot_deadline_) return reject("peer-mapping-expired");
  pool_ = (p["anchor"] == "offer") != offer_;
  anchor_ = Address(p["anchor_endpoint"]["ip"], p["anchor_endpoint"]["port"]);
  peer_ip_ = pool_ ? Ip(anchor_) : p["peer_ip"].get<std::string>();
  round_ = negotiation_->round();
  const auto& b = p["budget"];
  agreed_.pool_size = b["pool_size"];
  agreed_.target_port_count = b["target_port_count"];
  agreed_.probe_pps = b["probe_pps"];
  agreed_.burst_packets = b["burst_packets"];
  agreed_.pool_probe_rounds = b["pool_probe_rounds"];
  agreed_.round_duration_ms = p["duration_ms"];
  agreed_.ice_finish_reserve_ms = b["ice_finish_reserve_ms"];
  agreed_.probe_packet_budget = b["probe_packet_budget"];
  agreed_.control_packet_budget = b["control_packet_budget"];
  agreed_.promoted_endpoint_limit = b["promoted_endpoint_limit"];
  if (!agreed_.Validate() ||
      !MakePunchDeadlines(now, original_deadline_, agreed_.round_duration_ms,
                          agreed_.ice_finish_reserve_ms)
           .probe)
    return reject("budget-or-window");
  // Multi-WAN routers can choose a different public IP for each new socket.
  // Sample spare sockets locally; advertise at most the agreed eight waves,
  // exclusively for the peer-authorized IP. Never expand the probe budget.
  prepare_socket_count_ = pool_ ? agreed_.sockets()
                                : (multi_anchor_ ? 3 * kMultiAnchorWaves : 1u);
  anchor_wave_ports_.clear();
  anchor_stun_txids_.clear();
  anchor_stun_sent_ms_ = 0;
  anchor_stun_retried_ = false;
  NiceCandidate *local = nullptr, *remote = nullptr;
  const NiceAddress* selected_base = nullptr;
  if (nice_agent_get_selected_pair(agent_, stream_, 1, &local, &remote) && local)
    selected_base = nice_address_is_valid(&local->base_addr) ? &local->base_addr
                                                            : &local->addr;
  const auto& sample = snapshot_.samples.front();
  // The authenticated plan is valid only for one stable and one dependent NAT.
  LOG_INFO(
      "ICE punch session={:016x} event=plan role={} local_mapping={} "
      "peer_mapping={} local_base={}:{} interface_index={} selected_base={}:{} "
      "selected_family={} mapped={}:{} local_samples={} peer_mapped={}:{} "
      "peer_samples={} anchor={}:{} family={} sockets={} targets={}",
      log_id_, pool_ ? "pool" : "anchor",
      pool_ ? "destination-dependent" : "stable",
      pool_ ? "stable" : "destination-dependent", snapshot_.local_ip,
      snapshot_.local_port, base_interface_,
      selected_base ? Ip(*selected_base) : "none",
      selected_base ? nice_address_get_port(selected_base) : 0,
      selected_base ? FamilyName(*selected_base) : "none", sample.mapped_ip,
      sample.mapped_port, snapshot_.samples.size(), peer_ip_, peer_mapped_port_,
      remote_sample_count_, Ip(anchor_), nice_address_get_port(&anchor_),
      FamilyName(anchor_), prepare_socket_count_,
      pool_ ? 1u : std::min(agreed_.target_port_count,
                            PunchProbeBudget::ProbeLimit(agreed_, kAckReserve)));
  return true;
}
bool PunchRuntime::PeerCandidateAvailable() {
  // HELLO and PREPARE can beat trickle signaling over the working relay.
  // Only an actual ICE candidate may authorize the peer IP/anchor endpoint.
  bool known = false;
  peer_udp_candidates_ = peer_host_candidates_ = 0;
  peer_srflx_candidates_ = peer_predicted_candidates_ = 0;
  GSList* remote = nice_agent_get_remote_candidates(agent_, stream_, 1);
  for (auto* i = remote; i; i = i->next) {
    const auto* c = static_cast<NiceCandidate*>(i->data);
    if (c->type == NICE_CANDIDATE_TYPE_RELAYED ||
        c->transport != NICE_CANDIDATE_TRANSPORT_UDP || Ip(c->addr) != peer_ip_)
      continue;
    ++peer_udp_candidates_;
    if (c->type == NICE_CANDIDATE_TYPE_HOST) ++peer_host_candidates_;
    if (c->type == NICE_CANDIDATE_TYPE_SERVER_REFLEXIVE)
      ++peer_srflx_candidates_;
    const bool predicted = g_str_has_prefix(c->foundation, "px-");
    if (predicted) ++peer_predicted_candidates_;
    // A prediction is neither an observed mapping nor an authorization.
    // The regular ICE check used a different local socket, so a predicted
    // pair does not rule out this port on a fresh anchor.
    const auto port = static_cast<uint16_t>(nice_address_get_port(&c->addr));
    if (!predicted || !multi_anchor_) excluded_ports_.insert(port);
    if (predicted) continue;
    if (!pool_ || nice_address_equal(&c->addr, &anchor_)) known = true;
    if (multi_anchor_ && !pool_ &&
        c->type == NICE_CANDIDATE_TYPE_SERVER_REFLEXIVE &&
        peer_mapped_ports_.size() < 8 &&
        std::find(peer_mapped_ports_.begin(), peer_mapped_ports_.end(), port) ==
            peer_mapped_ports_.end())
      peer_mapped_ports_.push_back(port);
  }
  g_slist_free_full(remote,
                    reinterpret_cast<GDestroyNotify>(nice_candidate_free));
  return known;
}
PunchNegotiation::Preparation PunchRuntime::PrepareBatch() {
  using Result = PunchNegotiation::Preparation;
  // A socket open cannot be preempted. Yield after at most 8 ms or 32 opens
  // so the 128-socket pool allocates in ~4 ticks (~35 ms) while keeping media
  // I/O responsive between batches.
  constexpr int64_t kBatchBudgetUs = 8000;
  constexpr uint32_t kBatchSocketLimit = 32;
  const int64_t started = g_get_monotonic_time();
  const int64_t now = started / 1000;
  const bool observation_valid =
      ClassifyPunchMapping(snapshot_, epoch_, now,
                           local_config_.mapping_sample_max_age_ms) !=
      PunchMapping::Unknown;
  if (stopped_) return Result::Failed;
  if (now >= original_deadline_ || now >= remote_snapshot_deadline_ ||
      !observation_valid) {
    LOG_DEBUG(
        "ICE punch session={:016x} event=prepare-failed reason=expired "
        "window_ms={} peer_mapping_ms={} local_mapping_valid={}",
        log_id_, original_deadline_ - now, remote_snapshot_deadline_ - now,
        observation_valid);
    return Result::Failed;
  }
  // Only polled by Tick(), which has already validated the base for this
  // dispatch. Repeating it here doubles the interface/candidate query work.
  if (nice_agent_get_component_state(agent_, stream_, 1) ==
      NICE_COMPONENT_STATE_CONNECTED)
    return Result::Pending;  // A normal recheck cannot authorize new sockets.
  if (!lease_) {
    if (now < next_candidate_check_ms_) return Result::Pending;
    if (!PeerCandidateAvailable()) {
      if (!next_candidate_check_ms_)
        LOG_INFO(
            "ICE punch session={:016x} event=waiting-peer-candidate role={} "
            "peer_ip={} anchor={}:{} udp={} host={} srflx={} predicted={}",
            log_id_, pool_ ? "pool" : "anchor", peer_ip_, Ip(anchor_),
            nice_address_get_port(&anchor_), peer_udp_candidates_,
            peer_host_candidates_, peer_srflx_candidates_,
            peer_predicted_candidates_);
      next_candidate_check_ms_ = now + 50;
      return Result::Pending;
    }
    LOG_INFO(
        "ICE punch session={:016x} event=peer-candidates role={} peer_ip={} "
        "anchor={}:{} udp={} host={} srflx={} predicted={}",
        log_id_, pool_ ? "pool" : "anchor", peer_ip_, Ip(anchor_),
        nice_address_get_port(&anchor_), peer_udp_candidates_,
        peer_host_candidates_, peer_srflx_candidates_,
        peer_predicted_candidates_);
    lease_ = std::make_unique<PunchRoundLease>(PunchProcessBudget::Shared());
    if (!lease_->id()) return Result::Failed;
    if (!pool_ && !multi_anchor_) {
      // Prioritize peer STUN stride/neighborhood ports, then a shuffled
      // stratified comb covering all CGNAT blocks, then random fill.
      const auto count = std::min(agreed_.target_port_count,
                                  PunchProbeBudget::ProbeLimit(agreed_, kAckReserve));
      ports_ = SamplePunchPortsWithHints(count, excluded_ports_,
                                         peer_mapped_ports_, SecurePunchRandom);

      if (ports_.size() != count) return Result::Failed;
      excluded_ports_.insert(ports_.begin(), ports_.end());
    }
    LOG_DEBUG(
        "ICE punch session={:016x} event=prepare role={} anchor={}:{} "
        "socket_target={} sampled_ports={}",
        log_id_, pool_ ? "pool" : "anchor", Ip(anchor_),
        nice_address_get_port(&anchor_), prepare_socket_count_, ports_.size());
  }
  const gboolean open_extra = (pool_ || multi_anchor_) ? TRUE : FALSE;
  uint32_t opened = 0;
  while (endpoints_.size() < prepare_socket_count_ &&
         opened < kBatchSocketLimit) {
    Endpoint e{};
    e.id = nice_agent_punch_open_v1(agent_, stream_, 1, epoch_, &base_,
                                    open_extra, &e.bound);
    if (!e.id) {
      if (!pool_ && multi_anchor_ && endpoints_.size() >= kMultiAnchorWaves) {
        prepare_socket_count_ = static_cast<uint32_t>(endpoints_.size());
        break;
      }
      LOG_DEBUG(
          "ICE punch session={:016x} event=prepare-failed reason=socket-open "
          "opened={} target={}",
          log_id_, endpoints_.size(), prepare_socket_count_);
      return Result::Failed;
    }
    // Stop closes partial allocations before READY.
    endpoints_.push_back(e);
    ++opened;
    const int64_t finished = g_get_monotonic_time();
    if (finished - started >= kBatchBudgetUs) break;
  }
  const int64_t finished = g_get_monotonic_time();
  if (finished / 1000 >= original_deadline_ ||
      finished / 1000 >= remote_snapshot_deadline_) {
    return Result::Failed;
  }
  if (endpoints_.size() < prepare_socket_count_) return Result::Pending;
  if (multi_anchor_ && !pool_) {
    if (!anchor_stun_sent_ms_) {
      anchor_wave_ports_.assign(endpoints_.size(), 0);
      anchor_stun_txids_.resize(endpoints_.size());
      SendAnchorStunRequests(finished / 1000, false);
      return Result::Pending;
    }
    size_t mapped = 0;
    for (uint16_t p : anchor_wave_ports_)
      if (p) ++mapped;
    const int64_t elapsed = finished / 1000 - anchor_stun_sent_ms_;
    if (mapped < kMultiAnchorWaves && !anchor_stun_retried_ && elapsed >= 150) {
      SendAnchorStunRequests(finished / 1000, true);
      anchor_stun_retried_ = true;
    }
    if (mapped < kMultiAnchorWaves && elapsed < 450) return Result::Pending;
    if (!mapped) {
      LOG_INFO(
          "ICE punch session={:016x} event=prepare-failed "
          "reason=multi-anchor-stun-timeout",
          log_id_);
      return Result::Failed;
    }
    // Retain only wave anchor sockets whose mapped IP matched anchor_ip.
    std::vector<Endpoint> valid_endpoints;
    std::vector<uint16_t> valid_ports;
    for (size_t i = 0; i < endpoints_.size(); ++i) {
      if (anchor_wave_ports_[i]) {
        valid_endpoints.push_back(endpoints_[i]);
        valid_ports.push_back(anchor_wave_ports_[i]);
        if (valid_ports.size() == kMultiAnchorWaves) break;
      }
    }
    endpoints_ = std::move(valid_endpoints);
    anchor_wave_ports_ = std::move(valid_ports);
    LOG_INFO(
        "ICE punch session={:016x} event=multi-anchor-ready waves={} ms={}",
        log_id_, anchor_wave_ports_.size(), elapsed);
  }
  return Result::Ready;
}
void PunchRuntime::SendAnchorStunRequests(int64_t now_ms, bool retry) {
  if (snapshot_.samples.empty()) return;
  const auto& target_sample =
      (retry && snapshot_.samples.size() > 1) ? snapshot_.samples[1]
                                              : snapshot_.samples[0];
  const NiceAddress stun_addr =
      Address(target_sample.server_ip, target_sample.server_port);
  for (size_t i = 0; i < endpoints_.size(); ++i) {
    if (anchor_wave_ports_[i]) continue;
    uint8_t req[20] = {0x00, 0x01, 0x00, 0x00, 0x21, 0x12, 0xa4, 0x42};
    if (!retry && RAND_bytes(anchor_stun_txids_[i].data(),
                   static_cast<int>(anchor_stun_txids_[i].size())) != 1)
      continue;
    std::copy_n(anchor_stun_txids_[i].begin(), 12, req + 8);
    nice_agent_punch_send(agent_, stream_, 1, epoch_, endpoints_[i].id,
                          &stun_addr, req, sizeof(req));
  }
  if (!retry) anchor_stun_sent_ms_ = now_ms;
}
bool PunchRuntime::HandleAnchorStunResponse(uint64_t handle,
                                            const uint8_t* bytes, size_t size) {
  for (size_t i = 0; i < endpoints_.size() && i < anchor_stun_txids_.size();
       ++i) {
    if (endpoints_[i].id != handle || anchor_wave_ports_[i]) continue;
    std::string mapped_ip;
    uint16_t mapped_port = 0;
    if (ParseStunMappedIpv4(bytes, size, anchor_stun_txids_[i], mapped_ip,
                            mapped_port) &&
        mapped_ip == Ip(anchor_) && mapped_port) {
      anchor_wave_ports_[i] = mapped_port;
      return true;
    }
  }
  return false;
}
bool PunchRuntime::BuildMultiAnchorWavePorts() {
  wave_ports_.clear();
  uint32_t base_phase = 0;
  if (!SecurePunchRandom(base_phase)) return false;
  for (size_t w = 0; w < endpoints_.size(); ++w) {
    auto list = SampleMultiAnchorWavePorts(
        static_cast<uint32_t>(w), kMultiAnchorProbesPerWave, base_phase,
        excluded_ports_, peer_mapped_ports_, SecurePunchRandom);
    if (list.size() != kMultiAnchorProbesPerWave) return false;
    excluded_ports_.insert(list.begin(), list.end());
    wave_ports_.push_back(std::move(list));
  }
  return !wave_ports_.empty();
}
void PunchRuntime::Start(const Id& round, int64_t now) {
  if (stopped_ || budget_) return;
  const bool observation_valid =
      ClassifyPunchMapping(snapshot_, epoch_, now,
                           local_config_.mapping_sample_max_age_ms) !=
      PunchMapping::Unknown;
  if (!observation_valid || now >= remote_snapshot_deadline_ ||
      !BaseAlive(true)) {
    Stop("ineligible");
    return;
  }
  round_ = round;
  deadlines_ =
      MakePunchDeadlines(now, original_deadline_, agreed_.round_duration_ms,
                         agreed_.ice_finish_reserve_ms);
  if (!deadlines_.probe) {
    Stop("timeout");
    return;
  }
  attempt_ = 1;
  budget_ = std::make_unique<PunchProbeBudget>(agreed_, now, attempt_limit_,
                                               kAckReserve);
  if (multi_anchor_) {
    if (pool_ && anchor_wave_ports_.empty()) {
      anchor_wave_ports_.push_back(nice_address_get_port(&anchor_));
    }
    if (!pool_ && !BuildMultiAnchorWavePorts()) {
      Stop("resources");
      return;
    }
    wave_cycle_start_ms_ = now;
    active_wave_ = 0;
    wave_probe_index_ = 0;
    wave_pool_sweeps_ = 0;
    LOG_INFO(
        "ICE punch session={:016x} event=multi-anchor-start role={} waves={} "
        "wave_ms={} pps={}",
        log_id_, pool_ ? "pool" : "anchor", anchor_wave_ports_.size(),
        kMultiAnchorWaveDurationMs, agreed_.probe_pps);
  } else {
    schedule_ = std::make_unique<PunchRoundRobin>(
        agreed_, pool_, pool_ ? endpoints_.size() : ports_.size(), now,
        deadlines_.probe);
  }
}
void PunchRuntime::Drain() {
  if (draining_ || stopped_) return;
  draining_ = true;
  // Stop new PROBEs only. Keep sockets, pending nonces and the rate-limited
  // ACK sender alive until finish, including replies to the final burst.
  schedule_.reset();
}
bool PunchRuntime::StartRetry(int64_t now) {
  if (attempt_ >= attempt_limit_) return false;
  // No new HELLO, endpoints or authentication scope: reuse the live sockets
  // authorized at START. Never allocate from an expired mapping observation.
  // Both peers opted into this mode in SDP and authenticated matching HELLOs.
  if (original_deadline_ - now < agreed_.ice_finish_reserve_ms + 1000) {
    return false;
  }
  if (!BaseAlive(true)) {
    Stop("interface-change");
    return false;
  }
  const auto deadlines =
      MakePunchDeadlines(now, original_deadline_, agreed_.round_duration_ms,
                         agreed_.ice_finish_reserve_ms);
  if (!deadlines.probe) return false;
  if (multi_anchor_) {
    if (!pool_ && !BuildMultiAnchorWavePorts()) return false;
  } else if (!pool_) {
    const auto count =
        std::min(agreed_.target_port_count, budget_->probe_limit());
    auto ports = SamplePunchPorts(count, excluded_ports_, SecurePunchRandom);
    if (ports.size() != count) {
      return false;
    }
    ports_ = std::move(ports);
    excluded_ports_.insert(ports_.begin(), ports_.end());
  }
  if (!budget_->NextAttempt()) return false;
  LOG_INFO(
      "ICE punch session={:016x} event=retry finished_attempt={} "
      "probes_tx={} probes_rx={} acks_tx={} acks_matched={} promoted={}",
      log_id_, attempt_, probes_tx_, probes_rx_, acks_tx_, acks_matched_,
      promoted_);
  ++attempt_;
  deadlines_ = deadlines;
  draining_ = false;
  if (multi_anchor_) {
    wave_cycle_start_ms_ = now;
    active_wave_ = 0;
    wave_probe_index_ = 0;
    wave_pool_sweeps_ = 0;
  } else {
    // Late replies remain usable across attempts in the same authenticated round.
    schedule_ = std::make_unique<PunchRoundRobin>(
        agreed_, pool_, pool_ ? endpoints_.size() : ports_.size(), now,
        deadlines_.probe);
  }
  return true;
}
void PunchRuntime::Stop(const std::string& reason, bool notify) {
  if (stopped_) return;
  stopped_ = true;
  if (negotiation_) negotiation_->Stop(reason, notify);
  if (backoff_ && attempt_) {
    // Some multi-WAN samples return fewer than eight usable mappings. A
    // substantial round counts, but a setup failure or a tiny one does not.
    const bool silent = reason == "timeout" && draining_ &&
        probes_tx_ >= kMultiAnchorWaves * kMultiAnchorProbesPerWave / 2 &&
        !probes_rx_ && !acks_matched_ && !send_errors_ && !control_tx_errors_;
    backoff_->Complete(silent, g_get_monotonic_time() / 1000);
  }
  LOG_INFO(
      "ICE punch session={:016x} event=stop reason={} attempt={} sockets={} "
      "control_tx_attempts={} control_tx_errors={} control_rx={} direct_rx={} "
      "probes_tx={} probes_rx={} acks_tx={} acks_matched={} "
      "direct_tx_errors={} send_negative_errors={} send_short_errors={} "
      "promoted={} promotion_failures={} retry_limit={}",
      log_id_, reason, attempt_, endpoints_.size(), control_tx_,
      control_tx_errors_, control_rx_, direct_rx_, probes_tx_, probes_rx_,
      acks_tx_, acks_matched_, send_errors_, negative_send_errors_,
      short_send_errors_, promoted_, promotion_failures_, attempt_limit_);
  nice_agent_punch_stop(agent_, stream_, 1, epoch_, TRUE);
  if (lease_) lease_->Reset();
  acks_.clear();
  ack_cache_.clear();
  outstanding_.clear();
  schedule_.reset();
  keys_.Clear();
}
bool PunchRuntime::DirectSelected() {
  NiceCandidate *local = nullptr, *remote = nullptr;
  if (!nice_agent_get_selected_pair(agent_, stream_, 1, &local, &remote) ||
      !local || !remote || local->type == NICE_CANDIDATE_TYPE_RELAYED ||
      remote->type == NICE_CANDIDATE_TYPE_RELAYED)
    return false;
  Stop("direct_selected", false);
  return true;
}
bool PunchRuntime::Tick(int64_t now) {
  if (stopped_) return false;
  if (DirectSelected()) return false;
  if (now >= original_deadline_) {
    Stop("timeout");
    return false;
  }
  if (!BaseAlive()) {
    Stop("interface-change");
    return false;
  }
  negotiation_->Tick(now);
  if (stopped_) return false;
  if (!budget_) return true;
  if (now >= deadlines_.finish) {
    if (!StartRetry(now)) {
      Stop("timeout");
      return false;
    }
  }
  if (multi_anchor_ && !draining_) {
    const size_t wave_count = anchor_wave_ports_.size();
    const size_t target_wave =
        wave_count && now >= wave_cycle_start_ms_
            ? static_cast<size_t>((now - wave_cycle_start_ms_) /
                                  kMultiAnchorWaveDurationMs)
            : wave_count;
    if (now >= deadlines_.probe || budget_->exhausted() ||
        target_wave >= wave_count) {
      Drain();
    } else if (target_wave != active_wave_) {
      active_wave_ = target_wave;
      wave_probe_index_ = 0;
      wave_pool_sweeps_ = 0;
    }
  } else if (!multi_anchor_ && !draining_ &&
             (now >= deadlines_.probe || budget_->exhausted() ||
              schedule_->done())) {
    Drain();
  }
  // At most one bounded burst per event-loop dispatch, ACKs before new probes.
  for (uint32_t i = 0; i < agreed_.burst_packets; ++i) {
    if (!acks_.empty()) {
      auto& ack = acks_.front();
      if (!Emit(ack.handle, ack.to, ack.bytes, now, true)) break;
      if (pool_ || multi_anchor_) Promote(ack.handle, &ack.to);
      acks_.pop_front();
      continue;
    }
    if (draining_) break;
    Endpoint* endpoint_ptr = nullptr;
    NiceAddress to{};
    if (multi_anchor_) {
      if (active_wave_ >= anchor_wave_ports_.size()) break;
      if (!pool_) {
        if (active_wave_ >= endpoints_.size() ||
            active_wave_ >= wave_ports_.size() ||
            wave_probe_index_ >= wave_ports_[active_wave_].size())
          break;
        endpoint_ptr = &endpoints_[active_wave_];
        if (endpoint_ptr->promoted) {
          wave_probe_index_ = wave_ports_[active_wave_].size();
          continue;
        }
        to = Address(peer_ip_, wave_ports_[active_wave_][wave_probe_index_]);
      } else {
        if (endpoints_.empty() || wave_pool_sweeps_ >= 2) break;
        const int64_t wave_start =
            wave_cycle_start_ms_ +
            static_cast<int64_t>(active_wave_) * kMultiAnchorWaveDurationMs;
        if (wave_pool_sweeps_ == 1 && now < wave_start + 160) break;
        endpoint_ptr = &endpoints_[wave_probe_index_];
        if (endpoint_ptr->promoted) {
          if (++wave_probe_index_ >= endpoints_.size()) {
            wave_probe_index_ = 0;
            ++wave_pool_sweeps_;
          }
          continue;
        }
        to = Address(Ip(anchor_), anchor_wave_ports_[active_wave_]);
      }
    } else {
      const auto next = schedule_->Peek(now);
      if (!next) break;
      endpoint_ptr = &endpoints_[pool_ ? *next : 0];
      if (endpoint_ptr->promoted) {
        schedule_->Commit(now);
        continue;
      }
      to = pool_ ? anchor_ : Address(peer_ip_, ports_[*next]);
    }
    Probe probe;
    probe.socket = endpoint_ptr->id;
    if (RAND_bytes(probe.nonce.data(), static_cast<int>(probe.nonce.size())) !=
            1 ||
        !sequence_) {
      Stop("resources");
      break;
    }
    auto bytes = Encode(
        {Kind::Probe, generation_, round_, sequence_, ProbePayload(probe)},
        offer_ ? keys_.offer_probe : keys_.answer_probe);
    if (!Emit(endpoint_ptr->id, to, bytes, now, false)) break;
    ++sequence_;
    outstanding_.emplace(Nonce(probe), Outstanding{endpoint_ptr->id, to});
    if (multi_anchor_) {
      ++wave_probe_index_;
      if (pool_ && wave_probe_index_ >= endpoints_.size()) {
        wave_probe_index_ = 0;
        ++wave_pool_sweeps_;
      }
    } else {
      schedule_->Commit(now);
    }
  }
  return !stopped_;
}
bool PunchRuntime::Emit(uint64_t handle, const NiceAddress& to,
                        const Bytes& bytes, int64_t now, bool ack) {
  if (stopped_ || !lease_ || !lease_->id() || !budget_ || bytes.empty() ||
      now >= deadlines_.finish ||
      (!ack && (draining_ || now >= deadlines_.probe)))
    return false;
  // Check local availability before process arbitration; deferred scheduling
  // is not a send attempt. Both token debits happen on this owning context.
  if (!budget_->Ready(now, ack)) return false;
  if (!PunchProcessBudget::Shared().Take(lease_->id(), ack, now)) return false;
  if (!budget_->Take(now, ack)) return false;
  const int sent = nice_agent_punch_send(agent_, stream_, 1, epoch_, handle,
                                         &to, bytes.data(), bytes.size());
  if (sent != static_cast<int>(bytes.size())) {
    ++send_errors_;
    if (sent < 0)
      ++negative_send_errors_;
    else
      ++short_send_errors_;
  } else if (ack) {
    ++acks_tx_;
  } else {
    ++probes_tx_;
  }
  return true;  // Attempt committed even if the kernel rejects the send.
}
bool PunchRuntime::Promote(uint64_t id, const NiceAddress* remote_override) {
  if ((!pool_ && !multi_anchor_) || stopped_) return false;
  auto it = std::find_if(endpoints_.begin(), endpoints_.end(),
                         [&](const Endpoint& e) { return e.id == id; });
  if (it == endpoints_.end() || it->promoted ||
      promoted_ >= agreed_.promoted_endpoint_limit)
    return false;
  const NiceAddress& remote = remote_override ? *remote_override : anchor_;
  if (!nice_agent_punch_promote(agent_, stream_, 1, epoch_, id, &remote)) {
    if (++promotion_failures_ == 1)
      LOG_DEBUG(
          "ICE punch session={:016x} event=promotion-failed local_port={} "
          "remote={}:{}",
          log_id_, nice_address_get_port(&it->bound), Ip(remote),
          nice_address_get_port(&remote));
    return false;
  }
  it->promoted = true;
  ++promoted_;
  LOG_INFO(
      "ICE punch session={:016x} event=promoted role={} local_port={} "
      "remote={}:{}",
      log_id_, pool_ ? "pool" : "anchor", nice_address_get_port(&it->bound),
      Ip(remote), nice_address_get_port(&remote));
  return true;
}
void PunchRuntime::Control(const uint8_t* data, size_t size, int64_t now) {
  if (stopped_) return;
  ++control_rx_;
  negotiation_->Receive(data, size, now);
}
void PunchRuntime::Direct(uint64_t epoch, uint64_t handle,
                          const NiceCandidate* packet, const uint8_t* bytes,
                          size_t size, int64_t now) {
  if (stopped_ || epoch != epoch_ || !packet) return;
  // Multi-anchor STUN Binding Responses arrive during PrepareBatch(), before
  // probing starts (!budget_).
  if (multi_anchor_ && !pool_ && !budget_ && size >= 20 && bytes[0] == 0x01 &&
      bytes[1] == 0x01) {
    HandleAnchorStunResponse(handle, bytes, size);
    return;
  }
  if (!budget_ || now >= deadlines_.finish) return;
  ++direct_rx_;
  auto it = std::find_if(endpoints_.begin(), endpoints_.end(),
                         [&](const Endpoint& e) { return e.id == handle; });
  if (it == endpoints_.end() ||
      !nice_address_equal(&it->bound, &packet->base_addr) ||
      Ip(packet->addr) != peer_ip_)
    return;
  if (pool_) {
    const uint16_t from_port =
        static_cast<uint16_t>(nice_address_get_port(&packet->addr));
    const bool valid_anchor =
        multi_anchor_
            ? (std::find(anchor_wave_ports_.begin(), anchor_wave_ports_.end(),
                         from_port) != anchor_wave_ports_.end())
            : nice_address_equal(&packet->addr, &anchor_);
    if (!valid_anchor) return;
  }
  auto p = Decode(bytes, size, offer_ ? keys_.answer_probe : keys_.offer_probe,
                  Domain::Probe, generation_);
  if (!p || p->round != round_) {
    return;
  }
  const auto replay =
      probe_replay_.Accept(p->sequence, Bytes(bytes, bytes + size));
  if (replay == ReplayWindow::Result::TooOld ||
      replay == ReplayWindow::Result::Conflict)
    return;
  const auto probe = *ParseProbe(p->payload);
  if (p->kind == Kind::Ack) {
    auto found = outstanding_.find(Nonce(probe));
    if (found == outstanding_.end() || found->second.handle != handle ||
        probe.socket != handle ||
        !nice_address_equal(&found->second.destination, &packet->addr))
      return;
    outstanding_.erase(found);
    ++acks_matched_;
    Promote(handle, &packet->addr);
  } else {
    if (++probes_rx_ == 1)
      LOG_INFO(
          "ICE punch session={:016x} event=first-valid-probe role={} "
          "local_port={} peer={}:{}",
          log_id_, pool_ ? "pool" : "anchor",
          nice_address_get_port(&it->bound), Ip(packet->addr),
          nice_address_get_port(&packet->addr));
    if (acks_.size() >= 12 || !sequence_) return;
    const auto cached = ack_cache_.find(p->sequence);
    if (cached != ack_cache_.end()) {
      acks_.push_back(cached->second);
      return;
    }
    auto ack = Encode({Kind::Ack, generation_, round_, sequence_++, p->payload},
                      offer_ ? keys_.offer_probe : keys_.answer_probe);
    Ack response{handle, packet->addr, std::move(ack)};
    if (ack_cache_.size() == 256) ack_cache_.erase(ack_cache_.begin());
    ack_cache_.emplace(p->sequence, response);
    acks_.push_back(response);
    // Queue a second redundant ACK in multi-anchor mode to defeat single-packet
    // UDP loss on the winning pinhole while simultaneously triggering ICE check.
    if (multi_anchor_ && acks_.size() < 12) acks_.push_back(std::move(response));
  }
}

}  // namespace minirtc
