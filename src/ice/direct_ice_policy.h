/*
 * @Author: DI JUNKUN
 * @Date: 2026-10-24
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _DIRECT_ICE_POLICY_H_
#define _DIRECT_ICE_POLICY_H_

#include <charconv>
#include <cstdint>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>

#include "direct_address.h"

namespace minirtc {
enum class IcePolicy { ManagedServers, HostOnly };
struct DirectIcePolicy {
  IcePolicy mode = IcePolicy::ManagedServers;
  std::string local_address;
  std::string remote_address;
  bool enabled() const { return mode == IcePolicy::HostOnly; }
};

inline bool IsBenignDirectCandidateExtension(std::string_view key,
                                             std::string_view value) {
  if (value.empty() || value.size() > 256) return false;
  if (key == "generation" || key == "network-id" || key == "network-cost") {
    uint32_t parsed = 0;
    const auto [ptr, ec] =
        std::from_chars(value.data(), value.data() + value.size(), parsed);
    return ec == std::errc{} && ptr == value.data() + value.size();
  }
  if (key == "ufrag") {
    return value.find_first_of(" \t\r\n\0") == std::string_view::npos;
  }
  return false;
}

inline std::optional<std::string> NormalizeDirectCandidate(
    std::string candidate, const std::string& address,
    bool allow_ip_rewrite = false, bool* ip_rewritten = nullptr) {
  if (ip_rewritten) *ip_rewritten = false;
  if (candidate.empty() || candidate.size() > 2048) return std::nullopt;
  if (candidate.size() >= 2 &&
      candidate.compare(candidate.size() - 2, 2, "\r\n") == 0)
    candidate.resize(candidate.size() - 2);
  else if (!candidate.empty() &&
           (candidate.back() == '\n' || candidate.back() == '\r'))
    candidate.pop_back();
  if (candidate.find_first_of("\r\n") != std::string::npos ||
      candidate.find('\0') != std::string::npos)
    return std::nullopt;
  std::istringstream input(candidate);
  std::string foundation, transport, ip, typ, kind;
  uint64_t component = 0, priority = 0, port = 0;
  if (!(input >> foundation >> component >> transport >> priority >> ip >>
        port >> typ >> kind))
    return std::nullopt;
  if (foundation.rfind("a=", 0) == 0) foundation.erase(0, 2);
  if (foundation.rfind("candidate:", 0) != 0 || foundation.size() <= 10 ||
      foundation.size() > 42 || component != 1 ||
      (transport != "UDP" && transport != "udp") || priority > UINT32_MAX ||
      !port || port > 65535 || typ != "typ" || kind != "host")
    return std::nullopt;
  const auto candidate_address = ParseDirectAddress(ip, false);
  const auto pinned_address = ParseDirectAddress(address);
  if (!candidate_address || !pinned_address ||
      ip.find('%') != std::string::npos ||
      candidate_address->is_v4() != pinned_address->is_v4())
    return std::nullopt;
  auto expected = *pinned_address;
  if (expected.is_v6()) {
    auto v6 = expected.to_v6();
    v6.scope_id(0);
    expected = v6;
  }
  if (*candidate_address != expected) {
    // When a direct peer connects through a local TUN/VPN (common on Android)
    // or local NAT, its socket local_address differs from the authenticated
    // peer IP seen by the host. Pin the candidate to the authenticated peer IP
    // instead of leaking or probing the unpinned address; libnice's
    // direct-peer-address boundary still restricts all UDP I/O to `expected`.
    if (!allow_ip_rewrite) return std::nullopt;
    if (ip_rewritten) *ip_rewritten = true;
  }
  ip = DirectAddressString(expected);
  // Strip harmless RFC 5245/8839 informational host candidate extensions while
  // rejecting transport-changing or unknown extensions (e.g. raddr/tcptype).
  std::string ext_key, ext_value;
  while (input >> ext_key) {
    if (!(input >> ext_value) ||
        !IsBenignDirectCandidateExtension(ext_key, ext_value))
      return std::nullopt;
  }
  return foundation + " 1 UDP " + std::to_string(priority) + " " + ip + " " +
         std::to_string(port) + " typ host";
}
inline bool ValidateDirectSdp(const std::string& sdp,
                              const std::string& address,
                              std::string* ufrag = nullptr,
                              std::set<std::string>* all_candidates = nullptr,
                              bool allow_ip_rewrite = false,
                              std::string* rewritten_sdp = nullptr,
                              size_t* rewritten_candidates = nullptr,
                              std::string* rejected_line = nullptr) {
  if (rewritten_candidates) *rewritten_candidates = 0;
  if (rejected_line) rejected_line->clear();
  if (sdp.empty() || sdp.size() > 128 * 1024 ||
      sdp.find('\0') != std::string::npos)
    return false;
  std::istringstream input(sdp);
  std::string line, ice_ufrag;
  std::string out_sdp;
  if (rewritten_sdp) out_sdp.reserve(sdp.size());
  std::set<std::string> candidates =
      all_candidates ? *all_candidates : std::set<std::string>{};
  while (std::getline(input, line)) {
    const bool had_cr = !line.empty() && line.back() == '\r';
    if (had_cr) line.pop_back();
    if (line.rfind("a=candidate:", 0) == 0) {
      bool ip_rewritten = false;
      const auto candidate = NormalizeDirectCandidate(
          line, address, allow_ip_rewrite, &ip_rewritten);
      if (!candidate) {
        if (rejected_line) *rejected_line = line;
        return false;
      }
      if (ip_rewritten && rewritten_candidates) ++(*rewritten_candidates);
      candidates.insert(*candidate);
      if (candidates.size() > 128) {
        if (rejected_line) *rejected_line = line;
        return false;
      }
      if (rewritten_sdp) {
        out_sdp += "a=";
        out_sdp += *candidate;
        out_sdp += had_cr ? "\r\n" : "\n";
        continue;
      }
    }
    if (line.rfind("a=ice-ufrag:", 0) == 0) {
      const auto value = line.substr(12);
      if (value.empty() || value.size() > 256 ||
          value.find_first_of(" \t\r\n") != std::string::npos ||
          (!ice_ufrag.empty() && value != ice_ufrag)) {
        if (rejected_line) *rejected_line = line;
        return false;
      }
      ice_ufrag = value;
    }
    if (rewritten_sdp) {
      out_sdp += line;
      out_sdp += had_cr ? "\r\n" : "\n";
    }
  }
  if (all_candidates) *all_candidates = std::move(candidates);
  if (ufrag) *ufrag = ice_ufrag;
  if (rewritten_sdp && !ice_ufrag.empty()) *rewritten_sdp = std::move(out_sdp);
  return !ice_ufrag.empty();
}
}  // namespace minirtc

#endif
