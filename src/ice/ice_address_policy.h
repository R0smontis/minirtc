/*
 * @Author: Farlink Contributors
 * @Date: 2026-12-08
 */

#ifndef _ICE_ADDRESS_POLICY_H_
#define _ICE_ADDRESS_POLICY_H_

#include <array>
#include <asio/ip/address.hpp>
#include <cstdint>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "direct_route.h"

namespace minirtc {

struct IceLocalAddressSummary {
  bool has_ipv4 = false;
  bool has_global_ipv6 = false;
  std::set<std::array<uint8_t, 6>> ula_site_prefixes;
};

struct LocalAddressFilterResult {
  std::vector<std::string> retained;
  IceLocalAddressSummary summary;
  size_t excluded_link_local = 0;
  size_t excluded_duplicate_v6_prefix = 0;
  size_t excluded_benchmark_v4 = 0;
  size_t excluded_interface = 0;
};

enum class IceIpv6Scope {
  kLinkLocal,
  kUla,
  kGlobal,
  kOther,
};

inline bool IsBenchmarkIpv4(const std::array<uint8_t, 4>& bytes) {
  // RFC 2544 (198.18.0.0/15) is reserved for benchmarking and widely used by
  // local proxy TUN adapters (Clash/Mihomo/Surge Fake-IP), never real peers.
  return bytes[0] == 198 && (bytes[1] & 0xfe) == 18;
}

inline IceIpv6Scope ClassifyIpv6Bytes(const std::array<uint8_t, 16>& bytes) {
  if (bytes[0] == 0xfe && (bytes[1] & 0xc0) == 0x80) {
    return IceIpv6Scope::kLinkLocal;
  }
  if ((bytes[0] & 0xfe) == 0xfc) {
    return IceIpv6Scope::kUla;
  }
  if ((bytes[0] & 0xe0) == 0x20) {
    return IceIpv6Scope::kGlobal;
  }
  return IceIpv6Scope::kOther;
}

inline std::array<uint8_t, 6> Ipv6SitePrefix48(
    const std::array<uint8_t, 16>& bytes) {
  return {bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5]};
}

inline std::array<uint8_t, 8> Ipv6SubnetPrefix64(
    const std::array<uint8_t, 16>& bytes) {
  return {bytes[0], bytes[1], bytes[2], bytes[3],
          bytes[4], bytes[5], bytes[6], bytes[7]};
}

inline bool ParseIceIpAddress(std::string_view text,
                              asio::ip::address& out_address) {
  if (text.empty() || text.size() > 128) return false;
  const auto percent = text.find('%');
  const auto host = text.substr(0, percent);
  asio::error_code ec;
  auto parsed = asio::ip::make_address(std::string(host), ec);
  if (ec) return false;
  out_address = parsed;
  return true;
}

// Filter local host addresses for standard (non-direct-pinned) ICE:
// 1. Exclude unscoped IPv6 link-local (fe80::/10) and RFC 2544 proxy TUN
//    addresses (198.18.0.0/15) unless no other local addresses exist.
//    In no-proxy mode benchmark addresses are never fallback candidates.
// 2. Deduplicate IPv6 addresses to at most one address per /64 subnet prefix
//    so RFC 4941 temporary privacy addresses on Windows/macOS do not multiply
//    connectivity checks across the exact same interface and prefix.
inline LocalAddressFilterResult FilterLocalIceAddresses(
    const std::vector<std::string>& raw_addresses,
    const route::Interfaces* direct = nullptr, int ip_family = 0) {
  LocalAddressFilterResult result;
  std::vector<std::string> fallback_addresses;
  std::set<std::array<uint8_t, 8>> seen_v6_subnets;

  for (const auto& text : raw_addresses) {
    // Check ownership before /64 de-duplication and the fallback lists, so
    // neither path can reintroduce a tunnel or hide a real LAN address.
    if (direct && !direct->IndexFor(text)) {
      ++result.excluded_interface;
      continue;
    }
    asio::ip::address addr;
    if (!ParseIceIpAddress(text, addr)) continue;
    if (ip_family && ip_family != (addr.is_v4() ? 4 : 6)) continue;
    if (addr.is_v4()) {
      if (IsBenchmarkIpv4(addr.to_v4().to_bytes())) {
        ++result.excluded_benchmark_v4;
        if (!direct) fallback_addresses.push_back(text);
        continue;
      }
      result.summary.has_ipv4 = true;
      result.retained.push_back(text);
      continue;
    }

    const auto bytes = addr.to_v6().to_bytes();
    const IceIpv6Scope scope = ClassifyIpv6Bytes(bytes);
    if (scope == IceIpv6Scope::kLinkLocal) {
      ++result.excluded_link_local;
      fallback_addresses.push_back(text);
      continue;
    }

    const auto subnet = Ipv6SubnetPrefix64(bytes);
    if (!seen_v6_subnets.insert(subnet).second) {
      ++result.excluded_duplicate_v6_prefix;
      continue;
    }

    if (scope == IceIpv6Scope::kGlobal) {
      result.summary.has_global_ipv6 = true;
    } else if (scope == IceIpv6Scope::kUla) {
      result.summary.ula_site_prefixes.insert(Ipv6SitePrefix48(bytes));
    }
    result.retained.push_back(text);
  }

  if (result.retained.empty() && !fallback_addresses.empty()) {
    result.retained = std::move(fallback_addresses);
    result.excluded_link_local = 0;
    if (!direct) result.excluded_benchmark_v4 = 0;
  }
  return result;
}

class RemoteIceCandidateFilter {
 public:
  void Reset(const IceLocalAddressSummary& local_summary,
             bool gather_mapped_ipv6 = false, int ip_family = 0) {
    ip_family_ = ip_family;
    local_summary_ = local_summary;
    retain_global_udp_ =
        gather_mapped_ipv6 && !local_summary.ula_site_prefixes.empty();
    seen_remote_host_v6_.clear();
  }

  bool ShouldAcceptAddress(std::string_view ip_text,
                           std::string_view transport_key,
                           bool is_host_candidate) {
    asio::ip::address addr;
    if (!ParseIceIpAddress(ip_text, addr)) {
      // In forced mode do not delegate an unresolved candidate to libnice:
      // an mDNS result may have the other address family.
      return ip_family_ == 0;
    }
    if (ip_family_ && ip_family_ != (addr.is_v4() ? 4 : 6)) return false;
    if (addr.is_v4()) {
      if (IsBenchmarkIpv4(addr.to_v4().to_bytes()) &&
          (local_summary_.has_ipv4 || local_summary_.has_global_ipv6 ||
           !local_summary_.ula_site_prefixes.empty())) {
        return false;
      }
      return true;
    }

    const auto bytes = addr.to_v6().to_bytes();
    const IceIpv6Scope scope = ClassifyIpv6Bytes(bytes);

    if (scope == IceIpv6Scope::kLinkLocal) {
      // Unscoped signaled link-local IPv6 candidates cannot select an interface
      // zone reliably unless link-local is our only local address family.
      return !local_summary_.has_ipv4 && !local_summary_.has_global_ipv6 &&
             local_summary_.ula_site_prefixes.empty();
    }

    if (scope == IceIpv6Scope::kUla) {
      const auto site = Ipv6SitePrefix48(bytes);
      const bool same_site_ula =
          local_summary_.ula_site_prefixes.count(site) > 0;
      const bool ula_only_host =
          !local_summary_.has_ipv4 && !local_summary_.has_global_ipv6;
      if (!same_site_ula && !ula_only_host) {
        return false;
      }
    } else if (scope == IceIpv6Scope::kGlobal &&
               !local_summary_.has_global_ipv6) {
      // Remote trickle can precede our STUN reply. Retain UDP candidates
      // for the NAT66-aware backend; it only pairs a ULA base once a
      // global mapping has been verified on that very socket.
      if (!retain_global_udp_ ||
          (transport_key != "udp" && transport_key != "UDP"))
        return false;
    }

    if (is_host_candidate) {
      const auto subnet = Ipv6SubnetPrefix64(bytes);
      const RemoteHostV6Key key{std::string(transport_key), subnet};
      if (!seen_remote_host_v6_.insert(key).second) {
        return false;
      }
    }
    return true;
  }

  // Filter a single RFC 5245 candidate line (with or without leading "a=").
  bool ShouldAcceptCandidateLine(std::string_view candidate_line) {
    std::string_view line = candidate_line;
    if (line.rfind("a=", 0) == 0) line.remove_prefix(2);
    if (line.rfind("candidate:", 0) != 0) return true;

    std::istringstream input{std::string(line)};
    std::string foundation, component, transport, priority, ip, port, typ, kind;
    if (!(input >> foundation >> component >> transport >> priority >> ip >>
          port >> typ >> kind)) {
      return true;
    }
    for (char& ch : transport) {
      if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
    }
    std::string transport_key = transport;
    if (transport == "tcp") {
      std::string token, value;
      while (input >> token >> value) {
        if (token == "tcptype") {
          transport_key += ":";
          transport_key += value;
          break;
        }
      }
    }
    const bool is_host = (typ == "typ" && kind == "host");
    return ShouldAcceptAddress(ip, transport_key, is_host);
  }

  // Filter inline a=candidate: lines inside a full remote SDP while keeping
  // every non-candidate SDP line and line ending intact.
  std::string FilterRemoteSdp(const std::string& sdp,
                              size_t* filtered_count = nullptr) {
    std::string out;
    out.reserve(sdp.size());
    size_t dropped = 0;
    size_t pos = 0;
    while (pos < sdp.size()) {
      const size_t nl = sdp.find('\n', pos);
      const size_t end = (nl == std::string::npos) ? sdp.size() : nl + 1;
      std::string_view raw_line(sdp.data() + pos, end - pos);
      std::string_view trimmed = raw_line;
      while (!trimmed.empty() &&
             (trimmed.back() == '\r' || trimmed.back() == '\n')) {
        trimmed.remove_suffix(1);
      }
      if (trimmed.rfind("a=candidate:", 0) == 0 &&
          !ShouldAcceptCandidateLine(trimmed)) {
        ++dropped;
      } else {
        out.append(raw_line.data(), raw_line.size());
      }
      pos = end;
    }
    if (filtered_count) *filtered_count = dropped;
    return out;
  }

 private:
  struct RemoteHostV6Key {
    std::string transport_key;
    std::array<uint8_t, 8> subnet64;

    bool operator<(const RemoteHostV6Key& other) const {
      if (transport_key != other.transport_key) {
        return transport_key < other.transport_key;
      }
      return subnet64 < other.subnet64;
    }
  };

  IceLocalAddressSummary local_summary_;
  int ip_family_ = 0;
  bool retain_global_udp_ = false;
  std::set<RemoteHostV6Key> seen_remote_host_v6_;
};

}  // namespace minirtc

#endif
