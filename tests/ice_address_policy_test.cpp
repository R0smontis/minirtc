// The release CI targets also exercise the candidate policy.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

#include "ice_address_policy.h"

namespace {

using minirtc::FilterLocalIceAddresses;
using minirtc::RemoteIceCandidateFilter;

void TestLocalDeduplicationAndLinkLocalExclusion() {
  const std::vector<std::string> raw = {
      "198.18.0.1",                           // RFC 2544 proxy TUN
      "fe80::1092:2b1a:67af:1dc3",
      "192.168.1.107",
      "fdbd:876e:aa3a:0:83d:189b:b7a4:96b0",
      "fdbd:876e:aa3a:0:1807:cc15:3d3c:2539",  // duplicate /64
      "2408:8207:1917:541:9475:d05c:f3eb:f797",
      "2408:8207:1917:541:897f:18e6:d631:ee34",  // duplicate /64
      "2408:8207:1917:541::147",                 // duplicate /64
  };
  const auto res = FilterLocalIceAddresses(raw);
  assert(res.excluded_link_local == 1);
  assert(res.excluded_benchmark_v4 == 1);
  assert(res.excluded_duplicate_v6_prefix == 3);
  assert(res.retained.size() == 3);
  assert(res.retained[0] == "192.168.1.107");
  assert(res.retained[1] == "fdbd:876e:aa3a:0:83d:189b:b7a4:96b0");
  assert(res.retained[2] == "2408:8207:1917:541:9475:d05c:f3eb:f797");
  assert(res.summary.has_ipv4);
  assert(res.summary.has_global_ipv6);
  assert(res.summary.ula_site_prefixes.size() == 1);
}

void TestLinkLocalOnlyFallbackPreserved() {
  const std::vector<std::string> raw = {"fe80::1", "fe80::2"};
  const auto res = FilterLocalIceAddresses(raw);
  assert(res.retained.size() == 2);
  assert(res.excluded_link_local == 0);
  assert(!res.summary.has_ipv4);
  assert(!res.summary.has_global_ipv6);
  assert(res.summary.ula_site_prefixes.empty());
}

void TestIpv4AndUlaDoNotImplyGlobalRouting() {
  const auto local = FilterLocalIceAddresses({
      "192.168.1.107",
      "fdbd:876e:aa3a:0:83d:189b:b7a4:96b0",
  });
  RemoteIceCandidateFilter filter;
  filter.Reset(local.summary);

  // Different-/48 ULAs cannot route across public NAT.
  assert(!filter.ShouldAcceptAddress("fdd2:66be:68b1:0:ddd2:8fcd:1000:d776",
                                     "udp", true));
  assert(!filter.ShouldAcceptAddress("fdfe:dcba:9876::1", "udp", true));
  // Global addresses on different cellular prefixes are all unusable.
  assert(!filter.ShouldAcceptAddress("2408:8509:5470:d0::1", "udp", true));
  assert(!filter.ShouldAcceptAddress("240a:4280:a810:65ac::2", "udp", true));
  assert(!filter.ShouldAcceptAddress("2408:8409:54a0:2767::3", "tcp-active", true));
  assert(!filter.ShouldAcceptAddress("2001:db8::1", "udp", false));
  // RFC 2544 proxy TUN address (198.18.0.0/15) is dropped.
  assert(!filter.ShouldAcceptAddress("198.18.0.1", "udp", true));
  assert(!filter.ShouldAcceptAddress("198.19.255.1", "udp", true));
  // Unscoped link-local is dropped when non-link-local exists.
  assert(!filter.ShouldAcceptAddress("fe80::1234", "udp", true));

  // Same-/48 LAN ULA is accepted (first per /64 per transport).
  assert(filter.ShouldAcceptAddress("fdbd:876e:aa3a:0:aaaa:bbbb:cccc:dddd",
                                    "udp", true));
  // Duplicate privacy address in same /64 and same transport is dropped.
  assert(!filter.ShouldAcceptAddress("fdbd:876e:aa3a:0:1111:2222:3333:4444",
                                     "udp", true));
  // Distinct transport (tcp-passive) in same /64 is kept.
  assert(filter.ShouldAcceptAddress("fdbd:876e:aa3a:0:1111:2222:3333:4444",
                                    "tcp-passive", true));
  // IPv4 host and srflx are always accepted.
  assert(filter.ShouldAcceptAddress("192.168.31.20", "udp", true));
  assert(filter.ShouldAcceptAddress("114.249.18.155", "udp", false));

  // IPv4-only host (no local global IPv6 and no ULA) still drops remote global IPv6.
  const auto ipv4_only = FilterLocalIceAddresses({"192.168.1.107"});
  filter.Reset(ipv4_only.summary);
  assert(!filter.ShouldAcceptAddress("2408:8207:1917:541:9475:d05c:f3eb:f797",
                                     "udp", true));
}

void TestNat66RetainsEarlyUdpOnly() {
  RemoteIceCandidateFilter filter;
  const auto local = FilterLocalIceAddresses({"fd90:7:5::1", "192.0.2.3"});
  filter.Reset(local.summary, true);
  assert(filter.ShouldAcceptCandidateLine(
      "a=candidate:a 1 UDP 2122260223 2001:db8:22::1 43000 typ host"));
  assert(!filter.ShouldAcceptAddress("2001:db8:22::2", "udp", true));
  assert(!filter.ShouldAcceptAddress("2001:db8::3", "tcp-passive", true));
  assert(!filter.ShouldAcceptAddress("fe80::1", "udp", true));
  assert(!filter.ShouldAcceptAddress("fd90:7:6::1", "udp", true));
  assert(filter.ShouldAcceptAddress("2001:db8:33::2", "udp", false));
  filter.Reset(local.summary);
  assert(!filter.ShouldAcceptAddress("2001:db8:33::2", "udp", false));
  filter.Reset(FilterLocalIceAddresses({"192.0.2.3"}).summary, true);
  assert(!filter.ShouldAcceptAddress("2001:db8::1", "udp", true));
}

void TestDualGlobalIpv6AcceptedAndDeduplicatedPerSubnet() {
  const auto local = FilterLocalIceAddresses({
      "192.168.1.107",
      "2409:8a00:1234:5678::10",
      "fdbd:876e:aa3a::1",
  });
  RemoteIceCandidateFilter filter;
  filter.Reset(local.summary);

  assert(filter.ShouldAcceptAddress("2408:8207:1917:541:9475:d05c:f3eb:f797",
                                    "udp", true));
  // Second temporary IPv6 host in same /64 is dropped.
  assert(!filter.ShouldAcceptAddress("2408:8207:1917:541:897f:18e6:d631:ee34",
                                     "udp", true));
  // Non-host (srflx/relay) is not deduplicated by /64.
  assert(filter.ShouldAcceptAddress("2408:8207:1917:541::99", "udp", false));
  assert(filter.ShouldAcceptAddress("fdbd:876e:aa3a::2", "udp", true));
}

void TestUlaLanInBothDirections() {
  RemoteIceCandidateFilter a, b;
  a.Reset(FilterLocalIceAddresses({"192.168.1.2", "fc12:3456:789a::1"}).summary);
  b.Reset(FilterLocalIceAddresses({"192.168.1.3", "fc12:3456:789a::2"}).summary);
  assert(a.ShouldAcceptCandidateLine(
      "a=candidate:1 1 UDP 2130706431 fc12:3456:789a::2 60100 typ host"));
  assert(b.ShouldAcceptAddress("fc12:3456:789a::1", "udp", true));
}

void TestUlaOnlyNetworkFallbackAccepted() {
  const auto local = FilterLocalIceAddresses({
      "fdbd:876e:aa3a::1",
  });
  RemoteIceCandidateFilter filter;
  filter.Reset(local.summary);

  // Without IPv4 or global IPv6, routed corporate ULA networks remain reachable.
  assert(filter.ShouldAcceptAddress("fdd2:66be:68b1::2", "udp", true));
  assert(!filter.ShouldAcceptAddress("3fff:ffff::1", "udp", true));
}

void TestInlineSdpFiltering() {
  const auto local = FilterLocalIceAddresses({
      "192.168.1.107",
      "fdbd:876e:aa3a::1",
  });
  RemoteIceCandidateFilter filter;
  filter.Reset(local.summary);

  const std::string sdp =
      "v=0\r\n"
      "a=ice-ufrag:abcd\r\n"
      "a=candidate:1 1 UDP 2130706431 fdd2:66be:68b1::5 60000 typ host\r\n"
      "a=candidate:2 1 UDP 2130706430 2408:8207:1917:541::7 60001 typ host\r\n"
      "a=candidate:3 1 UDP 2130706429 fdbd:876e:aa3a::9 60002 typ host\r\n"
      "a=candidate:4 1 UDP 2130706428 fdbd:876e:aa3a::a 60003 typ host\r\n"
      "a=candidate:5 1 UDP 1694498815 114.249.18.155 19570 typ srflx\r\n";

  size_t dropped = 0;
  const std::string out = filter.FilterRemoteSdp(sdp, &dropped);
  assert(dropped == 3);
  assert(out.find("a=ice-ufrag:abcd\r\n") != std::string::npos);
  assert(out.find("fdd2:66be:68b1::5") == std::string::npos);
  assert(out.find("2408:8207:1917:541::7") == std::string::npos);
  assert(out.find("fdbd:876e:aa3a::9") != std::string::npos);
  assert(out.find("fdbd:876e:aa3a::a") == std::string::npos);
  assert(out.find("114.249.18.155 19570 typ srflx") != std::string::npos);
}

}  // namespace

int main() {
  TestLocalDeduplicationAndLinkLocalExclusion();
  TestLinkLocalOnlyFallbackPreserved();
  TestIpv4AndUlaDoNotImplyGlobalRouting();
  TestNat66RetainsEarlyUdpOnly();
  TestUlaLanInBothDirections();
  TestDualGlobalIpv6AcceptedAndDeduplicatedPerSubnet();
  TestUlaOnlyNetworkFallbackAccepted();
  TestInlineSdpFiltering();
  std::cout << "ice_address_policy_test: ok\n";
  return 0;
}
