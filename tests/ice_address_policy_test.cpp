// The release CI targets also exercise the candidate policy.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

#include "ice_address_policy.h"
#include "../src/api/android_ice_network.h"
#include "ice_path_history.h"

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

void TestRemoteWiredAndWifiOnOneLan() {
  constexpr uint32_t wifi = 0x782000ff;
  constexpr uint32_t ethernet = wifi | (1u << 17);
  const auto sdp = [](uint32_t priority, const char* ip) {
    return "a=candidate:1 1 UDP " + std::to_string(priority) +
           " " + ip + " 50000 typ host\r\n";
  };
  for (bool wired_first : {false, true}) {
    RemoteIceCandidateFilter filter;
    filter.Reset(FilterLocalIceAddresses({"2001:db8::5"}).summary);
    const auto first = wired_first ? ethernet : wifi;
    const auto second = wired_first ? wifi : ethernet;
    const auto first_line = sdp(first, "2001:db8::1");
    assert(filter.FilterRemoteSdp(first_line) == first_line);
    assert(filter.ShouldAcceptAddress("2001:db8::2", "UDP", true, second));
    assert(!filter.ShouldAcceptAddress("2001:db8::3", "udp", true, first));
    assert(!filter.ShouldAcceptCandidateLine(sdp(second, "2001:db8::4")));
    filter.Reset(FilterLocalIceAddresses({"2001:db8::5"}).summary);
    const auto both = first_line + sdp(second, "2001:db8::2");
    assert(filter.FilterRemoteSdp(both) == both);
    assert(filter.ShouldAcceptAddress("2001:db8::1", "tcp:active", true, first));
    assert(!filter.ShouldAcceptAddress("2001:db8::2", "tcp:active", true, second));
  }
}

void TestWiredAndWifiOnOneLan() {
  using minirtc::route::Medium;
  minirtc::route::Interfaces links;
  links.addresses = {{"fd01:2::1", 15, false, 0, Medium::wifi, 64},
                     {"192.168.1.31", 15, false, 0, Medium::wifi, 24},
                     {"fd01:2::2", 13, false, 0, Medium::ethernet, 64},
                     {"fd01:2::3", 13, false, 0, Medium::ethernet, 64},
                     {"192.168.1.32", 13, false, 0, Medium::ethernet, 24},
                     {"192.168.2.31", 21, false, 0, Medium::ethernet, 24},
                     {"fd01:2::4", 42, true, 0, Medium::ethernet, 64}};
  std::vector<std::string> raw;
  for (const auto& item : links.addresses) raw.push_back(item.address);
  const auto dual = FilterLocalIceAddresses(raw, &links);
  raw[2] = "FD01:0002:0:0:0:0:0:2";
  assert(FilterLocalIceAddresses(raw, &links).wired_hosts == dual.wired_hosts);
  assert(dual.excluded_duplicate_v6_prefix == 1 && dual.excluded_interface == 1);
  assert(dual.wired_hosts.size() == 2);
  assert((dual.retained == std::vector<std::string>{"fd01:2::2", "192.168.1.32",
                                                   "fd01:2::1", "192.168.1.31", "192.168.2.31"}));
  const auto v6 = FilterLocalIceAddresses(raw, &links, 6);
  assert(v6.wired_hosts.size() == 1 && v6.retained.size() == 2);
  assert(v6.retained.front() == "fd01:2::2" && v6.retained.back() == "fd01:2::1");
  assert(FilterLocalIceAddresses(raw, &links, 4).retained.front() == "192.168.1.32");
  links.addresses.resize(2);
  const auto wifi = FilterLocalIceAddresses(raw, &links);
  assert(wifi.wired_hosts.empty() && wifi.retained.size() == 2);
}

void TestProxyOnlyFallback() {
  const std::vector<std::string> raw = {"198.18.0.2", "198.19.255.254"};
  assert(FilterLocalIceAddresses(raw).retained == raw);
  minirtc::route::Interfaces direct;
  direct.addresses = {{"198.18.0.2", 7, false}, {"198.19.255.254", 7, false},
                      {"fe80::2", 7, false}};
  const auto strict = FilterLocalIceAddresses(raw, &direct);
  assert(strict.retained.empty() && strict.excluded_benchmark_v4 == 2);
  const auto mixed = FilterLocalIceAddresses({"198.18.0.2", "fe80::2"}, &direct);
  assert(mixed.retained.size() == 1 && mixed.retained[0] == "fe80::2");
}

void TestNoProxyInterfaces() {
  using namespace minirtc::route;
  assert(IsTunnel("Mihomo", "Meta Tunnel", 53));
  assert(IsTunnel("Local Area Connection", "Wintun Userspace Tunnel #2", 53));
  assert(IsTunnel("Renamed", "TAP-Windows Adapter V9", 6));
  assert(IsTunnel("renamed", "", 131));
  assert(IsTunnel("renamed", "Custom Tunnel", 53));
  assert(!IsTunnel("VM Network", "Virtual Ethernet", 53));
  for (auto name : {"utun3", "tun0", "tap1", "wg0", "WireGuard", "MiHoMo", "tailscale0"})
    assert(IsTunnel(name));
  assert(!IsTunnel("Ethernet", "Intel(R) Ethernet Controller I225-V", 6));
  assert(!IsTunnel("WLAN", "Wi-Fi", 71));
  assert(!IsTunnel("vEthernet (Default Switch)", "Hyper-V Virtual Ethernet Adapter", 6));
  assert(!IsTunnel("tundra"));
  assert(!IsTunnel("en0"));

  Interfaces links;
  links.tunnel_up = true;
  links.addresses = {{"10.0.1.3", 17, true}, {"2001:db8:2::1", 17, true},
                     {"fdfe:aaaa::2", 17, true}, {"192.168.1.9", 19, false},
                     {"2001:db8:2::2", 19, false}, {"fd01:1:1::2", 19, false}};
  const std::vector<std::string> raw{"10.0.1.3", "2001:db8:2::1", "fdfe:aaaa::2",
                                      "192.168.1.9", "2001:db8:2::2", "fd01:1:1::2"};
  const auto pinned = FilterLocalIceAddresses(raw, &links);
  assert(pinned.excluded_interface == 3 && pinned.excluded_duplicate_v6_prefix == 0);
  assert(pinned.retained == std::vector<std::string>(raw.begin() + 3, raw.end()));
  assert(pinned.summary.has_ipv4 && pinned.summary.has_global_ipv6);
  assert(pinned.summary.ula_site_prefixes.size() == 1);
  assert(links.IndexFor("fd01:1:1::2%19") == 19);
  assert(links.IndexFor("FD01:0001:0001:0:0:0:0:2%19") == 19);
  assert(!links.IndexFor("2001:DB8:2:0:0:0:0:1"));
  assert(!links.IndexFor("invalid::v6"));
  assert(FilterLocalIceAddresses(raw).retained.size() == 5);
  assert(FilterLocalIceAddresses({"fdfe:aaaa::2", "10.0.1.3"}, &links).retained.empty());
  links.addresses.push_back({"192.168.1.9", 17, true});
  assert(!links.IndexFor("192.168.1.9"));
  assert(!links.IndexFor("192.168.1.10"));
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

void TestExplicitFamily() {
  const std::vector<std::string> all{"192.0.2.19", "2001:db8::4"};
  const std::string v4 = "a=candidate:1 1 udp 100 192.0.2.22 5000 typ host\r\n";
  const std::string v6 = "a=candidate:2 1 udp 90 2001:db8::29 5001 typ host\r\n";
  for (int family : {4, 6}) {
    const auto local = FilterLocalIceAddresses(all, nullptr, family);
    assert(local.retained.size() == 1);
    assert(local.retained[0] == all[family == 4 ? 0 : 1]);
    assert(FilterLocalIceAddresses({all[family == 4 ? 1 : 0]}, nullptr, family)
               .retained.empty());
    RemoteIceCandidateFilter remote;
    remote.Reset(local.summary, true, family);
    assert(remote.ShouldAcceptAddress("192.0.2.31", "udp", false) == (family == 4));
    assert(remote.ShouldAcceptAddress("2001:db8::20", "udp", false) == (family == 6));
    assert(!remote.ShouldAcceptAddress("unknown.local", "udp", true));
    const auto result = remote.FilterRemoteSdp("v=0\r\n" + v4 + v6);
    assert(result.find("v=0") == 0);
    assert((result.find("192.0.2.22") != std::string::npos) == (family == 4));
    assert((result.find("2001:db8::29") != std::string::npos) == (family == 6));
  }
}

static void TestRecentVerifiedPaths() {
  using minirtc::IcePathHistory;
  const std::vector<std::string> dual{"10.0.0.2", "2001:db8::3"};
  IcePathHistory history;
  auto key = IcePathHistory::Key("peer", "server", dual, true, 12);
  assert(key == IcePathHistory::Key("peer", "server", {dual[1], dual[0]}, true, 12));
  history.Remember(key, dual[1], 6, 10);
  assert(history.Lookup(key, 11).family == 6);
  assert(history.Lookup(key, 11).local == dual[1]);
  for (const auto other : {
       IcePathHistory::Key("other", "server", dual, true, 12),
       IcePathHistory::Key("peer", "new", dual, true, 12),
       IcePathHistory::Key("peer", "server", dual, false, 12),
       IcePathHistory::Key("peer", "server", dual, true, 15),
       IcePathHistory::Key("peer", "server", {dual[0]}, true, 12)})
    assert(!history.Lookup(other, 12).family);
  assert(!history.Lookup(key, 180010).family);
  minirtc::AndroidIceNetworks::Publish({12, dual});
  auto old = minirtc::AndroidIceNetworks::Snapshot();
  minirtc::AndroidIceNetworks::Publish({15, {dual[0]}});
  assert(old.Owns(dual[1]));
  assert(!minirtc::AndroidIceNetworks::Snapshot().Owns(dual[1]));
  minirtc::AndroidIceNetworks::Publish({});
}

int main() {
  TestRecentVerifiedPaths();
  TestExplicitFamily();
  TestLocalDeduplicationAndLinkLocalExclusion();
  TestWiredAndWifiOnOneLan();
  TestRemoteWiredAndWifiOnOneLan();
  TestNoProxyInterfaces();
  TestProxyOnlyFallback();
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
