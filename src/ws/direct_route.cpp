#include "direct_route.h"

#include <algorithm>
#include <cstring>
#include <set>
#include <utility>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#else
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/socket.h>
#ifdef __APPLE__
#include <TargetConditionals.h>
#endif
#if defined(__APPLE__) && TARGET_OS_OSX
#include <net/if_media.h>
#include <sys/ioctl.h>
#endif
#include <unistd.h>
#endif

namespace minirtc::route {
namespace {

std::string Lower(std::string_view text) {
  std::string result(text);
  for (auto& c : result) {
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + ('a' - 'A'));
  }
  return result;
}

#ifdef _WIN32
std::string AdapterLabel(const wchar_t* label) {
  std::string result;
  if (label) {
    for (; *label; ++label)
      result.push_back(*label < 128 ? static_cast<char>(*label) : ' ');
  }
  return result;
}
#endif

#if defined(__APPLE__) && TARGET_OS_OSX
Medium HardwareMedium(int fd, const char* name) {
  // Both USB Ethernet and Wi-Fi are named enN. Exclude software bridges
  // (which also report IFM_ETHER), down links and media we cannot verify.
  if (fd < 0 || std::strncmp(name, "en", 2) != 0) return Medium::unknown;
  ifmediareq media{};
  if (strlcpy(media.ifm_name, name, sizeof(media.ifm_name)) >= sizeof(media.ifm_name) ||
      ioctl(fd, SIOCGIFMEDIA, &media) != 0 ||
      !(media.ifm_status & IFM_ACTIVE)) return Medium::unknown;
  switch (IFM_TYPE(media.ifm_active)) {
    case IFM_ETHER: return Medium::ethernet;
    case IFM_IEEE80211: return Medium::wifi;
    default: return Medium::unknown;
  }
}

uint8_t NetworkPrefix(const sockaddr* mask) {
  if (!mask || (mask->sa_family != AF_INET && mask->sa_family != AF_INET6)) return 0;
  bool v6 = mask->sa_family == AF_INET6;
  const auto offset = v6 ? offsetof(sockaddr_in6, sin6_addr) : offsetof(sockaddr_in, sin_addr);
  const auto bytes = reinterpret_cast<const unsigned char*>(mask);
  uint8_t prefix = 0;
  for (size_t i = 0; i < (v6 ? 16u : 4u) && offset + i < mask->sa_len; ++i) {
    for (unsigned bit = 0x80; bit; bit >>= 1) {
      if (!(bytes[offset + i] & bit)) return prefix;
      ++prefix;
    }
  }
  return prefix;
}
#endif

std::string Address(const sockaddr* address) {
  if (!address) return {};
  const void* bytes = nullptr;
  if (address->sa_family == AF_INET)
    bytes = &reinterpret_cast<const sockaddr_in*>(address)->sin_addr;
  else if (address->sa_family == AF_INET6)
    bytes = &reinterpret_cast<const sockaddr_in6*>(address)->sin6_addr;
  else
    return {};
  char ip[INET6_ADDRSTRLEN]{};
  return inet_ntop(address->sa_family, bytes, ip, sizeof(ip)) ? ip : "";
}

#ifndef _WIN32
// UDP connect only looks up the source address. It sends no probe traffic.
uint32_t RouteIndex(const Interfaces& interfaces, const sockaddr* destination,
                    socklen_t length, uint32_t index) {
  const int fd = socket(destination->sa_family, SOCK_DGRAM, 0);
  if (fd < 0) return 0;
  sockaddr_storage local{};
  socklen_t size = sizeof(local);
  const bool ok = (!index || BindInterface(fd, destination->sa_family == AF_INET6, index)) &&
                  connect(fd, destination, length) == 0 &&
                  getsockname(fd, reinterpret_cast<sockaddr*>(&local), &size) == 0;
  close(fd);
  return ok ? interfaces.IndexFor(Address(reinterpret_cast<sockaddr*>(&local))) : 0;
}
#endif

}  // namespace

bool IsTunnel(std::string_view name, std::string_view description,
              uint32_t windows_type) {
  // Windows reports Wintun as IF_TYPE_PROP_VIRTUAL (53), not necessarily
  // IF_TYPE_TUNNEL (131). TAP may report Ethernet (6). Do not discard all
  // non-hardware NICs: Hyper-V, bridges and VMs can be the only real LAN.
  if (windows_type == 131) return true;
  const auto label = Lower(name);
  for (std::string_view prefix : {"utun", "tun", "tap", "wg", "ipsec", "gif",
                                  "ip6tnl", "tailscale", "ztun"}) {
    if (label.compare(0, prefix.size(), prefix) != 0) continue;
    if (label.size() == prefix.size()) return true;
    const char next = label[prefix.size()];
    if ((next >= '0' && next <= '9') || next == '-' || next == '_' || next == ' ')
      return true;
  }
  const auto both = label + " " + Lower(description);
  if (windows_type == 53 && both.find("tunnel") != std::string::npos) return true;
  for (const char* marker : {"wintun", "wireguard", "tap-windows", "openvpn",
                            "tailscale", "zerotier", "mihomo", "meta tunnel",
                            "clash tun", "sing-box", "tun2socks", "surge tun",
                            "v2ray tun", "fortinet ssl vpn", "anyconnect",
                            "globalprotect", "cloudflare warp"}) {
    if (both.find(marker) != std::string::npos) return true;
  }
  return false;
}

uint32_t Interfaces::IndexFor(std::string_view address) const {
  address = address.substr(0, address.find('%'));
  if (address.empty() || address.size() >= INET6_ADDRSTRLEN) return 0;
  // libnice may use getnameinfo while the interface list uses inet_ntop.
  // Compare the canonical IPv6 spelling, including for duplicate owners.
  char canonical[INET6_ADDRSTRLEN]{};
  if (address.find(':') != std::string_view::npos) {
    char text[INET6_ADDRSTRLEN]{};
    std::memcpy(text, address.data(), address.size());
    in6_addr bytes{};
    if (inet_pton(AF_INET6, text, &bytes) != 1 ||
        !inet_ntop(AF_INET6, &bytes, canonical, sizeof(canonical))) return 0;
    address = canonical;
  }
  uint32_t index = 0;
  for (const auto& item : addresses) {
    if (address != item.address) continue;
    if (item.tunnel || !item.index || (index && item.index != index)) return 0;
    index = item.index;
  }
  return index;
}

Interfaces Enumerate() {
  Interfaces result;
#ifdef _WIN32
  ULONG bytes = 15 * 1024;
  std::vector<unsigned char> buffer;
  IP_ADAPTER_ADDRESSES* adapters = nullptr;
  ULONG status = ERROR_BUFFER_OVERFLOW;
  for (int i = 0; i < 3 && status == ERROR_BUFFER_OVERFLOW; ++i) {
    buffer.resize(bytes);
    adapters = reinterpret_cast<IP_ADAPTER_ADDRESSES*>(buffer.data());
    status = GetAdaptersAddresses(AF_UNSPEC, GAA_FLAG_SKIP_ANYCAST |
        GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER, nullptr, adapters, &bytes);
  }
  if (status != NO_ERROR) return result;
  for (auto* a = adapters; a; a = a->Next) {
    if (a->OperStatus != IfOperStatusUp || a->IfType == IF_TYPE_SOFTWARE_LOOPBACK)
      continue;
    // Some Wintun-based clients use their own labels on both fields. A
    // layer-3 virtual interface has no hardware address, unlike virtual LANs.
    const bool tunnel = (a->IfType == IF_TYPE_PROP_VIRTUAL && !a->PhysicalAddressLength) ||
        IsTunnel(AdapterLabel(a->FriendlyName), AdapterLabel(a->Description), a->IfType);
    result.tunnel_up |= tunnel;
    for (auto* u = a->FirstUnicastAddress; u; u = u->Next) {
      if (u->DadState == IpDadStateInvalid || u->DadState == IpDadStateDuplicate ||
          u->DadState == IpDadStateTentative) continue;
      const auto* local = u->Address.lpSockaddr;
      auto ip = Address(local);
      if (ip.empty()) continue;
      const bool v6 = local->sa_family == AF_INET6;
      result.addresses.push_back({std::move(ip), v6 ? a->Ipv6IfIndex : a->IfIndex,
                                  tunnel, v6 ? a->Ipv6Metric : a->Ipv4Metric,
                                  a->IfType == IF_TYPE_ETHERNET_CSMACD ? Medium::ethernet :
                                  a->IfType == IF_TYPE_IEEE80211 ? Medium::wifi : Medium::unknown,
                                  u->OnLinkPrefixLength});
    }
  }
#else
  ifaddrs* list = nullptr;
  if (getifaddrs(&list) != 0) return result;
#if defined(__APPLE__) && TARGET_OS_OSX
  const int media_fd = socket(AF_INET, SOCK_DGRAM, 0);
#endif
  for (auto* a = list; a; a = a->ifa_next) {
    if (!a->ifa_name || !(a->ifa_flags & IFF_UP) || (a->ifa_flags & IFF_LOOPBACK))
      continue;
    bool tunnel = IsTunnel(a->ifa_name);
#if defined(__linux__) && !defined(__ANDROID__)
    // A renamed tun/tap device need not have a recognisable name.
    if (!tunnel && !std::strchr(a->ifa_name, '/')) {
      const std::string flags = std::string("/sys/class/net/") + a->ifa_name + "/tun_flags";
      tunnel = access(flags.c_str(), F_OK) == 0;
    }
#endif
    result.tunnel_up |= tunnel;
    auto ip = Address(a->ifa_addr);
    if (!ip.empty()) {
      result.addresses.push_back({std::move(ip), if_nametoindex(a->ifa_name), tunnel});
#if defined(__APPLE__) && TARGET_OS_OSX
      auto& item = result.addresses.back();
      item.medium = HardwareMedium(media_fd, a->ifa_name);
      item.prefix = NetworkPrefix(a->ifa_netmask);
#endif
    }
  }
#if defined(__APPLE__) && TARGET_OS_OSX
  if (media_fd >= 0) close(media_fd);
#endif
  freeifaddrs(list);
#endif
  return result;
}

bool BindInterface(uintptr_t socket, bool ipv6, uint32_t index) {
  if (!index) return false;
  const int level = ipv6 ? IPPROTO_IPV6 : IPPROTO_IP;
#if defined(__APPLE__)
  const int option = ipv6 ? IPV6_BOUND_IF : IP_BOUND_IF;
  return setsockopt(static_cast<int>(socket), level, option, &index, sizeof(index)) == 0;
#elif defined(_WIN32)
  // Winsock expects network order for IPv4 but *host* order for IPv6.
  const DWORD value = ipv6 ? index : htonl(index);
  return setsockopt(static_cast<SOCKET>(socket), level,
                    ipv6 ? IPV6_UNICAST_IF : IP_UNICAST_IF,
                    reinterpret_cast<const char*>(&value), sizeof(value)) == 0;
#elif defined(IP_UNICAST_IF) && defined(IPV6_UNICAST_IF)
  const uint32_t value = htonl(index);
  return setsockopt(static_cast<int>(socket), level,
                    ipv6 ? IPV6_UNICAST_IF : IP_UNICAST_IF, &value, sizeof(value)) == 0;
#else
  (void)level;
  (void)socket;
  return false;
#endif
}

bool PrepareTcp(const Interfaces& interfaces, uintptr_t socket,
                const sockaddr* destination, size_t length) {
  if (!destination || length < sizeof(sockaddr)) return false;
  const bool ipv6 = destination->sa_family == AF_INET6;
  if (ipv6) {
    if (length < sizeof(sockaddr_in6)) return false;
    if (IN6_IS_ADDR_LOOPBACK(&reinterpret_cast<const sockaddr_in6*>(destination)->sin6_addr))
      return true;
  } else {
    if (destination->sa_family != AF_INET || length < sizeof(sockaddr_in)) return false;
    const auto ip = ntohl(reinterpret_cast<const sockaddr_in*>(destination)->sin_addr.s_addr);
    if ((ip >> 24) == 127) return true;
  }
  if (interfaces.addresses.empty()) return false;
  if (!interfaces.tunnel_up) return true;

  uint32_t best = 0;
#ifdef _WIN32
  SOCKADDR_INET target{};
  std::memcpy(&target, destination, ipv6 ? sizeof(sockaddr_in6) : sizeof(sockaddr_in));
  int best_prefix = -1;
  uint64_t best_cost = 0;
#else
  const auto len = static_cast<socklen_t>(length);
  best = RouteIndex(interfaces, destination, len, 0);
  if (best) return BindInterface(socket, ipv6, best);
#endif
  std::set<uint32_t> tried;
  for (const auto& item : interfaces.addresses) {
    if (item.tunnel || !item.index ||
        (item.address.find(':') != std::string::npos) != ipv6 ||
        !tried.insert(item.index).second) continue;
#ifdef _WIN32
    MIB_IPFORWARD_ROW2 row{};
    SOCKADDR_INET source{};
    if (GetBestRoute2(nullptr, item.index, nullptr, &target, 0, &row, &source) != NO_ERROR ||
        row.InterfaceIndex != item.index ||
        interfaces.IndexFor(Address(reinterpret_cast<sockaddr*>(&source))) != item.index)
      continue;
    const int prefix = row.DestinationPrefix.PrefixLength;
    const uint64_t cost = static_cast<uint64_t>(row.Metric) + item.metric;
    if (prefix > best_prefix || (prefix == best_prefix && cost < best_cost)) {
      best = item.index;
      best_prefix = prefix;
      best_cost = cost;
    }
#else
    if (RouteIndex(interfaces, destination, len, item.index) == item.index) {
      best = item.index;
      break;
    }
#endif
  }
  return best && BindInterface(socket, ipv6, best);
}

}  // namespace minirtc::route
