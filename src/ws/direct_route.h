#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

struct sockaddr;

namespace minirtc::route {

// A snapshot belongs to one ICE generation or TCP connect attempt. No global
// policy, system route changes, or assumptions about public vs private IPs.
enum class Medium { unknown, ethernet, wifi };

struct Interface {
  std::string address;
  uint32_t index;
  bool tunnel;
  uint32_t metric = 0;
  Medium medium = Medium::unknown;
  uint8_t prefix = 0;
};

struct Interfaces {
  std::vector<Interface> addresses;
  bool tunnel_up = false;

  // Zero also covers ambiguous addresses shared by different interfaces.
  uint32_t IndexFor(std::string_view local_address) const;
};

bool IsTunnel(std::string_view name, std::string_view description = {},
              uint32_t windows_type = 0);
Interfaces Enumerate();
bool BindInterface(uintptr_t socket, bool ipv6, uint32_t index);

// Connect through the lowest-cost matching non-tunnel interface. Leave
// loopback and hosts without a tunnel on their normal OS routes.
bool PrepareTcp(const Interfaces& interfaces, uintptr_t socket,
                const sockaddr* destination, size_t length);

}  // namespace minirtc::route
