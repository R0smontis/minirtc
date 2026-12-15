#ifndef _ICE_SERVER_RESOLVER_H_
#define _ICE_SERVER_RESOLVER_H_

#include <gio/gio.h>

#include <chrono>
#include <future>
#include <map>
#include <mutex>

#include "ice_server_config.h"
#include "log.h"

namespace minirtc {

namespace turn_dns {
using Addresses = std::vector<std::string>;
using Lookup = std::shared_future<Addresses>;
inline constexpr size_t kMaxAddresses = 4;

inline Addresses Resolve(const std::string& server) {
  Addresses addresses;

  GResolver* resolver = g_resolver_get_default();
  GError* error = nullptr;
  GList* resolved =
      g_resolver_lookup_by_name(resolver, server.c_str(), nullptr, &error);

  for (GList* item = resolved;
       item != nullptr && addresses.size() < kMaxAddresses; item = item->next) {
    auto* address = G_INET_ADDRESS(item->data);
    gchar* numeric_address = g_inet_address_to_string(address);
    if (numeric_address == nullptr) {
      continue;
    }

    if (std::find(addresses.begin(), addresses.end(), numeric_address) ==
        addresses.end()) {
      addresses.emplace_back(numeric_address);
    }
    g_free(numeric_address);
  }

  if (resolved != nullptr) {
    g_resolver_free_addresses(resolved);
  }
  g_object_unref(resolver);

  if (error != nullptr) {
    LOG_ERROR("Failed to resolve TURN server [{}]: {}", server, error->message);
    g_error_free(error);
  }

  return addresses;
}

// Only IPs are shared across sessions. Credentials and their expiration always
// come from the current signaling snapshot. Never wait for DNS under the lock.
inline Lookup Start(const std::string& host) {
  using Clock = std::chrono::steady_clock;
  struct Entry {
    Lookup lookup;
    Clock::time_point expires;
  };
  static std::mutex mutex;
  static std::map<std::string, Entry> cache;
  std::lock_guard lock(mutex);
  const auto now = Clock::now();
  auto hit = cache.find(host);
  if (hit != cache.end()) {
    const auto& lookup = hit->second.lookup;
    if (lookup.wait_for(std::chrono::seconds(0)) != std::future_status::ready ||
        (now < hit->second.expires && !lookup.get().empty()))
      return lookup;
    cache.erase(hit);
  }
  // Evict completed entries only: dropping the last reference to a running
  // std::async task could block unrelated ICE sessions.
  constexpr size_t kMaxHosts = 64;
  if (cache.size() >= kMaxHosts) {
    auto oldest = cache.end();
    for (auto it = cache.begin(); it != cache.end(); ++it) {
      if ((oldest == cache.end() || it->second.expires < oldest->second.expires) &&
          it->second.lookup.wait_for(std::chrono::seconds(0)) ==
              std::future_status::ready)
        oldest = it;
    }
    if (oldest != cache.end()) cache.erase(oldest);
  }
  auto lookup = std::async(std::launch::async, Resolve, host).share();
  if (cache.size() < kMaxHosts)
    cache.emplace(host, Entry{lookup, now + std::chrono::minutes(5)});
  return lookup;
}
}  // namespace turn_dns

inline std::vector<IceServerEndpoint> ResolveTurnServerEndpoints(
    const IceServerConfiguration& config, MiniRtcTurnMode mode) {
  if (!config.Fresh()) return {};
  std::map<std::string, turn_dns::Lookup> hosts;
  for (const auto& server : config.servers) {
    if (!IceTurnTransportAllowed(server, mode) || server.host.empty() ||
        g_hostname_is_ip_address(server.host.c_str()))
      continue;
    auto [host, inserted] = hosts.try_emplace(server.host);
    if (inserted) host->second = turn_dns::Start(server.host);
  }
  for (const auto& host : hosts) host.second.wait();
  if (!config.Fresh()) return {};
  std::vector<IceServerEndpoint> result;
  // Give every configured URL its first address before adding DNS alternatives.
  // UDP and TCP each occupy one of libnice's eight TURN slots.
  for (size_t address = 0; address < turn_dns::kMaxAddresses &&
                           result.size() < kMaxTurnEndpoints; ++address) {
    for (const auto& endpoint : config.servers) {
      if (!IceTurnTransportAllowed(endpoint, mode) || endpoint.host.empty()) continue;
      const auto host = hosts.find(endpoint.host);
      if (host == hosts.end()) {
        if (address == 0) result.push_back(endpoint);
      } else {
        const auto& addresses = host->second.get();
        if (address >= addresses.size()) continue;
        result.push_back(endpoint);
        result.back().host = addresses[address];
      }
      if (result.size() == kMaxTurnEndpoints) break;
    }
    if (hosts.empty()) break;
  }
  return result;
}

}  // namespace minirtc
#endif
