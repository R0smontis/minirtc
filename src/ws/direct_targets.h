#pragma once

#include <algorithm>
#include <chrono>
#include <utility>
#include <vector>

#include <asio/cancel_after.hpp>
#include <asio/ip/tcp.hpp>

#include "direct_route.h"

namespace minirtc::route {

// asio::async_connect on a sequence reopens the socket internally. Scope each
// newly opened socket before connecting it, including every fallback address.
class DirectTargets {
  using Tcp = asio::ip::tcp;

 public:
  explicit DirectTargets(const Tcp::resolver::results_type& results)
      : interfaces_(Enumerate()) {
    for (const auto& result : results) targets_.push_back(result.endpoint());
    // Respect the resolver's first choice, but try the other family second.
    // A host may have IPv6 on the LAN and no usable IPv6 Internet route.
    if (targets_.size() > 2) {
      const auto other = std::find_if(targets_.begin() + 1, targets_.end(),
          [first = targets_.front().protocol()](const Tcp::endpoint& ep) {
            return ep.protocol() != first;
          });
      if (other != targets_.end()) std::rotate(targets_.begin() + 1, other, other + 1);
    }
  }

  bool HasNext() const { return next_ < targets_.size(); }

  bool OpenNext(Tcp::socket& socket, Tcp::endpoint& endpoint, asio::error_code& error) {
    while (HasNext()) {
      endpoint = targets_[next_++];
      asio::error_code ignored;
      socket.close(ignored);
      socket.open(endpoint.protocol(), error);
      if (error) continue;
      if (PrepareTcp(interfaces_, socket.native_handle(), endpoint.data(), endpoint.size()))
        return true;
      socket.close(ignored);
      error = asio::error::network_unreachable;
    }
    if (!error) error = asio::error::host_not_found;
    return false;
  }

  // Both callers run on a strand (or a single-threaded context) and own an
  // overall deadline. Only limit this attempt if there is an alternative.
  template <class Handler>
  void Connect(Tcp::socket& socket, const Tcp::endpoint& endpoint, Handler handler) const {
    if (HasNext()) {
      socket.async_connect(endpoint, asio::cancel_after(std::chrono::milliseconds(1500),
                                                       std::move(handler)));
    } else {
      socket.async_connect(endpoint, std::move(handler));
    }
  }

 private:
  std::vector<Tcp::endpoint> targets_;
  size_t next_ = 0;
  Interfaces interfaces_;
};

}  // namespace minirtc::route
