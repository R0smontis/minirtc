#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <utility>

#include <websocketpp/transport/asio/endpoint.hpp>

#include "direct_targets.h"

namespace minirtc {

// WebSocket++ still owns TLS, SNI, certificate validation and the handshake.
template <class Connection>
class DirectConnect : public std::enable_shared_from_this<DirectConnect<Connection>> {
  using Tcp = websocketpp::lib::asio::ip::tcp;
  using Error = websocketpp::lib::asio::error_code;
  using Handler = websocketpp::transport::connect_handler;

 public:
  DirectConnect(Connection connection, Handler callback)
      : connection_(std::move(connection)), socket_(connection_->get_next_layer()),
        resolver_(socket_.get_executor()), timer_(socket_.get_executor()),
        complete_(std::move(callback)) {}

  void Start(websocketpp::uri_ptr target) {
    connection_->set_uri(target);
    const auto self = this->shared_from_this();
    websocketpp::lib::asio::post(*connection_->get_strand(), [self, target] {
      self->timer_.expires_after(std::chrono::seconds(8));
      self->timer_.async_wait(self->Bound([self](Error error) {
        if (!error) self->Finish(websocketpp::lib::asio::error::timed_out);
      }));
      self->resolver_.async_resolve(target->get_host(), std::to_string(target->get_port()),
          self->Bound([self](Error error, const Tcp::resolver::results_type& results) {
            if (!self->complete_) return;
            if (error) return self->Finish(error);
            self->targets_.emplace(results);
            self->Next(websocketpp::lib::asio::error::network_unreachable);
          }));
    });
  }

 private:
  template <class F>
  auto Bound(F&& task) {
    return websocketpp::lib::asio::bind_executor(*connection_->get_strand(), std::forward<F>(task));
  }

  void Next(Error error) {
    if (!complete_) return;
    Tcp::endpoint endpoint;
    if (!targets_->OpenNext(socket_, endpoint, error)) return Finish(error);
    targets_->Connect(socket_, endpoint, Bound([self = this->shared_from_this()](Error result) {
      if (!self->complete_) return;
      if (result && self->targets_->HasNext()) return self->Next(result);
      self->Finish(result);
    }));
  }

  void Finish(Error error) {
    if (!complete_) return;
    auto callback = std::exchange(complete_, {});
    timer_.cancel();
    if (error) {
      resolver_.cancel();
      Error ignored;
      socket_.close(ignored);
    }
    callback(error);
  }

  Connection connection_;
  Tcp::socket& socket_;
  Tcp::resolver resolver_;
  websocketpp::lib::asio::steady_timer timer_;
  Handler complete_;
  std::optional<route::DirectTargets> targets_;
};

}  // namespace minirtc
