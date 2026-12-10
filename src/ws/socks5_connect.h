#ifndef MINIRTC_SOCKS5_CONNECT_H_
#define MINIRTC_SOCKS5_CONNECT_H_

#include <array>
#include <utility>
#include <vector>

#include <websocketpp/transport/asio/endpoint.hpp>

namespace minirtc {
namespace net = websocketpp::lib::asio;

// Negotiate an unauthenticated SOCKS5 CONNECT on the WebSocket's own socket.
// No target traffic is read by this layer; WebSocket++ starts TLS on the
// resulting stream with the original authority and certificate identity.
template<class Connection>
class Socks5Connect : public std::enable_shared_from_this<Socks5Connect<Connection>> {
 public:
  using Handler = websocketpp::transport::connect_handler;
  using Error = net::error_code;

  Socks5Connect(Connection connection, websocketpp::uri_ptr target, Handler handler)
      : connection_(std::move(connection)), socket_(connection_->get_next_layer()),
        resolver_(socket_.get_executor()), timer_(socket_.get_executor()),
        complete_(std::move(handler)) {
    connection_->set_uri(target);
    auto host = target->get_host();
    if (host.size() > 2 && host.front() == '[' && host.back() == ']')
      host = host.substr(1, host.size() - 2);
    if (host.empty() || host.size() > 255) return;
    Error error;
    const auto address = net::ip::make_address(host, error);
    request_ = {5, 1, 0};
    if (!error && address.is_v4()) {
      request_.push_back(1);
      const auto bytes = address.to_v4().to_bytes();
      request_.insert(request_.end(), bytes.begin(), bytes.end());
    } else if (!error && address.is_v6()) {
      request_.push_back(4);
      const auto bytes = address.to_v6().to_bytes();
      request_.insert(request_.end(), bytes.begin(), bytes.end());
    } else {
      request_.push_back(3);
      request_.push_back(static_cast<unsigned char>(host.size()));
      request_.insert(request_.end(), host.begin(), host.end());
    }
    request_.push_back(static_cast<unsigned char>(target->get_port() >> 8));
    request_.push_back(static_cast<unsigned char>(target->get_port() & 255));
  }

  void Start(std::string host, int port) {
    // Brackets delimit an IPv6 URI authority; the TCP resolver expects the literal.
    if (host.size() > 2 && host.front() == '[' && host.back() == ']')
      host = host.substr(1, host.size() - 2);
    const auto self = this->shared_from_this();
    net::post(*connection_->get_strand(), [self, host = std::move(host), port] {
      if (self->request_.empty()) {
        self->Finish(false);
        return;
      }
      self->timer_.expires_after(std::chrono::seconds(8));
      self->timer_.async_wait(self->Bound([self](Error error) {
        if (!error) self->Finish(false);
      }));
      self->resolver_.async_resolve(host, std::to_string(port), self->Bound(
          [self](Error error, const net::ip::tcp::resolver::results_type& results) {
            if (!self->Advance(error)) return;
            net::async_connect(self->socket_, results, self->Bound(
                [self](Error ec, const net::ip::tcp::endpoint&) {
                  if (self->Advance(ec)) self->Greet();
                }));
          }));
    });
  }

 private:
  template<class F> auto Bound(F&& f) {
    return net::bind_executor(*connection_->get_strand(), std::forward<F>(f));
  }

  bool Advance(Error error) {
    if (!complete_) return false;
    if (!error) return true;
    Finish(false);
    return false;
  }

  void Finish(bool ok) {
    if (!complete_) return;
    auto callback = std::exchange(complete_, {});
    timer_.cancel();
    if (!ok) {
      resolver_.cancel();
      Error ignored;
      socket_.close(ignored);
    }
    callback(ok ? websocketpp::lib::error_code{} : websocketpp::transport::asio::error::make_error_code(
        websocketpp::transport::asio::error::proxy_failed));
  }

  template<class F> void Read(size_t size, F next) {
    const auto self = this->shared_from_this();
    net::async_read(socket_, net::buffer(reply_.data(), size), Bound(
        [self, next = std::move(next)](Error ec, size_t) {
          if (self->Advance(ec)) next();
        }));
  }

  void Greet() {
    static constexpr unsigned char greeting[] = {5, 1, 0};
    const auto self = this->shared_from_this();
    net::async_write(socket_, net::buffer(greeting), Bound([self](Error ec, size_t) {
      if (!self->Advance(ec)) return;
      self->Read(2, [self] {
        if (self->reply_[0] != 5 || self->reply_[1] != 0) self->Finish(false);
        else self->Request();
      });
    }));
  }

  void Request() {
    const auto self = this->shared_from_this();
    net::async_write(socket_, net::buffer(request_), Bound([self](Error ec, size_t) {
      if (!self->Advance(ec)) return;
      self->Read(4, [self] {
        if (self->reply_[0] != 5 || self->reply_[1] != 0 || self->reply_[2] != 0) {
          self->Finish(false);
          return;
        }
        switch (self->reply_[3]) {
          case 1: self->Read(6, [self] { self->Finish(true); }); break;
          case 4: self->Read(18, [self] { self->Finish(true); }); break;
          case 3: self->Read(1, [self] {
            self->Read(self->reply_[0] + 2, [self] { self->Finish(true); });
          }); break;
          default: self->Finish(false); break;
        }
      });
    }));
  }

  Connection connection_;
  net::ip::tcp::socket& socket_;
  net::ip::tcp::resolver resolver_;
  net::steady_timer timer_;
  Handler complete_;
  std::vector<unsigned char> request_;
  std::array<unsigned char, 257> reply_{};
};

}  // namespace minirtc
#endif
