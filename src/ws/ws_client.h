/*
 * @Author: DI JUNKUN
 * @Date: 2024-09-10
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _WS_CLIENT_H_
#define _WS_CLIENT_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "websocketpp/client.hpp"
#include "websocketpp/common/memory.hpp"
#include "websocketpp/config/asio_client.hpp"
#include "minirtc.h"
#include "direct_connect.h"
#include "socks5_connect.h"
#ifndef NDEBUG
#include "ws_connection_diagnostics.h"
#endif

template<class Config>
class WsProxyEndpoint : public websocketpp::transport::asio::endpoint<Config> {
  using Base = websocketpp::transport::asio::endpoint<Config>;

 public:
  MiniRtcProxyMode proxy_mode = MiniRtcProxyDirect;
  bool bypass_tunnels = false;
  std::string proxy_host;
  int proxy_port = 0;

 protected:
  void async_connect(typename Base::transport_con_ptr connection, websocketpp::uri_ptr target,
                     websocketpp::transport::connect_handler callback) {
    if (bypass_tunnels && proxy_mode == MiniRtcProxyDirect) {
      std::make_shared<minirtc::DirectConnect<typename Base::transport_con_ptr>>(
          std::move(connection), std::move(callback))->Start(std::move(target));
      return;
    }
    if (proxy_mode == MiniRtcProxySocks5) {
      std::make_shared<minirtc::Socks5Connect<typename Base::transport_con_ptr>>(
          std::move(connection), std::move(target), std::move(callback))->Start(proxy_host, proxy_port);
      return;
    }
    Base::async_connect(std::move(connection), std::move(target), std::move(callback));
  }
};

struct WsClientConfig : websocketpp::config::asio_tls_client {
  struct transport_config
      : websocketpp::config::asio_tls_client::transport_config {
    static const long timeout_socket_post_init = 10000;
  };
  using transport_type = WsProxyEndpoint<transport_config>;
};
typedef websocketpp::client<WsClientConfig> client;
typedef websocketpp::lib::shared_ptr<websocketpp::lib::asio::ssl::context>
    ssl_context_ptr;

enum WsStatus {
  WsOpening = 0,
  WsOpened,
  WsConnecting,
  WsFailed,
  WsClosed,
  WsReconnecting,
  WsServerClosed,
  WsTlsCertError
};

namespace minirtc {

class WsClient : public std::enable_shared_from_this<WsClient> {
 public:
  WsClient(std::function<void(const std::string&)> on_receive_msg_cb,
           std::function<void(WsStatus)> on_ws_status_cb);

  ~WsClient();

 public:
  void Shutdown();
  void SetCustomCaCertPath(std::string path) {
    custom_ca_cert_path_ = std::move(path);
  }
  void SetProxy(MiniRtcProxyMode mode, std::string host, int port,
                bool bypass_tunnels = false) {
    bypass_tunnels_ = bypass_tunnels;
    proxy_mode_ = mode;
    proxy_host_ = std::move(host);
    proxy_port_ = port;
  }

  int Connect(const std::string& uri);

  int ReConnect();

  // Reset the backoff ladder and retry now. Used when the user explicitly asks
  // signaling to reconnect instead of waiting out the exponential delay.
  void ForceReconnect();
  // 1 wakes a scheduled retry, 2 probes a stale open transport, 0 reuses
  // the current operation. Never replaces an authenticated connection.
  int ResumeSignal();

  void AsyncReConnect();

  void Close();

  void Send(const std::string& message);

  WsStatus GetStatus();

#ifndef NDEBUG
  uint64_t DiagnosticId() const { return diagnostic_id_; }
  void TraceSignal(const char* event);
#endif

  ssl_context_ptr OnTlsInit(websocketpp::connection_hdl hdl);

  bool OnTlsVerify(bool preverified,
                   websocketpp::lib::asio::ssl::verify_context& ctx);

  void OnOpen(client* c, websocketpp::connection_hdl hdl);

  void OnFail(client* c, websocketpp::connection_hdl hdl);

  void OnClose(client* c, websocketpp::connection_hdl hdl);

  bool OnPing(websocketpp::connection_hdl hdl, std::string msg);

  bool OnPong(websocketpp::connection_hdl hdl, std::string msg);

  void OnMessage(websocketpp::connection_hdl hdl, client::message_ptr msg);

 private:
  static void LogTlsVerificationError(X509_STORE_CTX* store_ctx);

  using Clock = std::chrono::steady_clock;
  struct Callback {
    uint64_t generation;
    Clock::time_point queued;
    size_t bytes;
    std::function<void(WsClient&)> run;
  };
  struct CallbackQueue {
    std::mutex mutex;
    std::condition_variable ready;
    std::deque<Callback> jobs;
    uint64_t generation = 0;
    size_t bytes = 0;
    bool executing = false;
    bool stopping = false;
  };
  void StartCallbacks();
  void InvalidateCallbacks();
  bool QueueCallback(std::function<void(WsClient&)> callback, size_t bytes = 0);
  void RegisterHandlers();

  void StopThreads();

  void RestartPingThread(websocketpp::connection_hdl hdl);

  void PingLoop(websocketpp::connection_hdl hdl);

  void SetStatus(WsStatus status);

  void CleanupPendingThreads();

  void ScheduleReconnect(bool force);
  void StartReconnectLocked(bool force);

 private:
  struct Transport {
    std::shared_ptr<client> endpoint;
    websocketpp::connection_hdl handle;
#ifndef NDEBUG
    std::shared_ptr<WsConnectionDiagnostics> diagnostics;
#endif
  };
  Transport GetTransport();
  std::mutex transport_mutex_;
  // Also owned by the I/O worker until run() returns.
  std::shared_ptr<client> m_endpoint_;
  websocketpp::connection_hdl connection_handle_;
#ifndef NDEBUG
  const uint64_t diagnostic_id_;
  std::atomic<uint64_t> diagnostic_attempt_{0};
  std::shared_ptr<WsConnectionDiagnostics> diagnostics_;
#endif

  std::thread m_thread_;
  std::thread ping_thread_;
  std::thread reconnect_thread_;
  std::vector<std::thread> pending_threads_;
  std::mutex pending_threads_mtx_;
  std::condition_variable reconnect_cv_;
  std::mutex reconnect_mtx_;
  // Protected by reconnect_mtx_. A force request wakes an existing delay but
  // does not start a second connection while the worker is already connecting.
  enum class ReconnectPhase { Idle, Waiting, ReplacingEndpoint, Connecting };
  ReconnectPhase reconnect_phase_ = ReconnectPhase::Idle;
  bool retry_requested_ = false;
  bool reconnect_now_ = false;
  Clock::time_point reconnect_deadline_{};
  std::mutex shutdown_mtx_;

  std::string uri_;
  std::string custom_ca_cert_path_;
  MiniRtcProxyMode proxy_mode_ = MiniRtcProxyDirect;
  bool bypass_tunnels_ = false;
  std::string proxy_host_;
  int proxy_port_ = 0;
  std::shared_ptr<CallbackQueue> callbacks_ = std::make_shared<CallbackQueue>();
  std::thread callback_thread_;
  std::atomic<int64_t> callback_queue_ms_{0}, callback_execution_ms_{0};

  std::atomic<bool> running_{false};
  std::mutex ping_mtx_;
  std::condition_variable cond_var_;

  std::atomic<bool> heartbeat_started_{false};
  unsigned int ping_interval_seconds_ = 3;
  // Protected by ping_mtx_. A resume probe may retire one stale heartbeat.
  std::string pending_ping_payload_;
  uint64_t ping_sequence_ = 0;
  Clock::time_point connection_opened_at_{}, ping_queued_at_{},
      ping_dispatched_at_{};
  Clock::time_point next_heartbeat_report_{};
  int64_t last_pong_rtt_ms_ = 0;
  bool ping_send_failed_ = false, connection_stable_ = false;
  bool probe_requested_ = false, probing_ = false;
  Clock::time_point last_response_{};

  std::atomic<WsStatus> ws_status_{WsStatus::WsClosed};
  std::atomic<bool> shutdown_{false};
  std::atomic<int> reconnect_attempts_{0};
  std::atomic<int> tls_failure_count_{0};
  std::atomic<uint64_t> reconnect_generation_{0};

  std::function<void(const std::string&)> on_receive_msg_ = nullptr;
  std::function<void(WsStatus)> on_ws_status_ = nullptr;
};

}  // namespace minirtc
#endif
