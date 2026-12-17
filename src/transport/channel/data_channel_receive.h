/*
 * @Author: DI JUNKUN
 * @Date: 2025-01-03
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _DATA_CHANNEL_RECEIVE_H_
#define _DATA_CHANNEL_RECEIVE_H_

#include <mutex>

#include "ice_agent.h"
#include "ikcp.h"
#include "media_channel.h"
#include "rtp_data_receiver.h"
#include "rtp_data_sender.h"
#include "rtp_packetizer.h"
#include "thread_base.h"

namespace minirtc {

// Internal timer class to periodically update KCP (receive side).
//
// Like the send-side timer, this wake-up is deadline-driven: it consults
// ikcp_check() through ProcessDelayHintMs so retransmissions and ACK-related
// bookkeeping fire within ~1 ms of their scheduled time instead of up to one
// coarse 10 ms period late. The 10 ms period remains only as a backstop.
class KcpUpdateTimerReceive : public ThreadBase {
 public:
  KcpUpdateTimerReceive(ikcpcb* kcp, std::mutex& kcp_mutex,
                        const std::string& channel_name,
                        std::function<void()> on_update_callback)
      : kcp_(kcp),
        kcp_mutex_(kcp_mutex),
        channel_name_(channel_name),
        on_update_callback_(on_update_callback) {
    SetPeriod(std::chrono::milliseconds(10));  // backstop poll interval
    SetThreadName("KcpUpdateRecv-" + channel_name);
  }

  bool Process() override {
    if (!kcp_) {
      return false;  // Stop timer if KCP is destroyed
    }

    // Use monotonic clock for KCP
    uint32_t now = GetCurrentTimeMs();

    // Lock KCP operations for thread safety
    {
      std::lock_guard<std::mutex> lock(kcp_mutex_);

      // Use ikcp_check to avoid unnecessary updates
      uint32_t next_update = ikcp_check(kcp_, now);
      if (now >= next_update) {
        ikcp_update(kcp_, now);
      }
    }

    // Always try to receive data, even if update wasn't needed
    // Callback will handle its own locking
    if (on_update_callback_) {
      on_update_callback_();
    }

    return true;
  }

  // Report milliseconds until KCP next needs servicing so the run loop wakes
  // at the retransmission deadline instead of waiting out the full period.
  int64_t ProcessDelayHintMs() const override {
    ikcpcb* kcp = kcp_;
    if (!kcp) {
      return -1;
    }
    // Never block the run loop on KCP work in progress elsewhere: if the
    // mutex is contended, fall back to the plain period for this pass. The
    // deadline is re-evaluated on the next pass.
    std::unique_lock<std::mutex> lock(kcp_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
      return -1;
    }
    uint32_t now = GetCurrentTimeMs();
    uint32_t next_update = ikcp_check(kcp, now);
    if (next_update <= now) {
      return 0;
    }
    return static_cast<int64_t>(next_update - now);
  }

 private:
  static uint32_t GetCurrentTimeMs() {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch())
            .count());
  }

  ikcpcb* kcp_;
  std::mutex& kcp_mutex_;
  std::string channel_name_;
  std::function<void()> on_update_callback_;
};

class DataChannelReceive : public MediaChannel {
 public:
  DataChannelReceive();
  DataChannelReceive(const std::string& channel_name, uint32_t ssrc,
                     std::shared_ptr<IceAgent> ice_agent,
                     std::shared_ptr<IOStatistics> ice_io_statistics,
                     std::function<void(const char*, size_t)> on_receive_data,
                     bool use_reliable = false);
  virtual ~DataChannelReceive();

 public:
  void Initialize(rtp::PAYLOAD_TYPE payload_type);
  void Destroy();

  int OnReceiveRtpPacket(const char* data, size_t size);

  void OnSenderReport(const SenderReport& sender_report) {
    if (rtp_data_receiver_) {
      rtp_data_receiver_->OnSenderReport(sender_report);
    }
  }

 private:
  std::string channel_name_;
  uint32_t ssrc_ = 0;
  bool use_reliable_ = false;
  std::shared_ptr<IceAgent> ice_agent_ = nullptr;
  std::shared_ptr<IOStatistics> ice_io_statistics_ = nullptr;
  std::unique_ptr<RtpDataReceiver> rtp_data_receiver_ = nullptr;
  std::unique_ptr<RtpPacketizer> rtp_packetizer_ = nullptr;
  std::unique_ptr<RtpDataSender> rtp_data_sender_ = nullptr;
  std::function<void(const char*, size_t)> on_receive_data_ = nullptr;
  ikcpcb* kcp_ = nullptr;
  bool bulk_channel_ = false;
  uint32_t bulk_ack_packets_ = 0;
  std::mutex kcp_mutex_;  // Protects all KCP operations
  std::unique_ptr<KcpUpdateTimerReceive> kcp_update_timer_ = nullptr;

 private:
  bool InitKcp();
  int OnKcpOutput(const char* data, int len);
  static int KcpOutputCallback(const char* buf, int len, ikcpcb* kcp,
                               void* user);

  void TryReceiveKcpData();
};
}  // namespace minirtc

#endif