/*
 * @Author: DI JUNKUN
 * @Date: 2025-01-03
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_CHANNEL_RECEIVE_H_
#define _VIDEO_CHANNEL_RECEIVE_H_

#include <atomic>
#include <mutex>

#include "clock/system_clock.h"
#include "ice_agent.h"
#include "media_channel.h"
#include "rtp_video_receiver.h"

namespace minirtc {

class VideoChannelReceive : public MediaChannel {
 public:
  VideoChannelReceive();
  VideoChannelReceive(const std::string &channel_name, uint32_t ssrc,
                      uint32_t rtx_ssrc,
                      std::shared_ptr<SystemClock> clock,
                      std::shared_ptr<IceAgent> ice_agent,
                      std::shared_ptr<IOStatistics> ice_io_statistics,
                      std::function<void(std::unique_ptr<ReceivedFrame>)>
                          on_receive_complete_frame);

  virtual ~VideoChannelReceive();

 public:
  void Initialize(rtp::PAYLOAD_TYPE payload_type) override;
  void SetFecEnabled(bool enabled) override { fec_enabled_ = enabled; }
  void Destroy() override;

  void SetAbsoluteSendTimeExtensionId(
      std::optional<uint8_t> extension_id) override;

  int OnReceiveRtpPacket(const char *data, size_t size) override;

  void RequestKeyFrame() override;

  void OnRttUpdate(int64_t rtt_ms) override;
  void OnClockOffset(int64_t offset_us, int64_t rtt_us) override;
  void ResetClockOffset() override;

  /// Returns false while the decode consumer is behind; completed frames stay
  /// queued in that case. Settable before or after Initialize().
  void SetFrameAdmissionFunc(std::function<bool(bool is_keyframe)> frame_admission);
  void NotifyDecodeSlotAvailable();

  /// Disable the adaptive video playout (jitter) buffer on the receiver.
  /// Settable before or after Initialize(); forwards live when the receiver
  /// already exists.
  void SetVideoJitterBufferDisabled(bool disabled) override;

  /// Enable/disable only the EXTRA recurring-gap reserve on this receive
  /// channel. Settable before or after Initialize(); forwards live when the
  /// receiver already exists. Unset leaves the Config/env default in place.
  void SetVideoGapCompensation(bool enabled) override;
  /// Notify playout policy whether the active path is relayed (TURN) or direct.
  void SetRelayPath(bool relay_path) override;
  /// Notify direct-path playout policy of the negotiated video frame rate tier.
  void SetMaxFrameRate(int max_frame_rate) override;

  /// Current playout target delay in ms, or -1 when disabled/no receiver.
  int VideoPlayoutTargetDelayMs() const override;
  int ReceivedVideoFps() const override {
    return rtp_video_receiver_ ? rtp_video_receiver_->ReceivedVideoFps() : -1;
  }

  void OnSenderReport(const SenderReport &sender_report) override {
    if (rtp_video_receiver_) {
      rtp_video_receiver_->OnSenderReport(sender_report);
    }
  }

 private:
  std::string channel_name_;
  uint32_t ssrc_ = 0;
  bool fec_enabled_ = false;
  bool video_jitter_buffer_disabled_ = false;
  uint32_t rtx_ssrc_ = 0;
  std::shared_ptr<IceAgent> ice_agent_ = nullptr;
  std::shared_ptr<IOStatistics> ice_io_statistics_ = nullptr;
  // A decoder callback can wake this channel while Initialize replaces its receiver.
  std::mutex decode_wakeup_mutex_;
  std::unique_ptr<RtpVideoReceiver> rtp_video_receiver_ = nullptr;
  std::optional<uint8_t> abs_send_time_ext_id_;
  std::function<bool(bool is_keyframe)> frame_admission_;
  std::function<void(std::unique_ptr<ReceivedFrame>)>
      on_receive_complete_frame_ = nullptr;
  // -1 follows the receiver's Config/env default; 0/1 is an explicit request.
  std::atomic<int> video_gap_compensation_mode_{-1};
  // -1 unknown until ICE nominates; 0 direct P2P/LAN, 1 TURN relay.
  std::atomic<int> relay_path_state_{-1};
  // 0 unset (receiver defaults to 60 fps); >0 negotiated frame rate tier.
  std::atomic<int> max_frame_rate_{0};

 private:
  std::shared_ptr<SystemClock> clock_;
};
}  // namespace minirtc

#endif
