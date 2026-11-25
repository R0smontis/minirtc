/*
 * @Author: DI JUNKUN
 * @Date: 2023-11-24
 * Copyright (c) 2023 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _RTP_AUDIO_RECEIVER_H_
#define _RTP_AUDIO_RECEIVER_H_

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>

#include "audio_jitter_buffer.h"
#include "clock/system_clock.h"
#include "glib.h"
#include "io_statistics.h"
#include "receiver_report.h"
#include "rtp_packet.h"
#include "rtp_timestamp.h"
#include "sender_report.h"

namespace minirtc {

class RtpAudioReceiver {
 public:
  RtpAudioReceiver();
  RtpAudioReceiver(uint32_t remote_ssrc, std::shared_ptr<SystemClock> clock,
                   std::shared_ptr<IOStatistics> io_statistics);
  ~RtpAudioReceiver();

 public:
  void InsertRtpPacket(RtpPacket& rtp_packet);

  // Provide the main context of the owning IceAgent's receive thread. The
  // playout wake timer is attached there, so timer ticks and packet inserts
  // are serialized on the same thread in production.
  void SetPlayoutContext(GMainContext* context);

  // Emit every frame whose playout deadline has passed. Production runs this
  // on the receive thread via the wake timer.
  void PumpDueFrames();
  // Tear down the playout timer and reset the jitter buffer. Must be called
  // before destruction whenever SetPlayoutContext() was used, and always
  // before the owning IceAgent's context is destroyed.
  void ShutdownPlayout();
  int TargetDelayMsForTesting();
  void ResetJitterBufferForTesting();

  void SetSendDataFunc(std::function<int(const char*, size_t)> data_send_func);

  void SetOnReceiveData(
      std::function<void(const char*, size_t, uint16_t, uint32_t)>
          on_receive_data) {
    on_receive_data_ = on_receive_data;
  }
  uint32_t GetSsrc() { return ssrc_; }
  uint32_t GetRemoteSsrc() { return remote_ssrc_; }

  void OnSenderReport(const SenderReport& sender_report);

 private:
  bool CheckIsTimeSendRR();
  int SendRtcpRR(ReceiverReport& rtcp_rr);
  void PumpLocked();
  void UpdatePlayoutTimerLocked();
  static gboolean PlayoutTimerTick(gpointer data);
  static void DestroyPlayoutTimerContext(gpointer data);

  // Control block shared with in-flight GSource callbacks. The receiver
  // holds a strong reference; the GLib callback context holds another, so
  // the block outlives the receiver itself whenever a source is still
  // attached. All fields are guarded by mutex.
  struct PlayoutControl {
    std::mutex mutex;
    // Cleared by ShutdownPlayout(); initialized to the owning receiver in
    // its constructor, so timer ticks never fire for a dying object.
    RtpAudioReceiver* receiver = nullptr;
    GMainContext* context = nullptr;  // not owned
    GSource* source = nullptr;        // non-null while attached
  };

 private:
  // Jitter buffer operations are serialized by playout_control_->mutex (see
  // InsertRtpPacket/PumpDueFrames); the buffer itself is never touched
  // outside that lock.
  AudioJitterBuffer jitter_buffer_;
  std::shared_ptr<PlayoutControl> playout_control_ =
      std::make_shared<PlayoutControl>();

 private:
  std::function<void(const char*, size_t, uint16_t, uint32_t)>
      on_receive_data_ = nullptr;
  uint32_t last_complete_frame_ts_ = 0;

 private:
  std::shared_ptr<IOStatistics> io_statistics_ = nullptr;
  std::shared_ptr<SystemClock> clock_ = nullptr;
  RtpTimestampMapper rtp_timestamp_mapper_{48'000};
  std::atomic<int64_t> last_mapped_capture_time_us_{0};
  uint32_t last_recv_bytes_ = 0;
  uint32_t total_rtp_payload_recv_ = 0;
  uint32_t total_rtp_packets_recv_ = 0;
  uint32_t last_send_rtcp_rr_packet_ts_ = 0;
  std::function<int(const char*, size_t)> data_send_func_ = nullptr;

  uint32_t ssrc_ = 0;
  uint32_t remote_ssrc_ = 0;

  uint32_t last_sr_ = 0;
  uint32_t last_sender_report_arrival_ntp_ = 0;
  uint32_t last_delay_ = 0;
};
}  // namespace minirtc

#endif