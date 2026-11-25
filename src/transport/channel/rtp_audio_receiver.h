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

// How one emitted audio frame reached the decoder. Passed explicitly through
// the receiver-to-decoder callback; never encoded in the payload or size
// words. No RTP sequence/timestamp accompanies the frame: the decode pipeline
// keys only on payload bytes and frame size, and the application callback
// never sees them, so they are not part of this interface.
enum class AudioPlayoutKind {
  kNormal,     // packet arrived in time for its slot
  kReordered,  // arrived after a higher sequence, but in time
  kPlc,        // no payload; decoder performs packet-loss concealment
};

class RtpAudioReceiver {
 public:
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

  void SetSendDataFunc(std::function<int(const char*, size_t)> data_send_func);

  void SetOnReceiveData(
      std::function<void(const char*, size_t, AudioPlayoutKind)>
          on_receive_data) {
    on_receive_data_ = on_receive_data;
  }

  // ---- Test hooks (harness/instrumentation only; never used in production)
  // A packet filter invoked at the top of InsertRtpPacket, on the receive
  // thread. Return false to drop the packet (simulates loss). Reordering and
  // stalls are produced by the harness holding and re-injecting packets.
  void SetPacketFilterForTesting(std::function<bool(uint16_t)> filter) {
    packet_filter_for_testing_ = std::move(filter);
  }
  // When true, incoming packets bypass the jitter buffer and are emitted
  // immediately, reproducing upstream pre-jitter-buffer behaviour. Used by
  // the measurement harness to quantify the buffer's value.
  void SetBypassJitterBufferForTesting(bool bypass) {
    bypass_jitter_for_testing_.store(bypass);
  }
  // Test-only emission observer: invoked once per emitted frame IN ADDITION
  // to on_receive_data_, carrying the frame's playout sequence and kind. The
  // measurement harness uses this to correlate each emission back to the exact
  // packet that produced it (for residence/capture-to-endpoint delay), which
  // positional correlation cannot do once reordering or re-anchor drops occur.
  // Never wired in production.
  void SetEmissionObserverForTesting(
      std::function<void(uint16_t sequence, AudioPlayoutKind)> observer) {
    emission_observer_for_testing_ = std::move(observer);
  }
  struct EmissionStats {
    uint64_t emitted_normal = 0;
    uint64_t emitted_reordered = 0;
    uint64_t emitted_plc = 0;
    uint64_t timer_emitted_frames = 0;  // frames emitted with no packet arrival
    uint64_t insert_count = 0;
  };
  EmissionStats GetEmissionStatsForTesting() {
    std::lock_guard lock(playout_control_->mutex);
    return emission_stats_for_testing_;
  }
  // Drop accounting from the jitter buffer, exposed for conservation checks
  // in the measurement harness: every packet handed to InsertRtpPacket is
  // either emitted, still buffered, or dropped for exactly one of these
  // reasons. Bypass mode never populates these (no buffering).
  struct DropStats {
    uint64_t dropped_too_late = 0;
    uint64_t dropped_drain = 0;
    uint64_t dropped_shrink = 0;
    uint64_t converge_drops = 0;
    uint64_t duplicates = 0;
    uint64_t received = 0;
    uint64_t buffered = 0;
  };
  DropStats GetDropStatsForTesting() {
    std::lock_guard lock(playout_control_->mutex);
    const auto& s = jitter_buffer_.GetStats();
    DropStats d;
    d.dropped_too_late = s.dropped_too_late;
    d.dropped_drain = s.dropped_drain;
    d.dropped_shrink = s.dropped_shrink;
    d.converge_drops = s.converge_drops;
    d.duplicates = s.duplicates;
    d.received = s.received;
    d.buffered = uint64_t(jitter_buffer_.BufferedCountForTesting());
    return d;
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
  //
  // THREADING INVARIANT (deadlock freedom): playout_control_->mutex is held
  // across the entire emission chain — jitter pump, opus decode and the
  // application audio callback (PushAudio). ShutdownPlayout() takes the same
  // non-recursive mutex, so it must NEVER run on the thread that emits.
  // This holds because of the strict thread separation in the transport:
  //
  //   * Emission (InsertRtpPacket / PumpDueFrames / the timer tick) runs
  //     exclusively on the IceAgent's dedicated nice_thread GMainContext —
  //     the only thread that ever invokes the chain holding the mutex.
  //   * Teardown (AudioChannelReceive::Destroy -> ShutdownPlayout, and the
  //     destructor) runs exclusively on IceTransportController::Destroy(),
  //     which is invoked from the connection-control path (peer leave,
  //     session teardown), never from inside a media callback.
  //
  // The application audio callback itself (peer_media_callbacks.cpp
  // OnReceiveAudioBuffer -> PushAudio) performs no call that can reach
  // Destroy(): it only feeds the SDL playback stream under the runtime's
  // own audio_delivery_mutex_, and session teardown is always initiated
  // from the control thread, never synchronously from the audio callback.
  // Because no emission-thread frame ever calls Destroy(), and no
  // teardown-thread frame ever emits, the lock ordering is a strict
  // one-directional handoff and cannot deadlock.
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
  std::function<void(const char*, size_t, AudioPlayoutKind)> on_receive_data_ =
      nullptr;
  uint32_t last_complete_frame_ts_ = 0;
  std::function<bool(uint16_t)> packet_filter_for_testing_ = nullptr;
  std::function<void(uint16_t, AudioPlayoutKind)> emission_observer_for_testing_ =
      nullptr;
  std::atomic<bool> bypass_jitter_for_testing_{false};
  EmissionStats emission_stats_for_testing_{};
  // True while inside the packet-arrival pump; timer ticks that emit frames
  // with this false prove the GSource path is doing real work.
  bool pump_from_packet_ = false;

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