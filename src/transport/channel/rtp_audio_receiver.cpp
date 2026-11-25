#include "rtp_audio_receiver.h"

#define RTCP_RR_INTERVAL 1000

// Frame-size bit signalling in-band FEC on the internal receiver->decoder
// path. Opus packets are at most 1275 bytes, so bit 30 of the size word is
// free for in-process signalling; nothing of it ever reaches the wire.

namespace minirtc {

RtpAudioReceiver::RtpAudioReceiver(
    uint32_t remote_ssrc, std::shared_ptr<SystemClock> clock,
    std::shared_ptr<IOStatistics> io_statistics)
    : io_statistics_(io_statistics),
      clock_(clock),
      remote_ssrc_(remote_ssrc) {
  playout_control_->receiver = this;
}

RtpAudioReceiver::~RtpAudioReceiver() {
  // Tearing the source down here too makes the common channel-Destroy path
  // safe even when ShutdownPlayout() was forgotten; either way the control
  // block detaches the receiver so no tick can touch it afterwards.
  ShutdownPlayout();
}

void RtpAudioReceiver::InsertRtpPacket(RtpPacket& rtp_packet) {
  if (clock_) {
    last_mapped_capture_time_us_.store(rtp_timestamp_mapper_.ToLocalTimeUs(
        rtp_packet.Timestamp(), clock_->CurrentTimeUs()));
  }

  last_recv_bytes_ = (uint32_t)rtp_packet.Size();
  total_rtp_payload_recv_ += (uint32_t)rtp_packet.PayloadSize();
  total_rtp_packets_recv_++;

  if (io_statistics_) {
    io_statistics_->UpdateAudioInboundBytes(last_recv_bytes_);
    io_statistics_->IncrementAudioInboundRtpPacketCount();
    io_statistics_->UpdateAudioPacketLossCount(rtp_packet.SequenceNumber());
  }

  // if (CheckIsTimeSendRR()) {
  //   ReceiverReport rtcp_rr;
  //   RtcpReportBlock report;

  //   // auto duration = std::chrono::system_clock::now().time_since_epoch();
  //   // auto seconds =
  //   // std::chrono::duration_cast<std::chrono::seconds>(duration); uint32_t
  //   // seconds_u32 = static_cast<uint32_t>(
  //   // std::chrono::duration_cast<std::chrono::seconds>(duration).count());

  //   // uint32_t fraction_u32 = static_cast<uint32_t>(
  //   //     std::chrono::duration_cast<std::chrono::nanoseconds>(duration -
  //   //     seconds)
  //   //         .count());

  //   report.source_ssrc = 0x00;
  //   report.fraction_lost = 0;
  //   report.cumulative_lost = 0;
  //   report.extended_high_seq_num = 0;
  //   report.jitter = 0;
  //   report.lsr = 0;
  //   report.dlsr = 0;

  //   rtcp_rr.SetReportBlock(report);

  //   rtcp_rr.Encode();

  //   // SendRtcpRR(rtcp_rr);
  // }

  // Test hook: deterministic impairment injection at the receive seam.
  if (packet_filter_for_testing_ &&
      !packet_filter_for_testing_(rtp_packet.SequenceNumber())) {
    return;  // simulated loss
  }

  {
    std::lock_guard lock(playout_control_->mutex);
    if (!playout_control_->receiver) return;  // shutting down
    ++emission_stats_for_testing_.insert_count;
    if (bypass_jitter_for_testing_.load()) {
      // Upstream behaviour: decode every packet the instant it arrives.
      if (on_receive_data_) {
        on_receive_data_(reinterpret_cast<const char*>(rtp_packet.Payload()),
                         rtp_packet.PayloadSize(), rtp_packet.SequenceNumber(),
                         rtp_packet.Timestamp(), AudioPlayoutKind::kNormal);
        ++emission_stats_for_testing_.emitted_normal;
      }
      return;
    }
    jitter_buffer_.Insert(rtp_packet.SequenceNumber(), rtp_packet.Timestamp(),
                          rtp_packet.Payload(), rtp_packet.PayloadSize(),
                          clock_ ? clock_->CurrentTimeMs() : 0);
    pump_from_packet_ = true;
    PumpLocked();
    pump_from_packet_ = false;
  }
}

void RtpAudioReceiver::SetPlayoutContext(GMainContext* context) {
  std::lock_guard lock(playout_control_->mutex);
  playout_control_->context = context;
}

void RtpAudioReceiver::PumpDueFrames() {
  std::lock_guard lock(playout_control_->mutex);
  if (!playout_control_->receiver) return;
  PumpLocked();
}

void RtpAudioReceiver::ShutdownPlayout() {
  std::lock_guard lock(playout_control_->mutex);
  if (playout_control_->source) {
    g_source_destroy(playout_control_->source);
    g_source_unref(playout_control_->source);
    playout_control_->source = nullptr;
  }
  // Detach before resetting so a concurrent tick observing the null receiver
  // knows the object is gone; the control block itself lives on in any
  // in-flight callback context until GLib destroys it.
  playout_control_->receiver = nullptr;
  playout_control_->context = nullptr;
  jitter_buffer_.Reset();
}

int RtpAudioReceiver::TargetDelayMsForTesting() {
  std::lock_guard lock(playout_control_->mutex);
  return jitter_buffer_.TargetDelayMs();
}

void RtpAudioReceiver::ResetJitterBufferForTesting() {
  std::lock_guard lock(playout_control_->mutex);
  jitter_buffer_.Reset();
}

void RtpAudioReceiver::PumpLocked() {
  if (!on_receive_data_ || !clock_) return;
  const int64_t now_ms = clock_->CurrentTimeMs();
  jitter_buffer_.Pump(now_ms, [this](const AudioJitterBuffer::Frame& frame) {
    AudioPlayoutKind kind = AudioPlayoutKind::kNormal;
    switch (frame.kind) {
      case AudioJitterBuffer::FrameKind::kPlc:
        kind = AudioPlayoutKind::kPlc;
        break;
      case AudioJitterBuffer::FrameKind::kFec:
        kind = AudioPlayoutKind::kFec;
        break;
      case AudioJitterBuffer::FrameKind::kReordered:
        kind = AudioPlayoutKind::kReordered;
        break;
      case AudioJitterBuffer::FrameKind::kNormal:
        break;
    }
    switch (kind) {
      case AudioPlayoutKind::kPlc:
        ++emission_stats_for_testing_.emitted_plc;
        break;
      case AudioPlayoutKind::kFec:
        ++emission_stats_for_testing_.emitted_fec;
        break;
      case AudioPlayoutKind::kReordered:
        ++emission_stats_for_testing_.emitted_reordered;
        break;
      case AudioPlayoutKind::kNormal:
        ++emission_stats_for_testing_.emitted_normal;
        break;
    }
    if (!pump_from_packet_) {
      ++emission_stats_for_testing_.timer_emitted_frames;
    }
    on_receive_data_(reinterpret_cast<const char*>(frame.payload),
                     frame.payload_size, frame.sequence, frame.timestamp,
                     kind);
  });
  UpdatePlayoutTimerLocked();
}

void RtpAudioReceiver::UpdatePlayoutTimerLocked() {
  if (!playout_control_->context || !jitter_buffer_.Active() || !clock_) {
    return;
  }

  const int64_t wait_ms =
      jitter_buffer_.DeadlineMs() - clock_->CurrentTimeMs();

  if (playout_control_->source) {
    // One-shot semantics with a fresh deadline: reprogramming in place is
    // cheaper than churning sources and keeps ordering with in-flight ticks.
    g_source_set_ready_time(
        playout_control_->source,
        g_get_monotonic_time() + (wait_ms > 0 ? wait_ms * 1000 : 0));
    return;
  }

  // The callback context owns a reference to the control block, so the block
  // stays alive until GLib destroys the source even if the receiver is
  // destroyed in the meantime; the tick re-checks the detached receiver.
  auto* timer_context = new std::pair<RtpAudioReceiver*,
                                      std::shared_ptr<PlayoutControl>>(
      this, playout_control_);
  GSource* source = g_timeout_source_new(
      static_cast<guint>(wait_ms > 0 ? wait_ms : 0));
  g_source_set_callback(source, &RtpAudioReceiver::PlayoutTimerTick,
                        timer_context,
                        &RtpAudioReceiver::DestroyPlayoutTimerContext);
  g_source_attach(source, playout_control_->context);
  playout_control_->source = source;
  // The reference is owned by the control block; the context holds its own
  // while attached, so nothing is released here.
}

gboolean RtpAudioReceiver::PlayoutTimerTick(gpointer data) {
  auto* timer_context = static_cast<
      std::pair<RtpAudioReceiver*, std::shared_ptr<PlayoutControl>>*>(data);
  std::shared_ptr<PlayoutControl> control = timer_context->second;
  std::lock_guard lock(control->mutex);
  // The one-shot source is consumed by this dispatch regardless of outcome.
  control->source = nullptr;
  RtpAudioReceiver* self = control->receiver;
  if (self) {
    self->PumpLocked();
  }
  return G_SOURCE_REMOVE;
}

void RtpAudioReceiver::DestroyPlayoutTimerContext(gpointer data) {
  delete static_cast<
      std::pair<RtpAudioReceiver*, std::shared_ptr<PlayoutControl>>*>(data);
}

void RtpAudioReceiver::OnSenderReport(const SenderReport& sender_report) {
  if (!clock_ || sender_report.SenderSsrc() != remote_ssrc_ ||
      sender_report.NtpTimestamp() == 0) {
    return;
  }

  rtp_timestamp_mapper_.UpdateFromSenderReport(
      sender_report.Timestamp(),
      clock_->NtpToMonotonicTimeUs(sender_report.NtpTimestamp()));
  last_sr_ = sender_report.CompactNtpTimestamp();
  last_sender_report_arrival_ntp_ =
      SystemClock::CompactNtp(clock_->CurrentNtpTime());
}

void RtpAudioReceiver::SetSendDataFunc(
    std::function<int(const char*, size_t)> data_send_func) {
  data_send_func_ = data_send_func;
}

int RtpAudioReceiver::SendRtcpRR(ReceiverReport& rtcp_rr) {
  if (!data_send_func_) {
    LOG_ERROR("data_send_func_ is nullptr");
    return -1;
  }

  if (data_send_func_((const char*)rtcp_rr.Buffer(), rtcp_rr.Size())) {
    LOG_ERROR("Send RR failed");
    return -1;
  }

  // LOG_ERROR("Send RR");

  return 0;
}

bool RtpAudioReceiver::CheckIsTimeSendRR() {
  uint32_t now_ts = static_cast<uint32_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());

  if (now_ts - last_send_rtcp_rr_packet_ts_ >= RTCP_RR_INTERVAL) {
    last_send_rtcp_rr_packet_ts_ = now_ts;
    return true;
  } else {
    return false;
  }
}
}  // namespace minirtc