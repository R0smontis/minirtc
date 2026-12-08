#include "video_channel_receive.h"

#include "log.h"
#include "rtp_packet.h"

namespace minirtc {

VideoChannelReceive::VideoChannelReceive() {}

VideoChannelReceive::VideoChannelReceive(
    const std::string& channel_name, uint32_t ssrc, uint32_t rtx_ssrc,
    std::shared_ptr<SystemClock> clock, std::shared_ptr<IceAgent> ice_agent,
    std::shared_ptr<IOStatistics> ice_io_statistics,
    std::function<void(std::unique_ptr<ReceivedFrame>)>
        on_receive_complete_frame)
    : channel_name_(channel_name),
      ssrc_(ssrc),
      rtx_ssrc_(rtx_ssrc),
      ice_agent_(ice_agent),
      ice_io_statistics_(ice_io_statistics),
      on_receive_complete_frame_(on_receive_complete_frame),
      clock_(clock) {}

VideoChannelReceive::~VideoChannelReceive() {}

void VideoChannelReceive::Initialize(rtp::PAYLOAD_TYPE payload_type) {
  auto receiver = std::make_unique<RtpVideoReceiver>(clock_, ice_io_statistics_);
  {
    std::lock_guard lock(decode_wakeup_mutex_);
    receiver.swap(rtp_video_receiver_);
  }
  // Joining the previous RTP thread must not block its last decode notification.
  receiver.reset();
  rtp_video_receiver_->SetLogContext(channel_name_);
  rtp_video_receiver_->SetMediaConfig(ssrc_, rtx_ssrc_, payload_type);
  rtp_video_receiver_->SetFecEnabled(fec_enabled_);
  rtp_video_receiver_->SetAbsoluteSendTimeExtensionId(
      abs_send_time_ext_id_);
  rtp_video_receiver_->SetOnReceiveCompleteFrame(
      [this](std::unique_ptr<ReceivedFrame> received_frame) -> void {
        on_receive_complete_frame_(std::move(received_frame));
      });
  rtp_video_receiver_->SetFrameAdmissionFunc(frame_admission_);
  rtp_video_receiver_->SetVideoJitterBufferDisabled(
      video_jitter_buffer_disabled_);
  const int gap_compensation_mode =
      video_gap_compensation_mode_.load(std::memory_order_relaxed);
  if (gap_compensation_mode >= 0) {
    rtp_video_receiver_->SetVideoGapCompensationEnabled(
        gap_compensation_mode != 0);
  }
  const int relay_path_state =
      relay_path_state_.load(std::memory_order_relaxed);
  if (relay_path_state >= 0) {
    rtp_video_receiver_->SetRelayPath(relay_path_state != 0);
  }
  const int max_frame_rate = max_frame_rate_.load(std::memory_order_relaxed);
  if (max_frame_rate > 0) {
    rtp_video_receiver_->SetMaxFrameRate(max_frame_rate);
  }

  rtp_video_receiver_->SetSendDataFunc([this](const char* data,
                                              size_t size) -> int {
    if (!ice_agent_) {
      LOG_ERROR("ice_agent_ is nullptr");
      return -1;
    }

    auto ice_state = ice_agent_->GetIceState();

    if (ICE_STATE_NULLPTR == ice_state || ICE_STATE_DESTROYED == ice_state) {
      LOG_ERROR("Ice is not connected, state = [{}]", (int)ice_state);
      return -2;
    }

    ice_io_statistics_->UpdateVideoOutboundBytes((uint32_t)size);
    return ice_agent_->Send(data, size);
  });

  rtp_video_receiver_->Start();
}

void VideoChannelReceive::SetAbsoluteSendTimeExtensionId(
    std::optional<uint8_t> extension_id) {
  abs_send_time_ext_id_ = extension_id;
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetAbsoluteSendTimeExtensionId(extension_id);
  }
}

void VideoChannelReceive::SetFrameAdmissionFunc(
    std::function<bool(bool is_keyframe)> frame_admission) {
  frame_admission_ = std::move(frame_admission);
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetFrameAdmissionFunc(frame_admission_);
  }
}

void VideoChannelReceive::NotifyDecodeSlotAvailable() {
  std::lock_guard lock(decode_wakeup_mutex_);
  if (rtp_video_receiver_) rtp_video_receiver_->NotifyDecodeSlotAvailable();
}

void VideoChannelReceive::SetVideoJitterBufferDisabled(bool disabled) {
  video_jitter_buffer_disabled_ = disabled;
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetVideoJitterBufferDisabled(disabled);
  }
}

void VideoChannelReceive::SetVideoGapCompensation(bool enabled) {
  video_gap_compensation_mode_.store(enabled ? 1 : 0,
                                     std::memory_order_relaxed);
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetVideoGapCompensationEnabled(enabled);
  }
}

void VideoChannelReceive::SetRelayPath(bool relay_path) {
  relay_path_state_.store(relay_path ? 1 : 0, std::memory_order_relaxed);
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetRelayPath(relay_path);
  }
}
void VideoChannelReceive::SetMaxFrameRate(int max_frame_rate) {
  if (max_frame_rate <= 0) return;
  max_frame_rate_.store(max_frame_rate, std::memory_order_relaxed);
  if (rtp_video_receiver_) {
    rtp_video_receiver_->SetMaxFrameRate(max_frame_rate);
  }
}


int VideoChannelReceive::VideoPlayoutTargetDelayMs() const {
  if (!rtp_video_receiver_) return -1;
  return rtp_video_receiver_->VideoPlayoutTargetDelayMs();
}

void VideoChannelReceive::Destroy() {
  if (rtp_video_receiver_) {
    rtp_video_receiver_->StopRtcp();
    rtp_video_receiver_->Stop();
  }
}

int VideoChannelReceive::OnReceiveRtpPacket(const char* data, size_t size) {
  if (rtp_video_receiver_) {
    if (size < kFixedHeaderSize) {
      LOG_ERROR("Received RTP packet is too small, size={}", size);
      return -1;
    }
    RtpPacket rtp_packet;
    if (!rtp_packet.Build((uint8_t*)data, (uint32_t)size)) {
      return -1;
    }
    rtp_video_receiver_->InsertRtpPacket(rtp_packet);
  }

  return 0;
}

void VideoChannelReceive::RequestKeyFrame() {
  if (rtp_video_receiver_) {
    rtp_video_receiver_->RequestKeyFrame();
  }
}

void VideoChannelReceive::OnRttUpdate(int64_t rtt_ms) {
  if (rtp_video_receiver_) {
    rtp_video_receiver_->OnRttUpdate(rtt_ms);
  }
}

void VideoChannelReceive::OnClockOffset(int64_t offset_us, int64_t rtt_us) {
  if (rtp_video_receiver_)
    rtp_video_receiver_->OnClockOffset(offset_us, rtt_us);
}

void VideoChannelReceive::ResetClockOffset() {
  if (rtp_video_receiver_) rtp_video_receiver_->ResetClockOffset();
}
}  // namespace minirtc
