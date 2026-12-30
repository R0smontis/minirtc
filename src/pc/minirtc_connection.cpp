#include "minirtc_connection.h"

#include <algorithm>
#include <utility>

#include "log.h"
#include "video_encoder_factory.h"
#include "video_decoder_factory.h"
#include "nlohmann/json.hpp"
#if defined(__ANDROID__)
#include "mediacodec/android_codec_support.h"
#endif

namespace minirtc {

using nlohmann::json;

MiniRtcConnection::MiniRtcConnection(std::shared_ptr<SystemClock> clock,
                                     std::shared_ptr<SignalSender> ws,
                                     const ConnectionInfo& info,
                                     const MediaStreamIds& media_stream_ids,
                                     const ConnectionCallbacks& callbacks)
    : clock_(clock),
      ws_(ws),
      info_(info),
      media_stream_ids_(media_stream_ids),
      callbacks_(callbacks) {
  // The encoded-frame callback promises H.264 Annex B to its consumer.
  // Direct peers register local send tracks and decoded-frame sinks separately.
  // Managed sessions can acquire either role after this connection is created.
  const bool managed = !info_.direct_policy.enabled();
  [[maybe_unused]] const bool sends = managed || !media_stream_ids_.video.empty();
  const bool receives = managed || callbacks_.on_receive_video_frame;
#if defined(__ANDROID__)
  // The embedding Android host opts in only after checking a hardware HEVC
  // Main Surface encoder. The internal raw encoder still only accepts AVC.
  // An identity peer can also have receive callbacks registered.
  const bool host = !media_stream_ids_.video.empty();
  if (host) video_payload_types_ = {rtp::H264};
  const bool offer_hevc = host
      ? info_.hardware_acceleration && info_.video_codec == MiniRtcVideoCodec::H265
      : receives;
  if (offer_hevc && !callbacks_.on_receive_encoded_video &&
      (!callbacks_.on_receive_video_frame ||
       !FindAndroidCodecs(VideoCodecType::H265, false).empty() ||
       !FindAndroidCodecs(VideoCodecType::H265, false, 0, 0, true).empty())) {
    video_payload_types_.push_back(rtp::H265);
    if (info_.video_codec == MiniRtcVideoCodec::H265) preferred_video_pt_ = rtp::H265;
  }
#else
  const bool true_color = info_.video_chroma_format == MiniRtcVideoChromaFormat::Yuv444 &&
      (!sends || MiniRtcCanEncodeHevc444()) && (!receives || MiniRtcCanDecodeHevc444());
  if (!true_color) info_.video_chroma_format = MiniRtcVideoChromaFormat::Yuv420;
  if (!callbacks_.on_receive_encoded_video && (sends || receives) &&
      (true_color || (info_.hardware_acceleration &&
       (!sends || VideoEncoderFactory::CheckIsHardwareAccelerationSupported(VideoCodecType::H265)) &&
       (!receives || VideoDecoderFactory::CheckIsHardwareAccelerationSupported(VideoCodecType::H265))))) {
    video_payload_types_.push_back(rtp::H265);
    if (info_.video_codec == MiniRtcVideoCodec::H265) preferred_video_pt_ = rtp::H265;
  }
#endif
  if (info_.video_codec == MiniRtcVideoCodec::AV1 &&
      std::find(video_payload_types_.begin(), video_payload_types_.end(), rtp::AV1) !=
          video_payload_types_.end()) preferred_video_pt_ = rtp::AV1;
}

MiniRtcConnection::~MiniRtcConnection() {}

int MiniRtcConnection::Init() {
  on_ice_status_change_ = [this](std::string ice_status,
                                 const std::string& user_id) {
    if (info_.direct_policy.enabled() && ice_status == "ready") return;
    if ("connecting" == ice_status) {
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionConnecting,
                                      user_id.data(), user_id.size(),
                                      callbacks_.user_data);
    } else if ("gathering" == ice_status) {
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionGathering,
                                      user_id.data(), user_id.size(),
                                      callbacks_.user_data);
    } else if ("disconnected" == ice_status) {
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionDisconnected,
                                      user_id.data(), user_id.size(),
                                      callbacks_.user_data);
    } else if ("connected" == ice_status) {
      // std::string transmission_id = std::string(user_id, user_id_size);
      // is_ice_transport_ready_ = true;
      // callbacks_.on_connection_status(MiniRtcConnectionStatus::Connected,
      // user_id.data(),
      //                       user_id.size(), callbacks_.user_data);
      // b_force_i_frame_ = true;
      LOG_INFO("Ice connected");
    } else if ("ready" == ice_status || "secure_ready" == ice_status) {
      is_ice_transport_ready_ = true;
      b_force_i_frame_ = true;
      LOG_INFO("Ice ready");
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionConnected,
                                      user_id.data(), user_id.size(),
                                      callbacks_.user_data);
    } else if ("closed" == ice_status) {
      is_ice_transport_ready_ = false;
      LOG_INFO("Ice closed");
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionClosed, user_id.data(),
                                      user_id.size(), callbacks_.user_data);
    } else if ("failed" == ice_status) {
      is_ice_transport_ready_ = false;
      // if (offer_peer_ && try_rejoin_with_turn_) {
      //   if (reconnect_count_ > 3) {
      //     LOG_INFO("Recreate with turn exceed max count, give up");
      //     callbacks_.on_connection_status(MiniRtcConnectionStatus::Failed,
      //                                     user_id.data(), user_id.size(),
      //                                     callbacks_.user_data);
      //   } else {
      //     LOG_INFO(
      //         "Ice failed, destroy ice agent and rereate it with TURN
      //         enabled");

      //     info_.turn_mode = MiniRtcTurnMode::TurnAutoUdpTcp;
      //     info_.reliable_ice = false;

      //     if (offer_peer_) {
      //       reconnect_count_++;
      //       IceWorkMsg msg;
      //       msg.type = IceWorkMsg::Type::RetryWithTurn;
      //       msg.transmission_id = remote_transmission_id_;
      //       msg.user_id_list = user_id_list_;
      //       PushIceWorkMsg(msg);
      //     }
      //   }
      // } else {
      LOG_INFO("Ice failed");
      callbacks_.on_connection_status(MiniRtcConnectionStatus::MiniRtcConnectionFailed, user_id.data(),
                                      user_id.size(), callbacks_.user_data);
      // }
    } else {
      is_ice_transport_ready_ = false;
      LOG_INFO("Unknown ice state [{}]", ice_status);
    }
  };

  return 0;
}

int MiniRtcConnection::SendEncodedVideo(const MiniRtcEncodedVideo& frame,
                                       const char* stream_id,
                                       MiniRtcEncoderFeedback& feedback) {
  return ice_transport_ ? ice_transport_->SendEncodedVideo(frame, stream_id, feedback) : -1;
}

int MiniRtcConnection::SendVideoFrame(const MiniRtcVideoFrame* video_frame,
                                      const char* stream_id) {
  if (!ice_transport_) {
    return -1;
  }

  ice_transport_->SendVideoFrame(video_frame, stream_id);

  return 0;
}

int MiniRtcConnection::RequestVideoKeyFrame(const char* stream_id) {
  if (!ice_transport_) {
    return -1;
  }

  return ice_transport_->RequestVideoKeyFrame(stream_id ? stream_id : "");
}

int MiniRtcConnection::UpdateVideoBitrateLimit(int max_bitrate_bps) {
  return ice_transport_ ? ice_transport_->UpdateVideoBitrateLimit(max_bitrate_bps) : -1;
}

int MiniRtcConnection::SetVideoSendPaused(bool paused) {
  return ice_transport_ ? ice_transport_->SetVideoSendPaused(paused) : -1;
}

int MiniRtcConnection::SetAudioSendPaused(bool paused) {
  return ice_transport_ ? ice_transport_->SetAudioSendPaused(paused) : -1;
}

int MiniRtcConnection::SetVideoGapCompensation(bool enabled) {
  video_gap_compensation_mode_.store(enabled ? 1 : 0,
                                     std::memory_order_relaxed);
  // Store even when the transport does not exist yet: an ICE message can
  // recreate it, and Init() may not have started when the peer-level API is
  // called for a direct session. Forwarding live only affects this remote.
  if (ice_transport_) {
    ice_transport_->SetVideoGapCompensation(enabled);
  }
  return 0;
}

int MiniRtcConnection::UpdateVideoResolution(int width, int height) {
  return ice_transport_ ? ice_transport_->UpdateVideoResolution(width, height) : -1;
}

int MiniRtcConnection::UpdateVideoSettings(
    MiniRtcVideoQuality quality, int frame_rate,
    MiniRtcVideoDegradationPreference preference) {
  return ice_transport_ ? ice_transport_->UpdateVideoSettings(
                              quality, frame_rate, preference)
                        : -1;
}

int MiniRtcConnection::RequestAllVideoKeyFrames() {
  if (!ice_transport_) {
    return -1;
  }

  return ice_transport_->RequestAllVideoKeyFrames();
}

int MiniRtcConnection::ReleaseAllIceTransmission() {
  pending_ice_candidates_.clear();
  if (ice_transport_) {
    ice_transport_->DestroyIceTransmission();
  }

  is_ice_transport_ready_ = false;
  return 0;
}

int MiniRtcConnection::SendAudioFrame(const MiniRtcAudioFrame* audio_frame,
                                      const char* stream_id) {
  if (!ice_transport_) {
    return -1;
  }

  if (!is_ice_transport_ready_) {
    return -1;
  }

  return ice_transport_->SendAudioFrame(audio_frame, stream_id ? stream_id : "");
}

int MiniRtcConnection::SendDataFrame(const char* data, size_t size,
                                     const char* stream_id) {
  if (!ice_transport_) {
    return -1;
  }

  if (!is_ice_transport_ready_) {
    return -1;
  }

  ice_transport_->SendDataFrame(data, size, stream_id);

  return 0;
}

int MiniRtcConnection::SendReliableDataFrame(const char* data, size_t size,
                                             const char* stream_id) {
  if (!ice_transport_) {
    return -1;
  }

  if (!is_ice_transport_ready_) {
    return -1;
  }

  return ice_transport_->SendReliableDataFrame(data, size, stream_id);
}

void MiniRtcConnection::ProcessIceWorkMsg(const IceWorkMsg& msg) {
  if ((!info_.transmission_id.empty() && !msg.transmission_id.empty() &&
       msg.transmission_id != info_.transmission_id) ||
      (!info_.remote_user_id.empty() &&
       msg.remote_user_id != info_.remote_user_id)) {
    LOG_WARN("Ignoring ICE message for another connection");
    return;
  }
  if ((msg.type == IceWorkMsg::Type::UserJoinTransmission ||
       msg.type == IceWorkMsg::Type::Offer ||
       msg.type == IceWorkMsg::Type::RetryWithTurn) &&
      !ConnectionIceConfigFresh(info_)) {
    LOG_WARN(
        "ICE credentials expired before connection creation; reconnect to "
        "obtain new credentials");
    on_ice_status_change_("failed", info_.remote_user_id);
    return;
  }
  switch (msg.type) {
    case IceWorkMsg::Type::Login: {
      break;
    }
    case IceWorkMsg::Type::RetryWithTurn:
    case IceWorkMsg::Type::UserJoinTransmission: {
      std::string remote_user_id = msg.remote_user_id;
      std::string transmission_id = msg.transmission_id;
      LOG_INFO("Remote user joined transmission");

      if (remote_user_id == info_.user_id) {
        break;
      }

      if (ice_transport_) {
        ice_transport_->DestroyIceTransmission();
      }

      video_444_enabled.store(false, std::memory_order_relaxed);
      hevc_420_enabled.store(false, std::memory_order_relaxed);
      ice_transport_ = std::make_shared<IceTransport>(
          clock_, true, transmission_id, info_.user_id, remote_user_id, ws_,
          on_ice_status_change_, callbacks_.user_data);

      ice_transport_->SetLocalCapabilities(
          info_.hardware_acceleration, info_.native_video_output,
          info_.trickle_ice, info_.reliable_ice, info_.turn_mode,
          info_.enable_srtp,
          info_.video_content_type, info_.video_quality,
          info_.video_frame_rate, info_.video_degradation_preference,
          preferred_video_pt_,
          video_payload_types_, audio_payload_types_, info_.starting_bitrates,
          info_.disable_receiver_padding_probing,
          info_.desktop_realtime_rate_control, info_.video_chroma_format);
      ice_transport_->SetVideoJitterBufferDisabled(
          info_.disable_video_jitter_buffer);
      const int video_gap_compensation_mode =
          video_gap_compensation_mode_.load(std::memory_order_relaxed);
      if (video_gap_compensation_mode >= 0) {
        ice_transport_->SetVideoGapCompensation(
            video_gap_compensation_mode != 0);
      }

      ice_transport_->SetOnReceiveFunc(callbacks_.on_receive_video_frame,
                                       callbacks_.on_receive_audio_buffer,
                                       callbacks_.on_receive_data_buffer,
                                       callbacks_.on_receive_encoded_video,
                                       callbacks_.on_receive_admitted);

      ice_transport_->SetOnSelectedRoute(callbacks_.on_selected_route);
      ice_transport_->SetOnReceiveNetStatusReportFunc(
          callbacks_.on_net_status_report);

      ice_transport_->SetNetworkPolicy(info_.direct_policy, info_.direct_error,
                                       info_.bypass_tunnels, info_.ice_ip_family);
      if (ice_transport_->InitIceTransmission(
              info_.ice_config.value_or(IceServerConfiguration{})) != 0) {
        is_ice_transport_ready_ = false;
        ice_transport_.reset();
        pending_ice_candidates_.clear();
        on_ice_status_change_("failed", remote_user_id);
        break;
      }

      for (auto& stream_id : media_stream_ids_.video) {
        ice_transport_->AddVideoStream(stream_id);
      }
      for (auto& stream_id : media_stream_ids_.audio) {
        ice_transport_->AddAudioStream(stream_id);
      }
      for (auto& stream_id_kv : media_stream_ids_.data) {
        ice_transport_->AddDataStream(stream_id_kv.first, stream_id_kv.second);
      }

      // Publish the SDP and its ufrag before gather can synchronously emit
      // host candidates. STUN/TURN then run while the answer is in flight.
      if ((info_.trickle_ice && ice_transport_->SendOffer() != 0) ||
          ice_transport_->GatherCandidates() != 0) {
        on_ice_status_change_("failed", remote_user_id);
        break;
      }
      FlushRemoteIceCandidates();

      break;
    }
    case IceWorkMsg::Type::UserLeaveTransmission: {
      std::string remote_user_id = msg.remote_user_id;
      LOG_INFO("Remote user left transmission");
      ReleaseAllIceTransmission();
      LOG_INFO("Terminate remote transmission");
      break;
    }
    case IceWorkMsg::Type::Offer: {
      std::string transmission_id = msg.transmission_id;
      std::string remote_user_id = msg.remote_user_id;
      if (ice_transport_) {
        ice_transport_->DestroyIceTransmission();
        is_ice_transport_ready_ = false;
      }

      video_444_enabled.store(false, std::memory_order_relaxed);
      hevc_420_enabled.store(false, std::memory_order_relaxed);
      ice_transport_ = std::make_shared<IceTransport>(
          clock_, false, transmission_id, info_.user_id, remote_user_id, ws_,
          on_ice_status_change_, callbacks_.user_data);

      ice_transport_->SetLocalCapabilities(
          info_.hardware_acceleration, info_.native_video_output,
          info_.trickle_ice, info_.reliable_ice, info_.turn_mode,
          info_.enable_srtp,
          info_.video_content_type, info_.video_quality,
          info_.video_frame_rate, info_.video_degradation_preference,
          preferred_video_pt_,
          video_payload_types_, audio_payload_types_, info_.starting_bitrates,
          info_.disable_receiver_padding_probing,
          info_.desktop_realtime_rate_control, info_.video_chroma_format);
      ice_transport_->SetVideoJitterBufferDisabled(
          info_.disable_video_jitter_buffer);
      const int video_gap_compensation_mode =
          video_gap_compensation_mode_.load(std::memory_order_relaxed);
      if (video_gap_compensation_mode >= 0) {
        ice_transport_->SetVideoGapCompensation(
            video_gap_compensation_mode != 0);
      }

      ice_transport_->SetOnReceiveFunc(callbacks_.on_receive_video_frame,
                                       callbacks_.on_receive_audio_buffer,
                                       callbacks_.on_receive_data_buffer,
                                       callbacks_.on_receive_encoded_video,
                                       callbacks_.on_receive_admitted);

      ice_transport_->SetOnSelectedRoute(callbacks_.on_selected_route);
      ice_transport_->SetOnReceiveNetStatusReportFunc(
          callbacks_.on_net_status_report);

      ice_transport_->SetNetworkPolicy(info_.direct_policy, info_.direct_error,
                                       info_.bypass_tunnels, info_.ice_ip_family);
      if (ice_transport_->InitIceTransmission(
              info_.ice_config.value_or(IceServerConfiguration{})) != 0) {
        is_ice_transport_ready_ = false;
        ice_transport_.reset();
        pending_ice_candidates_.clear();
        on_ice_status_change_("failed", remote_user_id);
        break;
      }
      ice_transport_->SetTransmissionId(transmission_id);

      for (auto& stream_id : media_stream_ids_.video) {
        ice_transport_->AddVideoStream(stream_id);
      }
      for (auto& stream_id : media_stream_ids_.audio) {
        ice_transport_->AddAudioStream(stream_id);
      }
      for (auto& stream_id_kv : media_stream_ids_.data) {
        ice_transport_->AddDataStream(stream_id_kv.first, stream_id_kv.second);
      }

      std::string remote_sdp = msg.remote_sdp;
      int ret = ice_transport_->SetRemoteSdp(remote_sdp, video_444_enabled);
      hevc_420_enabled.store(ret == 0 && ice_transport_->NegotiatedHevc() && !video_444_enabled);
      if (0 != ret) {
        LOG_ERROR("Set remote sdp failed");
        on_ice_status_change_("failed", remote_user_id);
        break;
      }
      FlushRemoteIceCandidates();

      if ((info_.trickle_ice && ice_transport_->SendAnswer() != 0) ||
          ice_transport_->GatherCandidates() != 0) {
        on_ice_status_change_("failed", remote_user_id);
      }

      break;
    }
    case IceWorkMsg::Type::Answer: {
      std::string remote_user_id = msg.remote_user_id;
      std::string remote_sdp = msg.remote_sdp;

      if (ice_transport_) {
        int ret = ice_transport_->SetRemoteSdp(remote_sdp, video_444_enabled);
        hevc_420_enabled.store(ret == 0 && ice_transport_->NegotiatedHevc() && !video_444_enabled);
        if (0 != ret) {
          LOG_ERROR("Set remote sdp failed");
          on_ice_status_change_("failed", remote_user_id);
          break;
        }
      }

      break;
    }
    case IceWorkMsg::Type::NewCandidate: {
      ApplyRemoteIceCandidate(msg);
      break;
    }
    default: {
      break;
    }
  }
}

void MiniRtcConnection::ApplyRemoteIceCandidate(const IceWorkMsg& msg) {
  const auto signal =
      ParseIceCandidateSignal(msg.new_candidate, msg.candidate_ufrag);
  if (!signal) {
    LOG_WARN("Reject malformed ICE candidate");
    return;
  }
  if (ice_transport_) {
    ice_transport_->AddRemoteCandidate(signal->sdp, signal->ufrag);
    return;
  }

  // The signaling thread can replace the connection before the ICE worker
  // processes its offer/join message. Preserve early candidates and EOC in order.
  for (const auto& pending : pending_ice_candidates_) {
    if (pending.new_candidate == signal->sdp &&
        pending.candidate_ufrag == signal->ufrag) return;
  }
  if (pending_ice_candidates_.size() >= 256) {
    LOG_WARN("ICE candidate queue limit reached before transport creation");
    return;
  }
  auto pending = msg;
  pending.new_candidate = signal->sdp;
  pending.candidate_ufrag = signal->ufrag;
  pending_ice_candidates_.push_back(std::move(pending));
}

void MiniRtcConnection::FlushRemoteIceCandidates() {
  auto pending = std::move(pending_ice_candidates_);
  pending_ice_candidates_.clear();
  for (const auto& msg : pending) ProcessIceWorkMsg(msg);
}

}  // namespace minirtc
