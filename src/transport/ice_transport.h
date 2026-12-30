/*
 * @Author: DI JUNKUN
 * @Date: 2025-01-03
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _ICE_TRANSPORT_H_
#define _ICE_TRANSPORT_H_

#include <atomic>
#include <iostream>
#include <optional>
#include <unordered_set>

#include "clock/system_clock.h"
#include "ice_agent.h"
#include "ice_component_state.h"
#include "ice_transport_controller.h"
#include "ice_utils.h"
#include "io_statistics.h"
#include "receiver_rtt.h"
#include "ringbuffer.h"
#include "rtcp_packet_info.h"
#include "rtp_packet.h"
#include "signal_sender.h"

namespace minirtc {
class IceTransport {
 public:
  typedef enum { MiniRtcDataTypeVideo = 96, MiniRtcDataTypeAudio = 97, MiniRtcDataTypeData = 120 } MiniRtcDataType;
  typedef enum { H264 = 96, AV1 = 99 } VIDEO_TYPE;
  enum VideoFrameType {
    kEmptyFrame = 0,
    kVideoFrameKey = 3,
    kVideoFrameDelta = 4,
  };

  enum TraversalType { TP2P = 0, TRelay = 1, TUnknown = 2, TLan = 3 };

 public:
  IceTransport(
      std::shared_ptr<SystemClock> clock, bool offer_peer,
      std::string& transmission_id, std::string& user_id,
      std::string& remote_user_id,
      std::shared_ptr<SignalSender> ice_ws_transmission,
      std::function<void(std::string, const std::string&)> on_ice_status_change,
      void* user_data);
  ~IceTransport();

 public:
  int SetLocalCapabilities(bool hardware_acceleration,
                           bool native_video_output,
                           bool use_trickle_ice, bool use_reliable_ice,
                           MiniRtcTurnMode turn_mode, bool enable_srtp,
                           MiniRtcVideoContentType video_content_type,
                           MiniRtcVideoQuality video_quality, int video_frame_rate,
                           MiniRtcVideoDegradationPreference
                               video_degradation_preference,
                           rtp::PAYLOAD_TYPE prefered_video_payload_type,
                           std::vector<int>& video_payload_types,
                           std::vector<int>& audio_payload_types,
                           StartingBitrates starting_bitrates = {},
                           bool disable_receiver_padding_probing = false,
                           bool desktop_realtime_rate_control = true,
                           MiniRtcVideoChromaFormat video_chroma_format =
                               MiniRtcVideoChromaFormat::Yuv420);

  void SetNetworkPolicy(const DirectIcePolicy& policy,
                        std::function<void(MiniRtcDirectError)> error,
                        bool bypass_tunnels, int ip_family = 0) {
    ice_ip_family_ = ip_family;
    bypass_tunnels_ = bypass_tunnels;
    direct_policy_ = policy;
    direct_error_ = std::move(error);
  }
  // Receive-side adaptive video playout buffer. Set before InitIceTransmission;
  // applied to the controller when it is constructed. Safe to call after, too —
  // forwards live when the controller exists.
  void SetVideoJitterBufferDisabled(bool disabled) {
    video_jitter_buffer_disabled_.store(disabled, std::memory_order_relaxed);
    if (ice_transport_controller_) {
      ice_transport_controller_->SetVideoJitterBufferDisabled(disabled);
    }
  }
  // Receive-side EXTRA recurring-gap reserve for every video receive track on
  // this transport, current and future. Safe to call before or after
  // InitIceTransmission; the mode is applied when the controller is created.
  void SetVideoGapCompensation(bool enabled) {
    video_gap_compensation_mode_.store(enabled ? 1 : 0,
                                       std::memory_order_relaxed);
    if (ice_transport_controller_) {
      ice_transport_controller_->SetVideoGapCompensation(enabled);
    }
  }
  int InitIceTransmission(const IceServerConfiguration& ice_config);

  int DestroyIceTransmission();

  void SetOnReceiveFunc(OnReceiveVideo on_receive_video,
                        OnReceiveAudio on_receive_audio,
                        OnReceiveData on_receive_data,
                        MiniRtcOnReceiveEncodedVideo encoded = nullptr,
                        std::function<bool()> admitted = {}) {
    on_receive_video_ = on_receive_video;
    on_receive_encoded_video_ = encoded;
    on_receive_audio_ = on_receive_audio;
    on_receive_data_ = on_receive_data;
    on_receive_admitted_ = std::move(admitted);
  }

  void SetOnReceiveNetStatusReportFunc(
      std::function<void(const char*, const size_t, MiniRtcTraversalMode,
                         const MiniRtcNetTrafficStats*, const char*, const size_t,
                         void*)>
          on_receive_net_status_report) {
    on_receive_net_status_report_ = on_receive_net_status_report;
  }

  void SetOnSelectedRoute(std::function<void(bool)> callback) {
    on_selected_route_ = std::move(callback);
  }

  int JoinTransmission();

  int SetTransmissionId(const std::string& transmission_id);

  int SendEncodedVideo(const MiniRtcEncodedVideo& frame, const std::string& channel,
                      MiniRtcEncoderFeedback& feedback);
  int SendVideoFrame(const MiniRtcVideoFrame* video_frame,
                     const std::string& stream_name);

  int RequestVideoKeyFrame(const std::string& stream_name);

  int RequestAllVideoKeyFrames();
  int UpdateVideoBitrateLimit(int max_bitrate_bps);
  int SetVideoSendPaused(bool paused);
  int SetAudioSendPaused(bool paused);
  int UpdateVideoResolution(int width, int height);
  int UpdateVideoSettings(MiniRtcVideoQuality quality, int frame_rate,
                          MiniRtcVideoDegradationPreference preference);

  int SendAudioFrame(const MiniRtcAudioFrame* audio_frame,
                     const std::string& stream_name);

  int SendDataFrame(const char* data, size_t size,
                    const std::string& stream_name);

  int SendReliableDataFrame(const char* data, size_t size,
                            const std::string& stream_name);

 public:
  int GatherCandidates();

  int SendLocalStreamSdp();

  int SetRemoteSdp(const std::string& remote_sdp, std::atomic<bool>& video_444_enabled);
  bool NegotiatedHevc() const { return negotiated_video_pt_ == rtp::H265; }

  int AddRemoteCandidate(const std::string& candidate_sdp,
                         const std::string& candidate_ufrag = "");

  int SetRemoteCandidateGatheringDone(
      const std::string& candidate_ufrag = "");

  int SendOffer();

  int SendAnswer();

  int AddVideoStream(const std::string& stream_id);
  int AddAudioStream(const std::string& stream_id);
  int AddDataStream(const std::string& stream_id, bool reliable);

  std::vector<rtp::PAYLOAD_TYPE> GetNegotiatedCapabilities();

 private:
  int AppendLocalCapabilitiesToOffer();
  int AppendLocalCapabilitiesToAnswer();
  void AppendLocalSenderSsrcAttributes(bool include_video_rtx,
                                       std::string& video_attributes,
                                       std::string& audio_attributes,
                                       std::string& data_attributes);
  void ParseSsrcFromSdpAndRemove(std::string& sdp_block,
                                 std::map<std::string, uint32_t>& ssrc_map,
                                 const std::string& media_type,
                                 std::map<std::string, uint32_t>* rtx_ssrc_map =
                                     nullptr);
  std::string GetRemoteCapabilities(const std::string& remote_sdp,
                                    std::atomic<bool>& video_444_enabled);

  bool NegotiateVideoPayloadType(const std::string& remote_sdp);
  bool NegotiateAudioPayloadType(const std::string& remote_sdp);
  bool NegotiateDataPayloadType(const std::string& remote_sdp);

 private:
  void AppendAudioDataSrtpCapability();
  bool NegotiateSrtp(const std::string& remote_sdp, bool remote_has_fingerprint);

  uint8_t CheckIsRtpPacket(const char* buffer, size_t size);
  uint8_t CheckIsRtcpPacket(const char* buffer, size_t size);
  uint8_t CheckIsVideoPacket(const char* buffer, size_t size);
  uint8_t CheckIsAudioPacket(const char* buffer, size_t size);
  uint8_t CheckIsDataPacket(const char* buffer, size_t size);

 private:
  void OnIceStateChange(NiceAgent* agent, guint stream_id, guint component_id,
                        NiceComponentState state, gpointer user_ptr);

  void OnNewLocalCandidate(NiceAgent* agent, NiceCandidate* candidate);

  void OnGatheringDone(NiceAgent* agent, guint stream_id, gpointer user_ptr);

  void OnNewSelectedPair(NiceAgent* agent, guint stream_id, guint component_id,
                         const char* lfoundation, const char* rfoundation,
                         gpointer user_ptr);

  void ReportNetworkStats(MiniRtcNetTrafficStats& stats);

  void OnReceiveBuffer(NiceAgent* agent, guint stream_id, guint component_id,
                       guint size, gchar* buffer, gpointer user_ptr);

  void OnDtlsHandshakeDone(gpointer user_ptr);

  bool ParseRtcpPacket(const uint8_t* buffer, size_t size,
                       RtcpPacketInfo* rtcp_packet_info);
  bool HandleExtendedReport(const RtcpCommonHeader& block);
  ReceiverRtt receiver_rtt_;
  uint32_t receiver_rtt_ssrc_ = 0;

  void HandleReportBlock(const RtcpReportBlock& rtcp_report_block,
                         RtcpPacketInfo* packet_information,
                         uint32_t remote_ssrc);

  bool HandleSenderReport(const RtcpCommonHeader& rtcp_block,
                          RtcpPacketInfo* rtcp_packet_info);

  bool HandleReceiverReport(const RtcpCommonHeader& rtcp_block,
                            RtcpPacketInfo* rtcp_packet_info);

  bool HandleCongestionControlFeedback(const RtcpCommonHeader& rtcp_block,
                                       RtcpPacketInfo* rtcp_packet_info);

  bool HandleNack(const RtcpCommonHeader& rtcp_block,
                  RtcpPacketInfo* rtcp_packet_info);

  bool HandleFir(const RtcpCommonHeader& rtcp_block,
                 RtcpPacketInfo* rtcp_packet_info);

 private:
  bool hardware_acceleration_ = false;
  StartingBitrates starting_bitrates_;
  bool disable_receiver_padding_probing_ = false;
  bool desktop_realtime_rate_control_ = true;
  std::atomic<bool> video_jitter_buffer_disabled_{false};
  // -1 leaves the playout buffer's Config/env default in place.
  std::atomic<int> video_gap_compensation_mode_{-1};
  bool native_video_output_ = false;
  bool use_trickle_ice_ = true;
  bool use_reliable_ice_ = false;
  MiniRtcTurnMode turn_mode_ = MiniRtcTurnMode::MiniRtcTurnDisabled;
  bool enable_srtp_ = true;
  std::atomic<bool> audio_data_srtp_enabled_{false};
  MiniRtcVideoContentType video_content_type_ = MiniRtcVideoContentType::ScreenContent;
  MiniRtcVideoQuality video_quality_ = MiniRtcVideoQualityHigh;
  int video_frame_rate_ = 60;
  MiniRtcVideoDegradationPreference video_degradation_preference_ =
      MiniRtcVideoDegradationPreference::MaintainResolution;
  // Local chroma request. Effective only when the remote peer advertises
  // a=x-minirtc-video-444:1 AND the negotiated codec is H.265; otherwise the
  // session encodes standard 4:2:0 with zero behavior change.
  MiniRtcVideoChromaFormat video_chroma_format_ = MiniRtcVideoChromaFormat::Yuv420;

  std::vector<std::string> video_stream_ids_;
  std::vector<std::string> audio_stream_ids_;
  std::map<std::string, bool> data_stream_ids_;

  std::vector<std::string> remote_video_stream_ids_;
  std::vector<std::string> remote_audio_stream_ids_;
  std::vector<std::string> remote_data_stream_ids_;

  std::map<std::string, uint32_t> video_senders_ssrc_;
  std::map<std::string, uint32_t> audio_senders_ssrc_;
  std::map<std::string, uint32_t> data_senders_ssrc_;

  std::map<std::string, uint32_t> video_receivers_ssrc_;
  std::map<std::string, uint32_t> video_receivers_rtx_ssrc_;
  std::map<std::string, uint32_t> audio_receivers_ssrc_;
  std::map<std::string, uint32_t> data_receivers_ssrc_;
  std::map<std::string, bool> remote_data_stream_reliable_;

  std::vector<int> support_video_payload_types_;
  std::atomic<bool> remote_accepts_video_{true};
  bool remote_sends_video_ = true;
  std::vector<int> support_audio_payload_types_;
  std::vector<int> support_data_payload_types_;

  std::string local_sdp_;
  std::string remote_sdp_;
  std::string local_candidates_;
  std::string remote_candidates_;
  unsigned int connection_id_ = 0;
  bool offer_peer_;
  std::string transmission_id_;
  std::string user_id_;
  std::string remote_user_id_;
  std::string remote_ice_username_ = "";
  std::string local_ice_username_ = "";
  std::unordered_set<std::string> seen_local_candidate_sdps_;
  std::mutex local_candidate_mutex_;
  std::unordered_set<std::string> remote_candidate_keys_;
  std::vector<IceCandidateSignal> pending_remote_candidates_;
  bool local_gathering_done_sent_ = false;
  bool remote_gathering_done_ = false;
  std::atomic<NiceComponentState> state_{NICE_COMPONENT_STATE_DISCONNECTED};
  IceComponentStateTracker component_state_tracker_;
  std::function<void(bool)> on_selected_route_;
  std::mutex selected_pair_mutex_;
  TraversalType traversal_type_ = TraversalType::TUnknown;
  uint8_t configured_turn_transports_ = 0;
  uint8_t selected_forced_turn_ = 0;
  std::string local_endpoint_;
  std::string remote_endpoint_;
  void* user_data_ = nullptr;

 private:
  std::shared_ptr<SystemClock> clock_;
  std::shared_ptr<IceAgent> ice_agent_ = nullptr;
  std::atomic<bool> is_closed_{false};
  std::shared_ptr<SignalSender> ice_ws_transport_ = nullptr;
  DirectIcePolicy direct_policy_;
  bool bypass_tunnels_ = false;
  int ice_ip_family_ = 0;
  std::function<void(MiniRtcDirectError)> direct_error_;
  std::atomic<bool> secure_ready_reported_{false};

  OnReceiveVideo on_receive_video_ = nullptr;
  MiniRtcOnReceiveEncodedVideo on_receive_encoded_video_ = nullptr;
  OnReceiveAudio on_receive_audio_ = nullptr;
  OnReceiveData on_receive_data_ = nullptr;
  std::function<bool()> on_receive_admitted_;

  std::function<void(std::string, const std::string&)> on_ice_status_change_ =
      nullptr;

  std::function<void(const char*, const size_t, MiniRtcTraversalMode,
                     const MiniRtcNetTrafficStats*, const char*, const size_t, void*)>
      on_receive_net_status_report_ = nullptr;

 private:
  std::shared_ptr<IceTransportController> ice_transport_controller_ = nullptr;

 private:
  std::shared_ptr<IOStatistics> ice_io_statistics_ = nullptr;

 private:
  rtp::PAYLOAD_TYPE prefered_video_payload_type_;
  bool remote_capabilities_got_ = false;
  rtp::PAYLOAD_TYPE remote_prefered_audio_pt_ = rtp::PAYLOAD_TYPE::UNDEFINED;
  rtp::PAYLOAD_TYPE remote_prefered_data_pt_ = rtp::PAYLOAD_TYPE::UNDEFINED;
  rtp::PAYLOAD_TYPE negotiated_video_pt_ = rtp::PAYLOAD_TYPE::UNDEFINED;
  rtp::PAYLOAD_TYPE negotiated_audio_pt_ = rtp::PAYLOAD_TYPE::UNDEFINED;
  rtp::PAYLOAD_TYPE negotiated_data_pt_ = rtp::PAYLOAD_TYPE::UNDEFINED;
  std::optional<uint8_t> video_abs_send_time_ext_id_;
  std::optional<uint8_t> video_abs_recv_time_ext_id_;
  std::optional<uint8_t> audio_abs_send_time_ext_id_;
  std::optional<uint8_t> audio_abs_recv_time_ext_id_;

 private:
  // Connection-establishment stage timing (audio-line instrumentation). All
  // values are SystemClock milliseconds; zero means the stage has not fired
  // yet. Written from the ICE thread/callbacks, read only for the summary
  // log line, so plain members suffice — the callbacks are serialized on
  // the agent's own context.
  int64_t stage_transport_created_ms_ = 0;
  int64_t stage_gathering_start_ms_ = 0;
  int64_t stage_gathering_done_ms_ = 0;
  int64_t stage_offer_sent_ms_ = 0;
  int64_t stage_answer_sent_ms_ = 0;
  int64_t stage_remote_sdp_set_ms_ = 0;
  int64_t stage_ice_connected_ms_ = 0;
  int64_t stage_ice_ready_ms_ = 0;
  int64_t stage_dtls_done_ms_ = 0;
  bool stage_summary_logged_ = false;

  void RecordStageTimings(int64_t created_ms);
  void MarkGatheringStart();
  void MarkGatheringDone();
  void MarkOfferSent();
  void MarkAnswerSent();
  void MarkRemoteSdpSet();
  void MarkIceConnected();
  void MarkIceReady();
  void MarkDtlsDone();
  // Emits the single per-connection summary line once secure media is up.
  void LogConnectionStageSummary();
};
}  // namespace minirtc

#endif
