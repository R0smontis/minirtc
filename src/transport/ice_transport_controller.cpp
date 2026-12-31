#include "ice_transport_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <limits>
#include <memory>
#include <set>
#include <vector>

#include "data_channel_send.h"
#include "native_video_frame.h"
#if defined(MINIRTC_DESKTOP_HEVC)
#include "i444_scaler.h"
#endif
#include "resolution_adapter.h"
#include "video_adaptation_policy.h"
#include "video_recovery_timing.h"
#include "video_resolution_limit.h"
#include "video_frame_wrapper.h"

#if defined(__APPLE__)
#include <TargetConditionals.h>
#if TARGET_OS_OSX
#include "cvpixelbuffer_scaler.h"
#endif
#if USE_CUDA
#pragma message("Warning: CUDA is ignored on macOS.")
#endif
#elif USE_CUDA && !defined(__aarch64__) && !defined(__arm__)
#include "nvcodec_api.h"
#endif
#ifdef _WIN32
#include <timeapi.h>
#endif

#include "api/transport/network_types.h"

namespace minirtc {
namespace {

constexpr int64_t kDesktopDirectPacerQueueLimitMs = 40;
constexpr int64_t kDesktopDirectFrameAdmissionQueueMs = 30;
constexpr int64_t kDesktopRelayPacerQueueLimitMs = 80;
constexpr int64_t kDesktopRelayFrameAdmissionQueueMs = 60;

bool LimitDesktopHevcBursts(NetworkPath path, MiniRtcVideoContentType content) {
#if defined(_WIN32) && defined(MINIRTC_DESKTOP_HEVC)
  return path == NetworkPath::kPublicDirect &&
         content == MiniRtcVideoContentType::ScreenContent;
#else
  (void)path;
  (void)content;
  return false;
#endif
}

int64_t DesktopPacerQueueLimitMs(bool relay_path) {
  return relay_path ? kDesktopRelayPacerQueueLimitMs
                    : kDesktopDirectPacerQueueLimitMs;
}

int64_t DesktopFrameAdmissionQueueMs(bool relay_path) {
  return relay_path ? kDesktopRelayFrameAdmissionQueueMs
                    : kDesktopDirectFrameAdmissionQueueMs;
}
// Rolling window shared by the encode queue delay and the encode stage timings
// below. File scope so the capture-side copy, which is measured before the
// frame reaches the encode queue, can use the same window.
constexpr int64_t kQueueDelayWindowMs = 1000;
constexpr int64_t kVideoCodecRetryIntervalMs = 1000;
// Arrival-gap threshold for the stall clock's silent-capture restart. The gap
// is measured on ARRIVALS at SendVideo, i.e. the capture cadence — not on
// admissions, which the zero-hz detector throttles downstream, so the zero-hz
// heartbeat cadence is irrelevant here. What is cited: a genuine capture
// silence (lock, display sleep, secure desktop) delivers ZERO arrivals for
// its whole duration, while the Windows DXGI capturer re-emits static frames
// every 65 ms (kStaticRefreshInterval, screen_capturer_dxgi.cpp:25) whenever
// AcquireNextFrame times out, so the wave-6 primary target's live capture
// never trips this rule. Change-driven capturers with no static re-emission
// are NOT covered by that justification — see the Known-limit paragraph at
// the stall check. 1500 ms sits far below the 5 s stall window it protects.
constexpr int64_t kVideoStallArrivalGapMs = 1500;
constexpr int64_t kRelayPacerBurstIntervalMs = 5;
// LAN paths pace in short bursts sized to the frame interval. A coarse
// 40 ms burst at 60 fps lets roughly 2.4 frame intervals of debt bunch into a
// single batch and adds tens of milliseconds of queuing latency, so the burst
// interval is half the frame interval (8 ms at 60 fps), clamped between 5 ms
// and 10 ms as the frame rate scales. The relay path keeps its own fixed
// interval; MINIRTC_DIRECT_BURST_MS overrides for A/B experiments.
inline int64_t DirectPacerBurstIntervalMs(int max_frame_rate) {
  if (const char* override_ms = std::getenv("MINIRTC_DIRECT_BURST_MS")) {
    const long parsed = std::strtol(override_ms, nullptr, 10);
    if (parsed > 0) return static_cast<int64_t>(parsed);
  }
  const int64_t half_frame_ms = 1000 / std::max(1, max_frame_rate) / 2;
  return std::clamp<int64_t>(half_frame_ms, 5, 10);
}
inline int64_t LowRttDirectPacerBurstIntervalMs(int max_frame_rate) {
  if (const char* override_ms = std::getenv("MINIRTC_DIRECT_BURST_MS")) {
    const long parsed = std::strtol(override_ms, nullptr, 10);
    if (parsed > 0) return static_cast<int64_t>(parsed);
  }
  // On clean low-RTT direct paths (enlarged UDP buffers, 0% loss, RTT <= 15 ms),
  // allow one full frame interval of burst credit (bounded by kLowRttDirectMaxBurstSize
  // and congestion control) so a 4K frame emits in one continuous burst instead of
  // splitting across multi-millisecond pacer wakeups.
  const int64_t frame_ms = 1000 / std::max(1, max_frame_rate);
  return std::clamp<int64_t>(frame_ms, 8, 16);
}

webrtc::PacingController::BurstConfig SelectBurstProfile(
    NetworkPath path, int fps, bool low_rtt_lan) {
  using webrtc::PacingController;
  if (path == NetworkPath::kPublicDirect) {
    return PacingController::kPublicDirectBurst;
  }
  if (path == NetworkPath::kLan && low_rtt_lan) {
    return {PacingController::kLowRttDirectMaxBurstSize,
            TimeDelta::Millis(LowRttDirectPacerBurstIntervalMs(fps)),
            TimeDelta::Zero()};
  }
  return {PacingController::kMaxBurstSize,
          TimeDelta::Millis(path == NetworkPath::kRelay
                                ? kRelayPacerBurstIntervalMs
                                : DirectPacerBurstIntervalMs(fps)),
          TimeDelta::Micros(500)};
}

// Limit regular keyframe bytes independently of the pacer's queue draining.
constexpr int64_t kDesktopKeyFrameBudgetMs = 180;
// Only the initial keyframe may borrow extra queue time. Admission pauses
// following frames while the pacer drains it.
constexpr int64_t kStartupKeyFrameBudgetMs = 600;
constexpr size_t kStartupKeyFrameMaxBytes = 128 * 1024;
constexpr int64_t kStartupKeyFrameTimeoutMs = 1500;
// A decoder that never receives a synchronization point parses every delta
// access unit, emits no frame, and reports success. Thirty inputs give a
// half-second window at 60 fps, far longer than any healthy decode.
constexpr int kInputsWithoutDecodedOutput = 30;
constexpr int64_t kDecodeStallRequestIntervalMs = 1000;

bool UsesKeyframeSizeBudget(const MediaCodecConfig& config) {
  return config.video_content_type == MiniRtcVideoContentType::ScreenContent &&
         config.video_degradation_preference !=
             MiniRtcVideoDegradationPreference::MaintainResolution;
}

#ifdef _WIN32
std::mutex g_win_timer_period_mutex;
int g_win_timer_period_refs = 0;

void AcquireWindowsTimerPeriod(bool& acquired) {
  if (acquired) return;
  std::lock_guard<std::mutex> lock(g_win_timer_period_mutex);
  if (g_win_timer_period_refs == 0) {
    if (timeBeginPeriod(1) != TIMERR_NOERROR) return;
  }
  ++g_win_timer_period_refs;
  acquired = true;
}

void ReleaseWindowsTimerPeriod(bool& acquired) {
  if (!acquired) return;
  acquired = false;
  std::lock_guard<std::mutex> lock(g_win_timer_period_mutex);
  if (g_win_timer_period_refs > 0 && --g_win_timer_period_refs == 0) {
    timeEndPeriod(1);
  }
}
#endif
}  // namespace

IceTransportController::IceTransportController(
    std::shared_ptr<SystemClock> clock, std::shared_ptr<IceAgent> ice_agent,
    std::shared_ptr<IOStatistics> ice_io_statistics, bool enable_srtp,
    MiniRtcVideoQuality video_quality, int video_frame_rate,
    MiniRtcVideoContentType video_content_type,
    MiniRtcVideoDegradationPreference video_degradation_preference,
    StartingBitrates starting_bitrates, bool disable_receiver_padding_probing,
    bool desktop_realtime_rate_control)
    : clock_(clock),
      ice_agent_(ice_agent),
      enable_srtp_(enable_srtp),
      video_quality_(video_quality),
      ice_io_statistics_(ice_io_statistics),
      webrtc_clock_(webrtc::Clock::GetWebrtcClockShared(clock)),
      b_force_i_frame_(true),
      video_codec_configured_(false),
      audio_codec_inited_(false),
      hardware_acceleration_(false),
      native_video_output_(false),
      is_running_(true),
      congestion_window_size_(DataSize::PlusInfinity()) {
  creation_time_us_ = clock_ ? clock_->CurrentTimeUs() : 0;
  starting_bitrates_ = starting_bitrates;
  disable_receiver_padding_probing_ = disable_receiver_padding_probing;
  media_config_.desktop_realtime_rate_control = desktop_realtime_rate_control;
  media_config_.max_frame_rate = NormalizeVideoFrameRateTier(video_frame_rate);
  pacing_max_frame_rate_.store(media_config_.max_frame_rate,
                               std::memory_order_relaxed);
  media_config_.video_content_type = video_content_type;
  media_config_.video_degradation_preference =
      video_degradation_preference;
  if (const char* v = std::getenv("MINIRTC_ZERO_HZ_SCREENSHARE")) {
    zero_hz_screenshare_enabled_ = !(v[0] == '0' && v[1] == '\0');
  }
  if (const char* v = std::getenv("MINIRTC_INLINE_DECODE")) {
    inline_decode_enabled_ = !(v[0] == '0' && v[1] == '\0');
  }
  fps_cap_ladder_enabled_ =
      VideoAdaptationPolicy::IsFpsCapLadderEnabledFromEnv();
  SetPeriod(std::chrono::milliseconds(25));
  SetThreadName("IceTransportController");
}

IceTransportController::~IceTransportController() {
  if (paced_sender_) {
    paced_sender_->Shutdown();
  }
  if (task_queue_cc_) {
    task_queue_cc_->Stop();
  }
  if (task_queue_pacer_) {
    task_queue_pacer_->Stop();
  }
  if (task_queue_encode_) {
    task_queue_encode_->Stop();
  }
  if (task_queue_decode_) {
    task_queue_decode_->Stop();
  }
  if (task_queue_trans_fb_) {
    task_queue_trans_fb_->Stop();
  }

  user_data_ = nullptr;
  video_codec_configured_ = false;
  audio_codec_inited_ = false;
#ifdef _WIN32
  ReleaseWindowsTimerPeriod(win_timer_period_acquired_);
#endif
}

void IceTransportController::Create(bool offer_peer, std::string remote_user_id,
                                    rtp::PAYLOAD_TYPE video_codec_payload_type,
                                    bool video_rtx_enabled,
                                    bool hardware_acceleration,
                                    bool native_video_output,
                                    std::optional<uint8_t>
                                        video_abs_send_time_ext_id,
                                    std::optional<uint8_t>
                                        video_abs_recv_time_ext_id,
                                    std::optional<uint8_t>
                                        audio_abs_send_time_ext_id,
                                    std::optional<uint8_t>
                                        audio_abs_recv_time_ext_id,
                                    OnReceiveVideo on_receive_video,
                                    OnReceiveAudio on_receive_audio,
                                    OnReceiveData on_receive_data,
                                    void* user_data,
                                    MiniRtcOnReceiveEncodedVideo encoded) {
  offer_peer_ = offer_peer;
  remote_user_id_ = remote_user_id;
  video_rtx_enabled_ = video_rtx_enabled;
  video_abs_send_time_ext_id_ = video_abs_send_time_ext_id;
  video_abs_recv_time_ext_id_ = video_abs_recv_time_ext_id;
  audio_abs_send_time_ext_id_ = audio_abs_send_time_ext_id;
  audio_abs_recv_time_ext_id_ = audio_abs_recv_time_ext_id;
  on_receive_video_ = on_receive_video;
  on_receive_encoded_video_ = encoded;
  on_receive_audio_ = on_receive_audio;
  on_receive_data_ = on_receive_data;
  user_data_ = user_data;
  native_video_output_ = native_video_output;

#ifdef _WIN32
  AcquireWindowsTimerPeriod(win_timer_period_acquired_);
#endif
  if (video_fec_enabled_ && !video_codec_configured_) {
    target_bitrate_ = media_config_.init_bitrate;
    FecProtectionConfig initial;
    initial.source_ratio = fec_mode_.load() == FecMode::kOff ? 0 :
                           fec_mode_.load() == FecMode::kAdaptive ? 0.10 : 0.25;
    media_config_.init_bitrate = static_cast<int>(
        AllocateFecBudget(initial, target_bitrate_, 0.94).media_bitrate_bps);
    video_transport_bitrate_bps_.store(media_config_.init_bitrate);
  }
  CreateCodecs(video_codec_payload_type, hardware_acceleration);

  if (enable_srtp_) {
    SrtpEngine::GlobalInit();
  }

  task_queue_cc_ = std::make_shared<TaskQueue>("congest control");
  task_queue_pacer_ = std::make_shared<TaskQueue>("pacer", false, 1, true);
  task_queue_encode_ =
      std::make_shared<TaskQueueLockFree>("encode", false, 1, true);
#if defined(__APPLE__) && TARGET_OS_OSX
  // Create before encode tasks start: encode workers are concurrent, so lazy
  // creation inside the encode lambda would race on this shared_ptr. The
  // scaler itself allocates nothing until the first scaled frame.
  cv_pixel_buffer_scaler_ = CreateCVPixelBufferScaler();
#endif

#if defined(__APPLE__) && TARGET_OS_OSX
  // Absorb the one-time hardware video-encoder cold start as early as possible
  // — here, at controller setup, before any networking begins — rather
  // than inside the first frame's encode task. The first hardware compression
  // session a process creates spins up the VideoToolbox encoder subsystem at a
  // measured cost of a few hundred milliseconds; every later session reuses the
  // warm pipeline in under a millisecond, and that dominant cost is independent
  // of codec and resolution, so priming with H264 covers H265 as well. Running
  // it on a worker thread overlaps the spin-up with connection setup instead of
  // serializing it into time-to-first-frame.
  //
  // The prime is gated on this controller actually using hardware acceleration:
  // a software-encoded session never creates a hardware encoder, so warming the
  // hardware pipeline would be pure waste. Because the once-flag is only consumed
  // for hardware sessions, a software-only controller does not forfeit priming
  // for a later hardware one. The real per-stream encoder is still created lazily
  // exactly as before; this only pre-warms the shared hardware pipeline. No
  // admission, drop, pacing, or keyframe logic changes, and no persistent
  // resource is allocated.
  if (hardware_acceleration) {
    static std::once_flag prime_once;
    std::call_once(prime_once, []() {
      // Static storage keeps the async task joinable at shutdown instead of a
      // detached thread; the task itself is fire-and-forget.
      static auto prime_task = std::async(std::launch::async, []() {
        VideoEncoderFactory::PrimeHardwareEncoder(true, VideoCodecType::H264);
      });
    });
  }
#endif
  task_queue_decode_ =
      std::make_shared<TaskQueueLockFree>("decode", false, 1, true);
  task_queue_trans_fb_ =
      std::make_shared<TaskQueueLockFree>("transport feedback adapter");

  controller_ = std::make_unique<CongestionControl>(
      starting_bitrates_, disable_receiver_padding_probing_);
  if (const int limit = video_bitrate_limit_bps_.load(std::memory_order_relaxed);
      limit > 0) {
    controller_->SetMaxTotalAllocatedBitrate(DataRate::BitsPerSec(limit));
    controller_->SetMaxTargetBitrate(
        DataRate::BitsPerSec(std::max(limit, MaxNetworkBitrateCap())));
  }
  const auto path = network_path_.load(std::memory_order_acquire);
  if (path != NetworkPath::kUnknown) {
    controller_->SetNetworkPath(path, webrtc_clock_->CurrentTime());
  }
  paced_sender_ = std::make_shared<PacedSender>(
      ice_agent_, webrtc_clock_, task_queue_pacer_,
      // Desktop admission bounds queue growth. Do not accelerate large frames
      // to meet the 100 ms admission limit at the expense of path capacity.
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent,
      disable_receiver_padding_probing_);
  const auto burst = SelectBurstProfile(path, media_config_.max_frame_rate, false);
  paced_sender_->SetPacingConfig(burst, DataRate::BitsPerSec(300000),
                                 DataRate::Zero());
  paced_sender_->SetQueueTimeLimit(TimeDelta::Millis(
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent
          ? DesktopPacerQueueLimitMs(path == NetworkPath::kRelay)
          : 2000));
  paced_sender_->SetAllowProbeWithoutMediaPacket(false);
  std::weak_ptr<IceTransportController> weak_this = shared_from_this();
  paced_sender_->SetProbeAbortedCallback(
      [weak_this](int id, webrtc::Timestamp at_time, const char* reason) {
        if (auto self = weak_this.lock()) {
          self->task_queue_cc_->PostTask(
              [weak_this, id, at_time, reason = std::string(reason)] {
                if (auto owner = weak_this.lock(); owner && owner->controller_)
                  owner->controller_->OnProbeAborted(id, at_time, reason.c_str());
              });
        }
      });
  paced_sender_->SetProbeCompletedCallback(
      [weak_this](int id, int sent_packets, webrtc::Timestamp at_time) {
        if (auto self = weak_this.lock()) {
          self->task_queue_cc_->PostTask(
              [weak_this, id, sent_packets, at_time] {
                if (auto owner = weak_this.lock(); owner && owner->controller_)
                  owner->controller_->OnProbeCompleted(id, sent_packets, at_time);
              });
        }
      });
  paced_sender_->SetVideoSendPausedCallback(
      [weak_this](bool paused, webrtc::Timestamp at_time) {
        if (auto self = weak_this.lock()) {
          self->task_queue_cc_->PostTask([weak_this, paused, at_time] {
            if (auto owner = weak_this.lock(); owner && owner->controller_)
              owner->controller_->OnVideoSendPaused(paused, at_time);
          });
        }
      });
  paced_sender_->SetOnRtpPacketDroppedFunc(
      [weak_this](const webrtc::RtpPacketToSend& packet) {
        if (auto self = weak_this.lock()) {
          std::shared_lock lock(self->stream_senders_mutex_);
          const auto it = self->stream_senders_.find(packet.get_stream_name());
          if (it != self->stream_senders_.end() && it->second &&
              it->second->transceiver) {
            if (packet.packet_type() == webrtc::RtpPacketMediaType::kVideo &&
                packet.capture_time().IsFinite()) {
              it->second->video_send_diagnostics.OnPacketDiscarded(
                  packet.capture_time().us());
            }
            it->second->transceiver->OnRtpPacketSendFailed(packet);
          }
        }
      });
  // The pacer serializes this callback, and Send consumes its buffer before
  // returning, so the callback can retain and reuse its SRTP scratch space.
  paced_sender_->SetOnSentPacketFunc(
      [weak_this, protected_packet = std::vector<uint8_t>()](
          std::unique_ptr<webrtc::RtpPacketToSend> packet,
          const webrtc::PacedPacketInfo& pacing_info) mutable {
        if (auto self = weak_this.lock()) {
          auto notify_send_failure = [&]() {
            if (!packet || !packet->packet_type().has_value() ||
                (packet->packet_type() != webrtc::RtpPacketMediaType::kVideo &&
                 packet->packet_type() !=
                     webrtc::RtpPacketMediaType::kRetransmission)) {
              return;
            }
            std::shared_lock lock(self->stream_senders_mutex_);
            auto sender_it =
                self->stream_senders_.find(packet->get_stream_name());
            if (sender_it != self->stream_senders_.end() &&
                sender_it->second && sender_it->second->transceiver) {
              if (packet->packet_type() == webrtc::RtpPacketMediaType::kVideo &&
                  packet->capture_time().IsFinite()) {
                sender_it->second->video_send_diagnostics.OnPacketDiscarded(
                    packet->capture_time().us());
              }
              sender_it->second->transceiver->OnRtpPacketSendFailed(*packet);
            }
          };

          if (!self->ice_agent_) {
            notify_send_failure();
            return;
          }

          std::optional<uint8_t> abs_send_time_ext_id =
              self->video_abs_send_time_ext_id_;
          if (packet->packet_type() == webrtc::RtpPacketMediaType::kAudio) {
            abs_send_time_ext_id = self->audio_abs_send_time_ext_id_;
          }
          if (abs_send_time_ext_id.has_value()) {
            const uint64_t send_time_ntp = self->clock_->CurrentNtpTime();
            if (!packet->UpdateAbsoluteSendTimestamp(
                    *abs_send_time_ext_id,
                    SystemClock::NtpToAbsoluteSendTime(send_time_ntp))) {
              LOG_ERROR("Failed updating RTP Absolute Send Time extension");
              notify_send_failure();
              return;
            }
          }

          const char* send_buffer = nullptr;
          size_t send_size = 0;

          if (self->enable_srtp_) {
            // Only original kVideo packets retain their plaintext payload after
            // Send() (for FEC generation and RTX history). Retransmissions,
            // padding, FEC repair, and audio packets are never re-read after
            // Send(), so encrypt them in-place when unique tailroom exists.
            const bool allow_in_place =
                packet->packet_type() != webrtc::RtpPacketMediaType::kVideo;
            uint8_t* in_place_buf =
                allow_in_place ? packet->MutableBufferForInPlaceProtect(16)
                               : nullptr;
            int result = 0;
            if (in_place_buf) {
              result = self->ProtectOutgoingPacketInPlace(
                  in_place_buf, packet->Size(), &send_size);
              send_buffer = reinterpret_cast<const char*>(in_place_buf);
            } else {
              result = self->ProtectOutgoingPacket(
                  reinterpret_cast<const char*>(packet->Buffer().data()),
                  packet->Size(), protected_packet);
              send_buffer =
                  reinterpret_cast<const char*>(protected_packet.data());
              send_size = protected_packet.size();
            }
            if (result < 0) {
              LOG_ERROR("SRTP protect failed for stream [{}]: {} ({})",
                        packet->Ssrc(),
                        SrtpEngine::ErrToStr(
                            static_cast<srtp_err_status_t>(-result)),
                        -result);
              notify_send_failure();
              return;
            }
          } else {
            send_buffer =
                reinterpret_cast<const char*>(packet->Buffer().data());
            send_size = packet->Size();
          }

          // Register synchronously before the packet can generate remote
          // feedback. The previous asynchronous registration allowed a fast
          // loopback peer to report the packet before it existed in history.
          const PacketFeedbackRegistration feedback_registration =
              self->RegisterPacketForFeedback(*packet, pacing_info, send_size);
          const int send_result =
              self->ice_agent_->Send(send_buffer, send_size);
          if (send_result < 0) {
            self->RollbackPacketFeedback(*packet, feedback_registration);
            notify_send_failure();
            return;
          }

          self->OnSentPacket(*packet, feedback_registration, pacing_info);

          if (packet->packet_type() == webrtc::RtpPacketMediaType::kVideo &&
              packet->is_first_packet_of_frame()) {
            if (self->frames_sent_total_.fetch_add(1, std::memory_order_acq_rel) == 0)
              self->first_sent_time_us_.store(self->clock_->CurrentTimeUs(),
                                              std::memory_order_release);
            if (!self->first_frame_sent_logged_.exchange(
                    true, std::memory_order_acq_rel)) {
              const int64_t first_encode_us =
                  self->first_encode_time_us_.load(std::memory_order_acquire);
              if (first_encode_us != 0) {
                LOG_INFO(
                    "First encoded frame sent: remote={} codec={} "
                    "since_ready_ms={} since_encode_ms={}",
                    self->remote_user_id_,
                    VideoCodecTypeName(self->video_codec_type_),
                    self->MediaReadyElapsedMs(),
                    (self->clock_->CurrentTimeUs() - first_encode_us) / 1000);
              } else {
                LOG_INFO(
                    "First encoded frame sent: remote={} codec={} "
                    "since_ready_ms={}",
                    self->remote_user_id_,
                    VideoCodecTypeName(self->video_codec_type_),
                    self->MediaReadyElapsedMs());
              }
            }
          }

          if (packet->packet_type().has_value()) {
            switch (packet->packet_type().value()) {
              case webrtc::RtpPacketMediaType::kVideo:
              case webrtc::RtpPacketMediaType::kRetransmission: {
                const std::string& stream_name = packet->get_stream_name();
                if (self->last_active_stream_ != stream_name) {
                  self->last_active_stream_ = stream_name;
                }
                std::shared_lock lock(self->stream_senders_mutex_);
                auto sender_it =
                    self->stream_senders_.find(stream_name);
                if (sender_it != self->stream_senders_.end() &&
                    sender_it->second && sender_it->second->transceiver) {
                  if (packet->packet_type() ==
                          webrtc::RtpPacketMediaType::kVideo &&
                      packet->capture_time().IsFinite() &&
                      (packet->is_first_packet_of_frame() || packet->Marker())) {
                    // Track only the boundaries of successful local sends.
                    sender_it->second->video_send_diagnostics.OnPacketSent(
                        packet->capture_time().us(),
                        feedback_registration.send_time_ms,
                        packet->is_first_packet_of_frame(), packet->Marker());
                  }
                  sender_it->second->transceiver->OnSentRtpPacket(
                      std::move(packet));
                }
              } break;
              default:
                break;
            }
          }
        }
      });

  paced_sender_->SetGeneratePaddingFunc(
      [weak_this](uint32_t size, int64_t padding_time_us)
          -> std::vector<std::unique_ptr<RtpPacket>> {
        if (auto self = weak_this.lock()) {
          std::shared_lock lock(self->stream_senders_mutex_);
          auto it = self->stream_senders_.find(self->last_active_stream_);
          if (it != self->stream_senders_.end() && it->second &&
              it->second->type == StreamType::kVideo &&
              it->second->transceiver) {
            return it->second->transceiver->GeneratePadding(
                size, padding_time_us);
          }
          std::shared_ptr<StreamContext> best_ctx = nullptr;
          int64_t best_ts = std::numeric_limits<int64_t>::min();
          for (auto& [name, context] : self->stream_senders_) {
            if (context && context->type == StreamType::kVideo &&
                context->transceiver) {
              int64_t ts = context->last_active_time.value_or(0);
              if (ts > best_ts) {
                best_ts = ts;
                best_ctx = context;
              }
            }
          }
          if (best_ctx) {
            return best_ctx->transceiver->GeneratePadding(
                size, padding_time_us);
          }
          return {};
        } else {
          return {};
        }
      });

  resolution_adapter_ = std::make_unique<ResolutionAdapter>(
      video_quality_, media_config_.max_frame_rate,
      media_config_.video_content_type,
      media_config_.video_degradation_preference);

  {
    std::shared_lock lock(stream_senders_mutex_);
    for (auto& [channel_name, context] : stream_senders_) {
      if (context) {
        if (context->type == StreamType::kVideo) {
          context->transceiver->SetFecEnabled(video_fec_enabled_);
          context->transceiver->SetAbsoluteSendTimeExtensionId(
              video_abs_send_time_ext_id_);
          std::static_pointer_cast<VideoChannelSend>(context->transceiver)
              ->Initialize(video_codec_payload_type, paced_sender_,
                           video_rtx_enabled_);
          // No repair generation before the first connection allocation.
          FecProtectionConfig initial;
          initial.source_ratio = 0;
          initial.fec_bitrate_bps = 0;
          context->transceiver->SetFecProtection(initial);
        } else if (context->type == StreamType::kAudio) {
          context->transceiver->SetSendPacketFunc(
              CreateUnpacedSendFunction(context->type));
          context->transceiver->SetAbsoluteSendTimeExtensionId(
              audio_abs_send_time_ext_id_);
          context->transceiver->Initialize(rtp::PAYLOAD_TYPE::OPUS,
                                           paced_sender_);
        } else if (context->type == StreamType::kData) {
          context->transceiver->SetSendPacketFunc(
              CreateUnpacedSendFunction(context->type));
          rtp::PAYLOAD_TYPE data_pt = context->reliable
                                          ? rtp::PAYLOAD_TYPE::KCP
                                          : rtp::PAYLOAD_TYPE::DATA;
          context->transceiver->Initialize(data_pt, paced_sender_);
        }
      }
    }
  }

  {
    std::shared_lock lock(stream_receivers_mutex_);
    for (auto& [_, context] : stream_receivers_) {
      if (context) {
        if (context->type == StreamType::kVideo) {
          context->transceiver->SetFecEnabled(video_fec_enabled_);
          context->transceiver->SetAbsoluteSendTimeExtensionId(
              video_abs_recv_time_ext_id_);
          context->transceiver->Initialize(video_codec_payload_type);
        } else if (context->type == StreamType::kAudio) {
          context->transceiver->SetAbsoluteSendTimeExtensionId(
              audio_abs_recv_time_ext_id_);
          context->transceiver->Initialize(rtp::PAYLOAD_TYPE::OPUS);
        } else if (context->type == StreamType::kData) {
          context->transceiver->SetSendPacketFunc(
              CreateUnpacedSendFunction(context->type));
          rtp::PAYLOAD_TYPE data_pt = context->reliable
                                          ? rtp::PAYLOAD_TYPE::KCP
                                          : rtp::PAYLOAD_TYPE::DATA;
          context->transceiver->Initialize(data_pt);
        }
      }
    }
  }

  UpdateMediaTransportState();
}

// Shared field list for the teardown INFO and the one-shot stall WARN so the
// two lines never drift apart. Fields are read with relaxed ordering — they
// are a diagnostic snapshot, not a synchronization point.
std::string IceTransportController::FormatVideoSendStageFields(
    const StreamContext& context) {
  char buf[640];
  std::snprintf(
      buf, sizeof(buf),
      "in=%llu drop_paused=%llu drop_bitrate=%llu drop_not_ready=%llu "
      "drop_cadence=%llu drop_rate_control=%llu drop_pacer=%llu "
      "drop_encode_queue=%llu drop_zero_hz=%llu drop_task_generation=%llu "
      "drop_task_not_ready=%llu drop_codec_create=%llu drop_materialize=%llu "
      "drop_scale=%llu encode_calls=%llu encode_fail=%llu "
      "encode_callbacks=%llu callback_drop=%llu",
      static_cast<unsigned long long>(
          context.video_stage_in_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_paused_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_bitrate_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_not_ready_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_cadence_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_rate_control_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_pacer_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_encode_queue_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_zero_hz_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_task_generation_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_task_not_ready_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_codec_create_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_materialize_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_drop_scale_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_encode_calls_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_encode_fail_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_encode_callbacks_total.load(std::memory_order_relaxed)),
      static_cast<unsigned long long>(
          context.video_stage_callback_drop_total.load(std::memory_order_relaxed)));
  return buf;
}

void IceTransportController::LogVideoSendStages() const {
  std::shared_lock lock(stream_senders_mutex_);
  for (const auto& [name, context] : stream_senders_) {
    if (!context || context->type != StreamType::kVideo) continue;
    if (context->video_stage_in_total.load(std::memory_order_relaxed) == 0 &&
        context->video_stage_encode_calls_total.load(std::memory_order_relaxed) == 0)
      continue;
    LOG_INFO("Video send stages: remote={} stream={} {} encoded={}",
             remote_user_id_, name, FormatVideoSendStageFields(*context),
             frames_encoded_total_.load(std::memory_order_acquire));
  }
}

void IceTransportController::Destroy() {
  // Phase timings are logged once per teardown: session shutdown must stay
  // inside the host's two-second SIGTERM budget, and a regression otherwise
  // only shows up as a slow exit with no evidence of where it went.
  const auto phase_start = clock_ ? clock_->CurrentTimeUs() : 0;
  auto since_start = [&](const char* phase) {
    if (!clock_ || phase_start == 0) return;
    LOG_INFO("Destroy phase {}: {} ms", phase,
             (clock_->CurrentTimeUs() - phase_start) / 1000);
  };
  is_running_.store(false);

  if (paced_sender_) {
    paced_sender_->Shutdown();
  }
  since_start("paced_sender");
  LogVideoSendStages();

  if (task_queue_cc_) {
    task_queue_cc_->Stop();
  }
  if (task_queue_pacer_) {
    task_queue_pacer_->Stop();
  }
  if (task_queue_encode_) {
    task_queue_encode_->Stop();
  }
  if (task_queue_decode_) {
    task_queue_decode_->Stop();
  }
  if (task_queue_trans_fb_) {
    task_queue_trans_fb_->Stop();
  }
  since_start("task_queues");
#ifdef _WIN32
  ReleaseWindowsTimerPeriod(win_timer_period_acquired_);
#endif

  std::map<std::string, std::shared_ptr<StreamContext>> senders;
  std::map<std::string, std::shared_ptr<StreamContext>> receivers;
  std::vector<std::shared_ptr<MediaCodec>> codecs;

  {
    std::unique_lock lock(stream_senders_mutex_);
    senders.swap(stream_senders_);
  }

  {
    std::unique_lock lock(stream_receivers_mutex_);
    receivers.swap(stream_receivers_);
  }

  for (auto& [_, context] : senders) {
    if (context && context->transceiver) {
      context->transceiver->Destroy();
    }
    if (context && context->codec) {
      codecs.push_back(std::move(context->codec));
    }
  }
  for (auto& [_, context] : receivers) {
    if (context && context->transceiver) {
      context->transceiver->Destroy();
    }
    if (context && context->codec) {
      codecs.push_back(std::move(context->codec));
    }
  }

  // Destroy contexts before codecs so a callback cannot become the last owner
  // of its encoder and destroy VideoToolbox from inside its own callback.
  senders.clear();
  receivers.clear();
  since_start("transceivers");
  codecs.clear();
  since_start("codecs");

  Stop();
  since_start("stop");
}

uint32_t IceTransportController::AddVideoSendChannel(
    const std::string& channel_name) {
  std::unique_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it != stream_senders_.end() && it->second) {
    uint32_t ssrc =
        it->second->transceiver ? it->second->transceiver->GetSsrc() : 0;
    LOG_ERROR("Stream sender [{}] already exist with ssrc [{}]", channel_name,
              ssrc);
    return ssrc;
  }

  auto& context = stream_senders_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kVideo;
    context->direction = StreamDirection::kSend;
    // D6a: the per-stream FPS cap starts at the configured ceiling and is
    // stepped down/up by the adaptation tick before resolution is touched.
    context->current_fps_cap = media_config_.max_frame_rate;
  }
  if (!context->transceiver) {
    context->transceiver = std::make_shared<VideoChannelSend>(
        channel_name, clock_, ice_agent_, ice_io_statistics_);
    if (!context->transceiver) {
      LOG_ERROR("Video stream sender [{}] create failed", channel_name);
      return -1;
    }
    context->ssrc = context->transceiver->GetSsrc();
    context->rtx_ssrc = context->transceiver->GetRtxSsrc();
  }
  return context->transceiver ? context->transceiver->GetSsrc() : 0;
}

uint32_t IceTransportController::GetVideoRtxSsrc(
    const std::string& channel_name) {
  std::shared_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second ||
      it->second->type != StreamType::kVideo || !it->second->transceiver) {
    return 0;
  }
  return it->second->transceiver->GetRtxSsrc();
}

uint32_t IceTransportController::AddAudioSendChannel(
    const std::string& channel_name) {
  std::unique_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it != stream_senders_.end() && it->second) {
    uint32_t ssrc =
        it->second->transceiver ? it->second->transceiver->GetSsrc() : 0;
    LOG_ERROR("Stream sender [{}] already exists with ssrc [{}]", channel_name,
              ssrc);
    return ssrc;
  }

  auto& context = stream_senders_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kAudio;
    context->direction = StreamDirection::kSend;
  }
  if (!context->transceiver) {
    context->transceiver = std::make_shared<AudioChannelSend>(
        channel_name, clock_, ice_agent_, ice_io_statistics_);
    if (!context->transceiver) {
      LOG_ERROR("Audio stream sender [{}] create failed", channel_name);
      return -1;
    }
    context->ssrc = context->transceiver->GetSsrc();
  }
  return context->transceiver ? context->transceiver->GetSsrc() : 0;
}

uint32_t IceTransportController::AddDataSendChannel(
    const std::string& channel_name, bool reliable) {
  std::unique_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it != stream_senders_.end() && it->second) {
    uint32_t ssrc =
        it->second->transceiver ? it->second->transceiver->GetSsrc() : 0;
    LOG_ERROR("Stream sender [{}] already exists with ssrc [{}]", channel_name,
              ssrc);
    return ssrc;
  }

  auto& context = stream_senders_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kData;
    context->direction = StreamDirection::kSend;
    context->reliable = reliable;
  }
  if (!context->transceiver) {
    context->transceiver = std::make_shared<DataChannelSend>(
        channel_name, ice_agent_, ice_io_statistics_, reliable);
    if (!context->transceiver) {
      LOG_ERROR("Data stream sender [{}] create failed", channel_name);
      return -1;
    }
    context->ssrc = context->transceiver->GetSsrc();
  }
  return context->transceiver ? context->transceiver->GetSsrc() : 0;
}

uint32_t IceTransportController::AddVideoReceiveChannel(
    const std::string& channel_name, uint32_t ssrc, uint32_t rtx_ssrc) {
  std::unique_lock lock(stream_receivers_mutex_);
  auto it = stream_receivers_.find(channel_name);
  if (it != stream_receivers_.end() && it->second) {
    LOG_ERROR("Stream receiver [{}] already exists with ssrc [{}]",
              channel_name, ssrc);
    return ssrc;
  }
  auto& context = stream_receivers_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kVideo;
    context->direction = StreamDirection::kReceive;
    context->ssrc = ssrc;
    context->controller_clock = clock_;
    if (rtx_ssrc != 0 && rtx_ssrc != ssrc) {
      context->rtx_ssrc = rtx_ssrc;
    }
    ssrc_to_name_[ssrc] = channel_name;
    if (context->rtx_ssrc.has_value()) {
      ssrc_to_name_[*context->rtx_ssrc] = channel_name;
    }
  }

  if (!context->transceiver) {
    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    auto backlog = std::make_shared<DecodeBacklog>();
    auto video_channel = std::make_shared<VideoChannelReceive>(
        channel_name, ssrc, context->rtx_ssrc.value_or(0), clock_, ice_agent_,
        ice_io_statistics_,
        [weak_self, channel_name, backlog](std::unique_ptr<ReceivedFrame> frame) {
          if (auto self = weak_self.lock()) {
            backlog->last_submission_ms = self->clock_->CurrentTimeMs();
            self->OnReceiveCompleteFrame(std::move(frame), channel_name,
                                         std::make_shared<DecodeReservation>(backlog));
          }
        });
    backlog->receiver = video_channel;
    video_channel->SetFrameAdmissionFunc([weak_self, backlog](bool keyframe) {
      auto self = weak_self.lock();
      if (!self || !self->is_running_.load() || !self->task_queue_decode_) return false;
      // Hardware submissions outlive the task that submitted them. Count
      // reservations per stream until callback delivery or cancellation.
      const int pending = backlog->pending.load(std::memory_order_acquire);
      const int queued = self->inline_decode_enabled_
          ? backlog->on_worker.load(std::memory_order_acquire)
          : self->task_queue_decode_->PendingTasks();
      if (queued >= kMaxDecodeBacklog) return false;
      if (pending < kMaxPendingDecodeOutputs) return true;
      // A decoder which lost its output callbacks needs a fresh IDR to
      // reset. Allow one recovery task after the normal output timeout.
      return keyframe && queued == 0 && pending == kMaxPendingDecodeOutputs &&
             self->clock_->CurrentTimeMs() - backlog->last_submission_ms >=
                 video_recovery::kDecodeOutputTimeoutMs;
    });
    video_channel->SetVideoJitterBufferDisabled(
        video_jitter_buffer_disabled_.load(std::memory_order_relaxed));
    const int gap_compensation_mode =
        video_gap_compensation_mode_.load(std::memory_order_relaxed);
    if (gap_compensation_mode >= 0) {
      video_channel->SetVideoGapCompensation(gap_compensation_mode != 0);
    }
    const auto path = network_path_.load(std::memory_order_acquire);
    if (path != NetworkPath::kUnknown) {
      video_channel->SetRelayPath(path == NetworkPath::kRelay);
    }
    video_channel->SetMaxFrameRate(
        pacing_max_frame_rate_.load(std::memory_order_relaxed));
    context->transceiver = std::move(video_channel);
  }

  return ssrc;
}

uint32_t IceTransportController::AddAudioReceiveChannel(
    const std::string& channel_name, uint32_t ssrc) {
  std::unique_lock lock(stream_receivers_mutex_);
  auto it = stream_receivers_.find(channel_name);
  if (it != stream_receivers_.end() && it->second) {
    LOG_ERROR("Stream receiver [{}] already exists with ssrc [{}]",
              channel_name, ssrc);
    return ssrc;
  }
  auto& context = stream_receivers_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kAudio;
    context->direction = StreamDirection::kReceive;
    context->ssrc = ssrc;
    context->controller_clock = clock_;
    ssrc_to_name_[ssrc] = channel_name;
  }

  if (!context->transceiver) {
    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    context->transceiver = std::make_shared<AudioChannelReceive>(
        channel_name, ssrc, clock_, ice_agent_, ice_io_statistics_,
        [this, weak_self, channel_name](const char* data, size_t size,
                                        AudioPlayoutKind kind) {
          if (auto self = weak_self.lock()) {
            OnReceiveCompleteAudio(data, size, channel_name, kind);
          }
        });
    if (!context->transceiver) {
      LOG_ERROR("Audio stream receiver [{}:{}] create failed", channel_name,
                ssrc);
      return 0;
    }
  }

  return ssrc;
}

uint32_t IceTransportController::AddDataReceiveChannel(
    const std::string& channel_name, uint32_t ssrc, bool reliable) {
  std::unique_lock lock(stream_receivers_mutex_);
  auto it = stream_receivers_.find(channel_name);
  if (it != stream_receivers_.end() && it->second) {
    LOG_ERROR("Stream receiver [{}] already exists with ssrc [{}]",
              channel_name, ssrc);
    return ssrc;
  }
  auto& context = stream_receivers_[channel_name];
  if (!context) {
    context = std::make_shared<StreamContext>();
    context->name = channel_name;
    context->type = StreamType::kData;
    context->direction = StreamDirection::kReceive;
    context->ssrc = ssrc;
    context->reliable = reliable;
    ssrc_to_name_[ssrc] = channel_name;
  }

  if (!context->transceiver) {
    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    context->transceiver = std::make_shared<DataChannelReceive>(
        channel_name, ssrc, ice_agent_, ice_io_statistics_,
        [this, weak_self, channel_name](const char* data, size_t size) {
          if (auto self = weak_self.lock()) {
            OnReceiveCompleteData(data, size, channel_name);
          }
        },
        reliable);
    if (!context->transceiver) {
      LOG_ERROR("Data stream receiver [{}:{}] create failed", channel_name,
                ssrc);
      return 0;
    }
  }

  return ssrc;
}

bool IceTransportController::CheckStreamContext(
    const std::string& channel_name,
    const std::shared_ptr<StreamContext>& context, StreamType expected) {
  if (!context) {
    LOG_ERROR("Stream context [{}] not found", channel_name);
    return false;
  }

  if (!context->transceiver) {
    LOG_ERROR("Stream transceiver [{}] not found", channel_name);
    return false;
  }

  if (context->type != expected) {
    LOG_ERROR("Stream [{}] has the wrong media type", channel_name);
    return false;
  }
  if (expected == StreamType::kAudio && !context->codec) {
    LOG_ERROR("Stream codec [{}] not found", channel_name);
    return false;
  }

  return true;
}

int IceTransportController::SendEncodedVideo(const MiniRtcEncodedVideo& input,
                                            const std::string& channel,
                                            MiniRtcEncoderFeedback& feedback) {
  std::unique_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel);
  const bool matches =
      (input.codec == MiniRtcVideoCodec::H264 && video_codec_type_ == VideoCodecType::H264) ||
      (input.codec == MiniRtcVideoCodec::H265 && video_codec_type_ == VideoCodecType::H265);
  if (!is_running_.load() || !matches ||
      it == stream_senders_.end() || !it->second ||
      !CheckStreamContext(channel, it->second, StreamType::kVideo)) return -1;
  auto context = it->second;
  const auto generation = context->video_settings_generation;
  const int64_t now = clock_->CurrentTimeMs();
  context->last_capture_time = now;
  ++context->video_stage_in_total;
  ++context->capture_input_frame_total;
  feedback.target_bitrate_bps =
      context->desired_target_bitrate.value_or(media_config_.init_bitrate);

  // An already encoded P frame cannot be dropped like a raw picture. Bound
  // latency at the pacer, then start a new chain before admitting any deltas.
  const bool relay = network_path_.load() == NetworkPath::kRelay;
  const int64_t admission_ms = DesktopFrameAdmissionQueueMs(relay);
  const bool congested = paced_sender_ && context->external_admission.Congested(
      now, paced_sender_->ExpectedQueueTime() >= TimeDelta::Millis(admission_ms),
      paced_sender_->OldestPacketWaitTime() >= TimeDelta::Millis(DesktopPacerQueueLimitMs(relay)),
      admission_ms);
  if (video_send_paused_ || !media_transport_ready_.load() ||
      feedback.target_bitrate_bps <= 0 || congested) {
    if (congested) ++context->video_stage_drop_pacer_total;
    context->external_needs_idr = true;
    return 1;
  }
  if (context->source_width != static_cast<int>(input.width) ||
      context->source_height != static_cast<int>(input.height))
    context->external_needs_idr = true;
  if (context->external_needs_idr && !input.idr) {
    feedback.request_idr = true;
    return 1;
  }
  {
    std::lock_guard force_lock(force_i_frame_streams_mutex_);
    const bool pending = force_i_frame_streams_.erase(channel) != 0;
    feedback.request_idr = (b_force_i_frame_.exchange(false) || pending) && !input.idr;
  }
  context->external_needs_idr = false;
  context->target_width = context->source_width = input.width;
  context->target_height = context->source_height = input.height;
  context->video_rate_control.OnEncoderInput(now);
  ++context->video_stage_encode_calls_total;
  ++context->video_stage_encode_callbacks_total;
  lock.unlock();

  const int64_t encoded_us = clock_->CurrentTimeUs();
  EncodedFrame frame(input.data, input.size, input.width, input.height);
  frame.SetCapturedTimestamp(input.captured_timestamp_us > 0 &&
                             input.captured_timestamp_us <= encoded_us
                                 ? input.captured_timestamp_us : encoded_us);
  frame.SetEncodedTimestamp(encoded_us);
  frame.SetEncodedWidth(input.width);
  frame.SetEncodedHeight(input.height);
  frame.SetFrameType(input.idr ? kVideoFrameKey : kVideoFrameDelta);
  // Same RTP packetizer, SRTP, repair, rate accounting and pacing as internal codecs.
  bool submitted = false;
  OnVideoEncoded(channel, context, 0, false, frame, generation, &submitted);
  if (!submitted) {
    lock.lock();
    context->external_needs_idr = true;
    feedback.request_idr = true;
    return 1;
  }
  return 0;
}

int IceTransportController::SendVideo(const MiniRtcVideoFrame* video_frame,
                                      const std::string& channel_name) {
  if (!is_running_.load()) {
    return -1;
  }

  const MiniRtcNativeVideoFrame* native_frame =
      GetNativeVideoFrameInput(video_frame);
  size_t required_cpu_size = 0;
  const bool valid_cpu_frame =
      video_frame &&
      GetNv12FrameSize(video_frame->width, video_frame->height,
                       &required_cpu_size) &&
      video_frame->data && video_frame->size >= required_cpu_size;
  if (!native_frame && !valid_cpu_frame) {
    LOG_ERROR("Invalid video frame for stream [{}]", channel_name);
    return -1;
  }

  std::unique_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second) {
    if (!is_running_.load()) {
      return -1;
    }
    LOG_ERROR("Failed to find stream sender [{}]", channel_name);
    return -1;
  }
  auto& context = it->second;
  if (!CheckStreamContext(channel_name, context, StreamType::kVideo)) {
    return -1;
  }

  context->video_stage_in_total.fetch_add(1, std::memory_order_relaxed);
  const int64_t now_ms = clock_->CurrentTimeMs();
#ifdef _WIN32
  if (now_ms >= context->next_capture_sample_ms) {
    context->next_capture_sample_ms = now_ms + 2000;
    HANDLE sample = OpenEventW(SYNCHRONIZE, FALSE, L"Local\\FarlinkCaptureMetrics");
    if (sample) CloseHandle(sample);
    if (sample || now_ms >= context->next_capture_summary_ms) {
      context->next_capture_summary_ms = now_ms + 10000;
      LOG_INFO("Capture stages: target_fps={} width={} height={} {}",
               media_config_.max_frame_rate, context->source_width,
               context->source_height, FormatVideoSendStageFields(*context));
    }
  }
#endif
  // Inter-arrival gap for the stall clock's silent-capture rule below: the
  // encoder cannot be blamed for time in which no frame was offered at all.
  // Capture-thread-only field, so a plain timestamp is correct.
  const int64_t arrival_gap_ms =
      context->video_stage_prev_arrival_ms == 0
          ? 0
          : now_ms - context->video_stage_prev_arrival_ms;
  context->video_stage_prev_arrival_ms = now_ms;
  if (video_send_paused_) {
    context->video_stage_drop_paused_total.fetch_add(1, std::memory_order_relaxed);
    // Paused frames never reach the encoder by policy: a pause window is not
    // encoder-eligible time, so the stall clock restarts rather than runs.
    if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) != 0)
      context->video_stage_encode_eligible_since_ms.store(now_ms, std::memory_order_relaxed);
    return 0;
  }
  context->last_capture_time = clock_->CurrentTimeMs();
  // Encoder minimum rates must not defeat an exhausted transport allocation.
  if (context->desired_target_bitrate && *context->desired_target_bitrate <= 0) {
    context->video_stage_drop_bitrate_total.fetch_add(1, std::memory_order_relaxed);
    // Same reasoning as the pause guard: bitrate-exhausted starvation is not
    // encoder-eligible time.
    if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) != 0)
      context->video_stage_encode_eligible_since_ms.store(now_ms, std::memory_order_relaxed);
    return 0;
  }

  // ICE can become usable before DTLS has installed the SRTP sessions. Do not
  // copy, encode or queue video while the pacer is unable to send it. Keep
  // pending key-frame requests intact for the first frame after readiness.
  if (!media_transport_ready_.load()) {
    context->video_stage_drop_not_ready_total.fetch_add(1, std::memory_order_relaxed);
    // Transport-down starvation is not encoder-eligible time: without this
    // restart a transport flap after first admission would false-fire the
    // WARN against an encoder that simply had nothing to encode.
    if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) != 0)
      context->video_stage_encode_eligible_since_ms.store(now_ms, std::memory_order_relaxed);
    context->video_send_diagnostics.EndAdmissionRun();
    return 0;
  }

  // One-shot stall evidence on the capture thread — the one place that still
  // runs when the encode queue is hung inside codec creation or a driver call
  // (later frames then die at the encode-queue guard, and the teardown line
  // may never print either). Positioning invariant: the check must stay ahead
  // of every guard a hung encoder can cause (encode-queue backpressure above
  // all), but BEHIND the three guards a hung encoder cannot cause — paused,
  // bitrate-exhausted, transport-not-ready — because frames dying there must
  // restart the clock without ever evaluating it, and a sparse or gapped
  // frame stream must never face the check with a stale watermark.
  // Scope: this WARN covers only "this stream has never produced an encoded
  // frame" — after the first output it is intentionally off for the rest of
  // the session, so a mid-session encoder hang is NOT detected here.
  // The clock starts at the first frame admitted to the encode queue and
  // restarts (a) whenever a frame dies at one of the three non-encoder-fault
  // guards above, or at the fourth one — the in-task transport-not-ready
  // guard on the encode-queue thread — and (b) when the gap since the
  // previous offered frame exceeds kVideoStallArrivalGapMs — capture silences
  // (lock, display sleep, secure desktop; the app itself anticipates them
  // with kCaptureResumeKeyFrameGapMs) are not encoder-eligible time because
  // the encoder cannot produce output from frames it never received. The
  // result: the WARN needs 5 s of continuous encoder-eligible time with zero
  // output — whether frames are being admitted or dying at the encode-queue
  // guard, which is precisely the hung-encoder signature.
  // Zero-output evidence is THIS stream's own callback count, not the
  // transport-global encoded counter: on a multi-display host one healthy
  // stream must not suppress the WARN for a stuck sibling.
  // Known limit, stated honestly: on a capturer that delivers frames only on
  // content change with no static re-emission, offered-frame spacing between
  // 1.5 s and 5 s restarts the clock on every arrival even though those
  // arrivals are also admitted — a hung encoder there can go unreported by
  // this WARN, and a capture silence straddling a hang grants up to 5 s of
  // extra slack after each resume. The Windows DXGI capturer re-emits static
  // frames every 65 ms (kStaticRefreshInterval), so the wave-6 shape this
  // WARN exists for is covered; on such capturers the teardown `Video send
  // stages` line still exposes the mismatch as encode_calls vs
  // encode_callbacks.
  if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) != 0 &&
      arrival_gap_ms > kVideoStallArrivalGapMs) {
    context->video_stage_encode_eligible_since_ms.store(now_ms, std::memory_order_relaxed);
  }
  const int64_t encode_eligible_since_ms =
      context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed);
  if (context->video_stage_encode_callbacks_total.load(std::memory_order_relaxed) == 0 &&
      encode_eligible_since_ms != 0 &&
      now_ms - encode_eligible_since_ms >= 5000 &&
      !context->video_stage_stall_warned.exchange(true, std::memory_order_relaxed)) {
    LOG_WARN("Video send stalled: remote={} stream={} {} since_encode_eligible_ms={}",
             remote_user_id_, channel_name,
             FormatVideoSendStageFields(*context),
             now_ms - encode_eligible_since_ms);
  }

  if (task_queue_encode_) {
    // D6a: admit frames against the stream's current effective cap, which the
    // adaptation tick may have stepped below the configured ceiling. When the
    // ladder is disabled this resolves to the static max_frame_rate unchanged.
    const int effective_fps_cap = EffectiveFrameRateCap(context);
    if (!video_frame_cadences_[channel_name].Accept(
            clock_->CurrentTimeUs(), effective_fps_cap)) {
      context->video_stage_drop_cadence_total.fetch_add(1, std::memory_order_relaxed);
      return 0;
    }
    context->capture_input_frame_total.fetch_add(1,
                                                 std::memory_order_relaxed);
    {
      bool keyframe_pending = b_force_i_frame_.load();
      if (!keyframe_pending) {
        std::lock_guard<std::mutex> keyframe_lock(force_i_frame_streams_mutex_);
        keyframe_pending = force_i_frame_streams_.count(channel_name) != 0;
      }
      if (!context->desired_target_bitrate) {
        context->video_rate_control.SetRates(media_config_.init_bitrate,
                                            media_config_.min_bitrate, 0);
      }
      if (context->video_rate_control.DropFrame(
              clock_->CurrentTimeUs(), effective_fps_cap,
              keyframe_pending, !IsLocalScreen())) {
        context->video_stage_drop_rate_control_total.fetch_add(1, std::memory_order_relaxed);
        return 0;
      }
    }
    if (media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
        paced_sender_) {
      const auto expected_queue = paced_sender_->ExpectedQueueTime();
      const auto oldest_wait = paced_sender_->OldestPacketWaitTime();
      const bool is_relay =
          network_path_.load(std::memory_order_relaxed) == NetworkPath::kRelay;
      const bool expected_queue_full =
          expected_queue >=
          TimeDelta::Millis(DesktopFrameAdmissionQueueMs(is_relay));
      const bool oldest_packet_expired =
          oldest_wait >= TimeDelta::Millis(DesktopPacerQueueLimitMs(is_relay));
      context->video_send_diagnostics.OnAdmission(
          clock_->CurrentTimeMs(), expected_queue_full || oldest_packet_expired,
          expected_queue.ms(), oldest_wait.ms());
      if (expected_queue_full || oldest_packet_expired) {
        // Remote desktop frames expire quickly. Stop admitting new frames
        // while the packet queue drains, and retain both sampled causes when
        // the queue's expected delay and oldest packet exceed their limits.
        context->RecordPacerRejection(expected_queue_full,
                                      oldest_packet_expired);
        context->video_stage_drop_pacer_total.fetch_add(1, std::memory_order_relaxed);
        return 0;
      }
    }

    // Reject coalesced frames before copying the full desktop buffer. At 4K,
    // copying frames that are known to be dropped can consume hundreds of MB/s
    // and slow the capture callback itself below its configured frame rate.
    //
    // The hardware encoder is asynchronous: Encode() returns right after
    // submission and the output callback fires later on another thread, so the
    // generic task-queue depth never reflects frames still inside the hardware
    // pipeline. Gate admission on the encoder's own in-flight count: only admit
    // a frame once the encoder has almost drained the previous one, which is
    // what makes the queue latest-frame-wins — a fresher frame is never stuck
    // behind a stale one inside the hardware. Synchronous encoders report zero
    // in-flight by contract, so this gate never triggers for them and their
    // behaviour is unchanged. The encoder object is kept alive by copying the
    // shared_ptr while holding stream_senders_mutex_ (the same mutex every
    // codec assignment is made under), and FramesInFlight() itself is a
    // lock-free atomic read, so this is safe on the capture thread.
    //
    // The in-flight limit is a latency budget, not a frame count. Scaling it
    // up for high frame rates was evaluated after VideoToolbox pipeline
    // latency proved resolution-dependent: when the hardware pipeline is the
    // throughput limit, a deeper admission window cannot deliver more frames —
    // the backpressure simply migrates into the blocking submit call inside
    // the encoder — and the extra pipeline depth inflates delivery latency of
    // the frames that do arrive (a measured 25-50 ms regression at 144 fps
    // for zero throughput gain). The fixed two-frame budget keeps the queue
    // latest-frame-wins.
    constexpr int kMaxEncodeFramesInFlight = 2;
    int frames_in_flight = 0;
    if (context->codec) {
      std::shared_ptr<MediaCodec> codec = context->codec;
      frames_in_flight = codec->FramesInFlight();
    }
    const bool encode_queue_pending =
        task_queue_encode_->PendingTasks() > 0 ||
        encode_queue_admissions_in_flight_.load(std::memory_order_acquire) > 0;
    const bool encoder_in_flight_full =
        frames_in_flight >= kMaxEncodeFramesInFlight;
    if (encode_queue_pending || encoder_in_flight_full) {
#ifdef _WIN32
      // DXGI may offer more fresh pictures than the 120/144 Hz cap. Do
      // not drop the next available scan for a slot never sent to NVENC.
      if (effective_fps_cap >= 90)
        video_frame_cadences_[channel_name].EncoderBusy();
#endif
      context->encode_queue_dropped_frame_total.fetch_add(
          1, std::memory_order_relaxed);
      context->video_stage_drop_encode_queue_total.fetch_add(
          1, std::memory_order_relaxed);
      if (encode_queue_pending) {
        context->encode_queue_dropped_pending_tasks_total.fetch_add(
            1, std::memory_order_relaxed);
      } else {
        context->encode_queue_dropped_in_flight_total.fetch_add(
            1, std::memory_order_relaxed);
      }
      return 0;
    }

    // 0 Hz screenshare: suppress pixel-identical frames BEFORE the RawFrame
    // copy/allocation. Runs on the capture thread under stream_senders_mutex_,
    // which is the same lock guarding every other StreamContext field the
    // controller ticks read. A pending key-frame request always passes so
    // FIR/PLI responses are never suppressed, including while idle.
    if (zero_hz_screenshare_enabled_ &&
        media_config_.video_content_type ==
            MiniRtcVideoContentType::ScreenContent) {
      bool keyframe_pending = b_force_i_frame_.load();
      if (!keyframe_pending) {
        std::lock_guard<std::mutex> keyframe_lock(force_i_frame_streams_mutex_);
        keyframe_pending = force_i_frame_streams_.count(channel_name) != 0;
      }
      const bool was_idle = context->zero_hz_detector.idle();
      const auto verdict = context->zero_hz_detector.Evaluate(
          video_frame, native_frame, clock_->CurrentTimeMs(),
          keyframe_pending);
      if (was_idle && !context->zero_hz_detector.idle()) {
        // Wake transition: the encoded frame-rate windows still hold
        // heartbeat-rate (~2 fps) samples from the idle period. Without a
        // reset they would read as encoder failure for up to three seconds
        // after wake and trigger a spurious resolution downgrade exactly
        // when interactive content returns. The reset only clears rate
        // measurements; bitrate, resolution and keyframe state survive.
        context->ResetEncodedFrameRateTracking();
        context->post_upgrade_protection_until_ms = 0;
      }
      if (verdict == ZeroHzFrameDetector::Verdict::kDrop) {
        context->zero_hz_dropped_frame_total.fetch_add(
            1, std::memory_order_relaxed);
        context->video_stage_drop_zero_hz_total.fetch_add(
            1, std::memory_order_relaxed);
        return 0;
      }
      if (verdict == ZeroHzFrameDetector::Verdict::kHeartbeat) {
        context->zero_hz_heartbeat_frame_total.fetch_add(
            1, std::memory_order_relaxed);
      }
      if (verdict == ZeroHzFrameDetector::Verdict::kQualityRefresh) {
        // Motion just settled: hand the encoder a one-shot hint so the
        // first frame the user actually stops to read encodes at crisp
        // quality. The hint itself is thread-safe by contract (implement-
        // ations arm an atomic consumed inside Encode), so calling it on
        // the capture thread adds no queue hop and no encode-queue work —
        // the very next admitted frame is the refined one. The frame still
        // encodes through the normal admission path below; only the hint
        // rides along.
        if (context->codec) {
          std::shared_ptr<MediaCodec> codec = context->codec;
          codec->RequestQualityRefresh();
        }
      }
    }

    const uint32_t frame_width =
        native_frame ? native_frame->width : video_frame->width;
    const uint32_t frame_height =
        native_frame ? native_frame->height : video_frame->height;
    const int64_t captured_timestamp_us =
        video_frame->captured_timestamp != 0
            ? static_cast<int64_t>(video_frame->captured_timestamp)
            : clock_->CurrentTimeUs();

    // Adapt against the viewer's useful source size. This keeps recovery and
    // bandwidth probes from repeatedly trying to exceed the viewport ceiling.
    const auto [source_width, source_height] = FitVideoResolution(
        frame_width, frame_height, video_resolution_width_,
        video_resolution_height_);
    if (context->source_width <= 0 || context->source_height <= 0 ||
        context->source_width != source_width ||
        context->source_height != source_height) {
      if (context->startup_keyframe_pending) {
        context->FinishStartupKeyframe();
      }
      context->source_width = source_width;
      context->source_height = source_height;
      context->source_resolution_initialized_ms = clock_->CurrentTimeMs();
      context->initial_resolution_recovery = true;
      context->native_resolution_probe_attempted = false;
      context->keyframe_limited_upgrade = false;
      context->keyframe_failed_pixels = 0;
      context->keyframe_failed_bytes = 0;
      context->keyframe_failure_ms = 0;
      context->keyframe_same_resolution_retry = false;
      context->keyframe_resolution_recovery.reset();
      // A new source geometry forms a different strict-aspect ladder, so the
      // throughput learned on the previous one no longer applies. This also
      // resets the re-probe backoff ladder.
      context->encoder_throughput_ceiling.Clear();
      context->ResetPendingBandwidthMapping();
      context->ResetResolutionUpgradeProbe();
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      context->post_upgrade_protection_until_ms = 0;
    }

    // Consume a key-frame request only after this frame is known to be
    // accepted by the encode queue. Otherwise a busy queue would drop both
    // the captured frame and the one-shot FIR request.
    bool force_i_frame = false;
    if (b_force_i_frame_.exchange(false)) {
      force_i_frame = true;
    }
    {
      std::lock_guard<std::mutex> lock(force_i_frame_streams_mutex_);
      auto it_force = force_i_frame_streams_.find(channel_name);
      if (it_force != force_i_frame_streams_.end()) {
        force_i_frame = true;
        force_i_frame_streams_.erase(it_force);
      }
    }

    if (!IsLocalScreen() && UsesKeyframeSizeBudget(media_config_)) {
      int video_count = 0;
      const int64_t now_ms = clock_->CurrentTimeMs();
      for (const auto& [_, sender] : stream_senders_) {
        if (!sender) continue;
        if (sender->type == StreamType::kVideo &&
            (sender == context ||
             (sender->last_capture_time &&
              now_ms - *sender->last_capture_time < 100))) {
          ++video_count;
        }
      }
      const int64_t video_bitrate = video_transport_bitrate_bps_.load();
      // Count captured streams even before their first encoded output, but do
      // not reserve startup bandwidth for configured, idle displays.
      const int64_t stream_bitrate = video_bitrate / std::max(1, video_count);
      const int64_t frame_bitrate = std::max<int64_t>(
          1, std::min<int64_t>(
                 stream_bitrate,
                 context->desired_target_bitrate.value_or(stream_bitrate)));
      const bool startup_keyframe =
          PrepareStartupKeyframe(context, frame_bitrate, &force_i_frame);

      if (!startup_keyframe && force_i_frame && resolution_adapter_) {
        int width = 0;
        int height = 0;
        if (resolution_adapter_->GetResolution(
                static_cast<int>(frame_bitrate), context->source_width,
                context->source_height, &width, &height) == 0 &&
            width < context->target_width.value_or(context->source_width) &&
            height < context->target_height.value_or(context->source_height)) {
          NoteKeyframeBudgetFailure(context, width, height);
          // This limits the next keyframe, not the confirmed network ceiling.
          context->last_resolution_change_ms = clock_->CurrentTimeMs();
          context->ResetEncodedFrameRateTracking();
          context->ResetEncoderQualityTracking();
          context->ResetEncodeQueueDelayTracking();
          context->post_upgrade_protection_until_ms = 0;
        }
      }
    }

    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    std::weak_ptr<StreamContext> weak_context = context;
    std::shared_ptr<TaskQueueLockFree> encode_queue = task_queue_encode_;

#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
    const bool sample_timings = get_logger()->should_log(spdlog::level::debug);
    const uint64_t timing_generation = context->encode_timing_generation;
#endif
    const uint64_t settings_generation = context->video_settings_generation;
    // Clamp even the first frame and any stale adaptation target after a
    // display/viewport change. Scaling happens once, on the encode queue.
    // FitVideoResolution already produces even dimensions that preserve the
    // source aspect as exactly as even sizing allows, which is what the
    // resolution ladder selects as well, so the clamped size is used
    // directly with no further adjustment.
    const auto target_resolution = VideoAdaptationPolicy::OutputSize(
        source_width, source_height,
        context->target_width.value_or(source_width),
        context->target_height.value_or(source_height), IsLocalScreen());
    const int target_width = target_resolution.first;
    const int target_height = target_resolution.second;
    // Encoder-eligible clock arming for the stall detector: at this point the
    // frame has passed every capture-thread drop guard (pause, bitrate,
    // not-ready, cadence, rate-control, pacer, encode-queue, zero-hz) and its
    // encode task is posted below. Frames counted in any capture-thread
    // drop_* counter return before reaching here and never arm it (the
    // non-encoder-fault ones restart it instead; see the guard bodies).
    if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) == 0) {
      context->video_stage_encode_eligible_since_ms.store(clock_->CurrentTimeMs(),
                                                          std::memory_order_relaxed);
    }
    // Reserve the encode admission slot before unlocking stream_senders_mutex_
    // so another capture thread cannot pass the pending-task gate during the
    // multi-MB CPU RawFrame copy prior to PostTask().
    encode_queue_admissions_in_flight_.fetch_add(1, std::memory_order_acq_rel);
    struct EncodeAdmissionGuard {
      std::atomic<int>* counter;
      ~EncodeAdmissionGuard() {
        if (counter) counter->fetch_sub(1, std::memory_order_acq_rel);
      }
    } encode_admission_guard{&encode_queue_admissions_in_flight_};
    lock.unlock();
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
    using StageClock = std::chrono::steady_clock;
    const auto copy_start =
        sample_timings ? StageClock::now() : StageClock::time_point{};
#endif
    RawFrame raw_frame =
        native_frame
            ? RawFrame(*native_frame)
            : RawFrame(reinterpret_cast<const uint8_t*>(video_frame->data),
                       video_frame->size, video_frame->width,
                       video_frame->height);
    raw_frame.SetCapturedTimestamp(captured_timestamp_us);
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
    if (sample_timings) {
      const auto copy_us =
          std::chrono::duration_cast<std::chrono::microseconds>(
              StageClock::now() - copy_start)
              .count();
      if (auto ctx = weak_context.lock()) {
        std::unique_lock stat_lock(stream_senders_mutex_);
        ctx->encode_copy_timing.Add(clock_->CurrentTimeMs(), copy_us,
                                    kQueueDelayWindowMs);
      }
    }
#endif
    encode_queue->PostTask([weak_self, weak_context, encode_queue, channel_name,
                            force_i_frame, target_width, target_height, settings_generation,
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
                            sample_timings, timing_generation,
#endif
                            frame = std::move(raw_frame)]() mutable {
      auto self = weak_self.lock();
      auto context = weak_context.lock();
      if (!self || !context || !self->is_running_.load()) {
        return;
      }

      {
        std::shared_lock lock(self->stream_senders_mutex_);
        if (self->video_send_paused_ ||
            context->video_settings_generation != settings_generation) {
          context->video_stage_drop_task_generation_total.fetch_add(1, std::memory_order_relaxed);
          return;
        }
      }
      // The transport may have become unavailable after frame admission.
      // Restore the request consumed above so the next frame can resync.
      if (!self->media_transport_ready_.load()) {
        context->video_stage_drop_task_not_ready_total.fetch_add(1, std::memory_order_relaxed);
        // Same restart as the capture-thread not-ready guard, here on the
        // encode-queue thread: transport-down starvation is not
        // encoder-eligible time. The watermark is atomic and every writer
        // stores its own current timestamp, so the cross-thread write needs
        // no further synchronization (see the field comment).
        if (context->video_stage_encode_eligible_since_ms.load(std::memory_order_relaxed) != 0)
          context->video_stage_encode_eligible_since_ms.store(
              self->clock_->CurrentTimeMs(), std::memory_order_relaxed);
        self->FullIntraRequest(channel_name);
        return;
      }

#if defined(MINIRTC_DESKTOP_HEVC)
      // Only a negotiated 4:2:0 HEVC peer can switch to Main10. Keep the
      // normal low-latency SDR encoder for all other 4:2:0 input.
      const auto* native = frame.NativeFrame();
      const bool main10 = native && native->type == MiniRtcNativeVideoFrameCpuI444 &&
          native->payload.cpu_i444.hdr10 && self->video_codec_type_ == VideoCodecType::H265 &&
          self->media_config_.video_chroma_format == MiniRtcVideoChromaFormat::Yuv420;
      if (main10 != context->hdr_main10) {
        std::shared_ptr<MediaCodec> retired;
        std::unique_lock lock(self->stream_senders_mutex_);
        retired = std::move(context->codec);
        context->hdr_main10 = main10;
        context->next_codec_attempt_ms = 0;
        context->encoder_input_cadence.Reset();
        force_i_frame = true;
      }
#endif
      if (!context->codec && !self->CreateVideoCodec(context, target_width, target_height)) {
        context->video_stage_drop_codec_create_total.fetch_add(1, std::memory_order_relaxed);
        if (force_i_frame) self->FullIntraRequest(channel_name);
        return;
      }
      bool needs_scaling =
          target_width > 0 && target_height > 0 &&
          (target_width < frame.Width() || target_height < frame.Height());
      if (needs_scaling && frame.NativeFrame() &&
          context->codec->SupportsNativeFrameInput(frame.NativeFrame()->type)) {
#if defined(__APPLE__) && TARGET_OS_OSX
        // Scale IOSurface-backed capture frames on the GPU into a pooled
        // CVPixelBuffer that the encoder consumes without a CPU round trip.
        // TryScale returns false for non-CVPixelBuffer payloads and for any
        // transfer failure, so the materialize+CPU-scale fallback below keeps
        // covering every other input.
        if (frame.NativeFrame()->type == MiniRtcNativeVideoFrameCVPixelBuffer &&
            self->cv_pixel_buffer_scaler_ &&
            self->cv_pixel_buffer_scaler_->TryScale(
                frame, static_cast<uint32_t>(target_width),
                static_cast<uint32_t>(target_height))) {
          needs_scaling = false;
        }
#endif
#if defined(MINIRTC_DESKTOP_HEVC)
        if (needs_scaling && context->codec->SupportsNativeFrameInput(MiniRtcNativeVideoFrameCpuI444)) {
          if (!ScaleI444(frame, target_width, target_height, context->scaled_i444)) {
            context->video_stage_drop_scale_total.fetch_add(1, std::memory_order_relaxed);
            if (force_i_frame) self->FullIntraRequest(channel_name);
            return;
          }
          needs_scaling = false;
        }
#endif
        if (needs_scaling &&
            frame.TryScaleNativeFrame(target_width, target_height)) {
          needs_scaling = false;
        }
      }
      if (const auto* native_frame = frame.NativeFrame();
          native_frame &&
          (needs_scaling ||
           !context->codec->SupportsNativeFrameInput(native_frame->type))) {
        if (!frame.MaterializeNativeFrame()) {
          context->video_stage_drop_materialize_total.fetch_add(1, std::memory_order_relaxed);
          if (force_i_frame) self->FullIntraRequest(channel_name);
          LOG_ERROR("Failed to materialize native video frame for stream [{}]",
                    channel_name);
          return;
        }
      }
      if (needs_scaling) {
        RawFrame scaled_frame(static_cast<size_t>(target_width) *
                                  target_height * 3 / 2);
        scaled_frame.SetCapturedTimestamp(frame.CapturedTimestamp());
        if (self->resolution_adapter_->ResolutionDowngrade(
                frame, target_width, target_height, scaled_frame) != 0) {
          context->video_stage_drop_scale_total.fetch_add(1, std::memory_order_relaxed);
          if (force_i_frame) self->FullIntraRequest(channel_name);
          LOG_ERROR("Failed to scale video frame from [{}x{}] to [{}x{}]",
                    frame.Width(), frame.Height(), target_width,
                    target_height);
          return;
        }
        frame = std::move(scaled_frame);
      }
      int64_t queue_delay_ms = encode_queue->CurrentTaskQueueDelayMs();
      if (force_i_frame) {
        if (context->codec->ForceIdr() != 0) {
          // Keep the request pending so a transient encoder failure cannot
          // turn a recoverable loss into a long wait for the periodic IDR.
          std::lock_guard<std::mutex> lock(
              self->force_i_frame_streams_mutex_);
          self->force_i_frame_streams_.insert(channel_name);
          LOG_ERROR("Failed to force I frame for stream [{}]", channel_name);
        } else {
          LOG_DEBUG("Force I frame for stream [{}]", channel_name);
        }
      }
#if defined(_WIN32) && defined(MINIRTC_DESKTOP_HEVC)
      // A relay-to-direct upgrade can change the burst budget even when the
      // bitrate is unchanged. Apply on the encode queue, without a new codec.
      if (self->video_codec_type_ == VideoCodecType::H265) {
        context->codec->SetDesktopHevcBurstLimit(LimitDesktopHevcBursts(
            self->network_path_.load(std::memory_order_acquire),
            self->media_config_.video_content_type));
      }
#endif
      self->ApplyVideoBitrateOnEncodeQueue(channel_name, context);
      std::optional<int> input_frame_rate;
      {
        std::unique_lock lock(self->stream_senders_mutex_);
        if (self->video_send_paused_ ||
            context->video_settings_generation != settings_generation) return;
        const int64_t input_time_ms = self->clock_->CurrentTimeMs();
        context->video_rate_control.OnEncoderInput(input_time_ms);
        input_frame_rate = context->encoder_input_cadence.Observe(
            input_time_ms, self->media_config_.max_frame_rate);
      }
      // Already on the encode queue. Feed cadence even when bitrate stayed
      // unchanged, without posting rate tasks that compete with frame work.
      if (input_frame_rate &&
          context->codec->SupportsInputFrameRateUpdates() &&
          context->codec->SetInputFrameRate(*input_frame_rate) == 0) {
        std::unique_lock lock(self->stream_senders_mutex_);
        context->applied_input_frame_rate = *input_frame_rate;
      }
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
      const auto encode_start = sample_timings ? StageClock::now() : StageClock::time_point{};
#endif
      if (!self->first_encode_logged_.exchange(true, std::memory_order_acq_rel)) {
        const int64_t now_us = self->clock_->CurrentTimeUs();
        self->first_encode_time_us_.store(now_us, std::memory_order_release);
        LOG_INFO(
            "First frame handed to encoder: remote={} channel={} "
            "since_ready_ms={}",
            self->remote_user_id_, channel_name, self->MediaReadyElapsedMs());
      }
      context->video_stage_encode_calls_total.fetch_add(1, std::memory_order_relaxed);
      [[maybe_unused]] const int encode_result = context->codec->Encode(
          std::move(frame),
          [weak_self, weak_context, channel_name, queue_delay_ms,
           settings_generation, is_first_callback = true](
              const EncodedFrame& encoded_frame) mutable -> int {
            auto self = weak_self.lock();
            auto context = weak_context.lock();
            if (!self || !context || !self->is_running_.load()) {
              return -1;
            }
            // Fires on the encoder's own thread for async hardware encoders,
            // hence the atomic counters.
            context->video_stage_encode_callbacks_total.fetch_add(
                1, std::memory_order_relaxed);

            {
              std::shared_lock lock(self->stream_senders_mutex_);
              if (context->video_settings_generation != settings_generation) {
                context->video_stage_callback_drop_total.fetch_add(
                    1, std::memory_order_relaxed);
                return 0;
              }
            }
            const bool measure_encode_delay = is_first_callback;
            is_first_callback = false;
            return self->OnVideoEncoded(
                channel_name, context, static_cast<int>(queue_delay_ms),
                measure_encode_delay, encoded_frame, settings_generation);
          });

      if (encode_result < 0) {
        context->video_stage_encode_fail_total.fetch_add(1, std::memory_order_relaxed);
        // Runs on this stream's serial encode queue, so the streak counter
        // needs no synchronization. First failure plus every 300th
        // consecutive one; a successful encode resets it.
        ++context->consecutive_encode_failures;
        if (context->consecutive_encode_failures == 1 ||
            context->consecutive_encode_failures % 300 == 0)
          LOG_WARN(
              "Video encode failed for stream [{}]: encoder=[{}] rc={} "
              "consecutive_failures={}",
              channel_name, context->codec->GetEncoderName(), encode_result,
              context->consecutive_encode_failures);
      } else {
        context->consecutive_encode_failures = 0;
      }
      if (encode_result < 0 && force_i_frame) self->FullIntraRequest(channel_name);
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
      if (!sample_timings) return;
      // Attribute the synchronous encode cost. The health log is emitted from
      // inside the Encode() callback above, so it reports the previous frame's
      // stages; over a one-second window that difference is irrelevant.
      const auto encode_us = std::chrono::duration_cast<std::chrono::microseconds>(
          StageClock::now() - encode_start).count();
      const int64_t encode_finished_ms = self->clock_->CurrentTimeMs();
      int64_t upload_us = 0;
      int64_t submit_us = 0;
      const bool has_stages = encode_result == 0 &&
          context->codec->GetLastEncodeStageTimingUs(&upload_us, &submit_us);
      std::unique_lock lock(self->stream_senders_mutex_);
      if (context->video_settings_generation != settings_generation ||
          context->encode_timing_generation != timing_generation) return;
      context->encode_sync_timing.Add(encode_finished_ms, encode_us,
                                      kQueueDelayWindowMs);
      if (has_stages) {
        context->encoder_upload_timing.Add(encode_finished_ms, upload_us,
                                           kQueueDelayWindowMs);
        context->encoder_submit_timing.Add(encode_finished_ms, submit_us,
                                           kQueueDelayWindowMs);
      }
#endif
    });
  }

  return 0;
}

bool IceTransportController::PrepareStartupKeyframe(
    const std::shared_ptr<StreamContext>& context, int64_t frame_bitrate,
    bool* force_keyframe) {
  // Called under stream_senders_mutex_, after frame admission and transport
  // readiness. Stream lifetime, rather than source size changes, owns this
  // one startup opportunity.
  frame_bitrate = std::max<int64_t>(1, frame_bitrate);
  context->regular_keyframe_size_budget_bytes =
      std::max<int64_t>(MINIRTC_MAX_PAYLOAD_SIZE,
                        frame_bitrate * kDesktopKeyFrameBudgetMs / 8000);
  context->keyframe_size_budget_bytes =
      context->regular_keyframe_size_budget_bytes;
  const int64_t now_ms = clock_->CurrentTimeMs();
  if (!context->startup_resolution_attempted) {
    context->startup_resolution_attempted = true;
    int width = 0, height = 0;
    if (media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
        media_config_.video_degradation_preference ==
            MiniRtcVideoDegradationPreference::Balanced &&
        !context->resolution_upgrade_network_blocked && resolution_adapter_ &&
        resolution_adapter_->GetStartupResolution(context->source_width,
                                                  context->source_height,
                                                  &width, &height) == 0) {
      context->target_width = width;
      context->target_height = height;
      context->startup_keyframe_pending = true;
      context->startup_keyframe_started_ms = now_ms;
      context->awaiting_budget_keyframe = true;
      *force_keyframe = true;
    }
  }
  if (!context->startup_keyframe_pending) return false;
  if (context->resolution_upgrade_network_blocked ||
      now_ms - context->startup_keyframe_started_ms >=
          kStartupKeyFrameTimeoutMs) {
    context->FinishStartupKeyframe();
    *force_keyframe = true;
    return false;
  }
  context->keyframe_size_budget_bytes = std::max<size_t>(
      context->regular_keyframe_size_budget_bytes,
      std::min<int64_t>(kStartupKeyFrameMaxBytes,
                        frame_bitrate * kStartupKeyFrameBudgetMs / 8000));
  return true;
}

void IceTransportController::NoteKeyframeBudgetFailure(
    const std::shared_ptr<StreamContext>& context, int retry_width,
    int retry_height) {
  // The caller holds stream_senders_mutex_. A budget retry may resize several
  // times, but it is one failed trial and must retain the original backoff.
  const bool probing = context->resolution_upgrade_probe_active;
  const int failed_width =
      context->target_width.value_or(context->source_width);
  const int failed_height =
      context->target_height.value_or(context->source_height);
  context->target_width = std::min(retry_width, failed_width);
  context->target_height = std::min(retry_height, failed_height);
  if (probing) {
    context->target_width = std::min(
        *context->target_width, context->resolution_upgrade_probe_base_width);
    context->target_height = std::min(
        *context->target_height, context->resolution_upgrade_probe_base_height);
  }
  if ((!context->awaiting_budget_keyframe ||
       context->keyframe_same_resolution_retry) &&
      (probing || context->mapped_target_width.has_value())) {
    context->BackoffResolutionUpgrade(clock_->CurrentTimeMs());
  } else {
    context->ClearResolutionUpgradeProbe();
  }
  context->keyframe_limited_upgrade = true;
  context->keyframe_same_resolution_retry = false;
  context->awaiting_budget_keyframe = true;
}

void IceTransportController::MaybeDegradeResolutionOnEncodeTime(
    const std::string& channel_name, int queue_delay_ms,
    const EncodedFrame& encoded_frame, uint64_t settings_generation) {
  std::unique_lock lock(stream_senders_mutex_);
  const bool maintain_frame_rate =
      media_config_.video_degradation_preference ==
      MiniRtcVideoDegradationPreference::MaintainFrameRate;
  const bool maintain_resolution =
      media_config_.video_degradation_preference ==
      MiniRtcVideoDegradationPreference::MaintainResolution;
  const bool balanced = media_config_.video_degradation_preference ==
                        MiniRtcVideoDegradationPreference::Balanced;
  // NOTE: the frame-health thresholds (minimum_frame_rate,
  // minimum_upgrade_frame_rate, frame_budget_ms) are computed a few lines
  // below, immediately after the per-stream effective FPS cap is resolved —
  // they must be relative to the cap the stream is actually running at, not
  // the static configured ceiling (D6a).
  const bool balanced_screen_content =
      balanced &&
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent;
  constexpr int kCriticalFrameRate = 20;
  constexpr int kUpgradeProbeInputWaitMs = 5000;
  constexpr int kQueueBacklogSustainMs = 500;
  constexpr int kCriticalQueueBacklogSustainMs = 250;
  constexpr int kCriticalQueueDelayMs = 100;
  constexpr float kMaxNormalizedQpForUpgrade = 0.60f;
  constexpr float kQpEwmaAlpha = 0.10f;
  const int downgrade_cooldown_ms =
      maintain_frame_rate ? 750 : (balanced ? 1500 : 3000);

  if (!is_running_.load()) return;
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second) return;
  std::shared_ptr<StreamContext> context = it->second;
  if (context->video_settings_generation != settings_generation) return;
  // D6a: judge frame health against the stream's current effective cap, not
  // the configured ceiling. When the ladder has stepped the cap to (say) 60
  // the encoder intentionally produces 60 fps; measuring that against a
  // 120 fps floor would read as permanent encoder failure. When the ladder is
  // disabled the effective cap is the configured rate, so behavior is
  // unchanged from the static-cap baseline.
  const int effective_fps_cap = EffectiveFrameRateCap(context);
  // Frame-health thresholds relative to the cap the stream is running at.
  // MinimumFrameRate/UpgradeFrameRate scale off the effective cap so a stream
  // intentionally capped at 60 fps is judged healthy at 60, and the spatial
  // frame budget reflects the frame size actually being produced.
  const int minimum_frame_rate = VideoAdaptationPolicy::MinimumFrameRate(
      effective_fps_cap, balanced);
  const int minimum_upgrade_frame_rate =
      VideoAdaptationPolicy::UpgradeFrameRate(effective_fps_cap, balanced);
  // Balanced output may intentionally coalesce 60 fps input into 30 fps.
  // Judge queue pressure against that output budget, while retaining the
  // separate absolute critical-delay limit below.
  const int frame_budget_ms =
      std::max(1, 1000 / std::max(1, balanced ? minimum_upgrade_frame_rate
                                              : effective_fps_cap));
  const int delay_threshold_ms =
      maintain_frame_rate
          ? std::max(2, frame_budget_ms / 3)
          : (balanced ? std::max(4, frame_budget_ms / 2) : 8);
  const int64_t now_ms = clock_->CurrentTimeMs();
  if (context->keyframe_resolution_recovery &&
      now_ms >= context->keyframe_resolution_recovery->expires_ms) {
    context->keyframe_resolution_recovery.reset();
  }
  bool keyframe_recovery = false;
  if (balanced_screen_content && context->keyframe_resolution_recovery &&
      resolution_adapter_) {
    const auto& recovery = *context->keyframe_resolution_recovery;
    int budget_width = 0, budget_height = 0;
    const int bitrate = static_cast<int>(std::min<int64_t>(
        std::numeric_limits<int>::max(),
        static_cast<int64_t>(context->keyframe_size_budget_bytes) * 8000 /
            kDesktopKeyFrameBudgetMs));
    keyframe_recovery =
        recovery.projected_bytes > 0 &&
        recovery.projected_bytes <= context->keyframe_size_budget_bytes &&
        context->mapped_target_width.value_or(0) >= recovery.width &&
        context->mapped_target_height.value_or(0) >= recovery.height &&
        static_cast<int64_t>(context->target_width.value_or(0)) *
                context->target_height.value_or(0) <
            static_cast<int64_t>(recovery.width) * recovery.height &&
        resolution_adapter_->GetResolution(
            bitrate, context->source_width, context->source_height,
            &budget_width, &budget_height) == 0 &&
        budget_width >= recovery.width && budget_height >= recovery.height;
  }
  // The initial recovery jump is useful for every screen-content degradation
  // preference, not just balanced. The first-frame keyframe budget pins the
  // startup resolution to whatever the (low) start bitrate affords; on an
  // unconstrained path the confirmed bandwidth ceiling rises to the native
  // size within a few hundred milliseconds, long before the slow one-rung
  // probe ladder (probe + cooldown ~= 5 s per rung) could climb there. The
  // upgrade probe measures the encoder frame rate at the larger size and
  // rolls back when it collapses, so jumping several rungs at once is no less
  // safe than stepping one — the trial validates capacity either way. Gating
  // this on balanced alone left frame-rate- and resolution-preferring sessions
  // stuck at the startup rung for tens of seconds on fast paths.
  const bool initial_fast_recovery =
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
      context->initial_resolution_recovery &&
      now_ms - context->source_resolution_initialized_ms <= 30000;
  // Native output skips scaling. Give it one direct trial even if bandwidth
  // confirmation arrives after the initial fast window or a smaller trial
  // failed. A prior native attempt, failure backoff, quality and send budget
  // still constrain this opportunity.
  bool late_native_recovery = false;
  if (balanced_screen_content && !initial_fast_recovery &&
      !context->native_resolution_probe_attempted && resolution_adapter_ &&
      context->source_width > 0 && context->source_height > 0 &&
      context->mapped_target_width.value_or(0) >= context->source_width &&
      context->mapped_target_height.value_or(0) >= context->source_height &&
      (context->target_width != context->source_width ||
       context->target_height != context->source_height)) {
    int admission_bitrate = std::numeric_limits<int>::max();
    if (context->keyframe_limited_upgrade &&
        context->keyframe_size_budget_bytes > 0) {
      admission_bitrate = static_cast<int>(std::min<int64_t>(
          admission_bitrate,
          static_cast<int64_t>(context->keyframe_size_budget_bytes) * 8000 /
              kDesktopKeyFrameBudgetMs));
    }
    int width = 0, height = 0;
    late_native_recovery = resolution_adapter_->GetResolution(
                               admission_bitrate, context->source_width,
                               context->source_height, &width, &height) == 0 &&
                           width == context->source_width &&
                           height == context->source_height;
  }
  const bool fast_recovery = initial_fast_recovery || late_native_recovery ||
                             keyframe_recovery ||
                             context->resolution_upgrade_probe_fast;
  // The probe cadence — measurement window, cooldown and protection — is keyed
  // off the initial recovery *window* rather than the blind-jump flag. A failed
  // optimistic jump clears `initial_resolution_recovery` to stop the blind
  // re-jump, but the throughput ceiling already blocks the failed size, so the
  // recovery afterwards is a careful climb inside the legal interval, not a
  // leap. That climb must still be quick: the whole point of the fast-recovery
  // window is that bandwidth is already confirmed, so each one-rung trial is
  // cheap and almost always succeeds. Using the slow steady-state cooldown
  // here would stretch the climb over tens of seconds for no additional
  // safety — the small steps, not the long waits, are what keep the trials
  // from failing.
  const bool fast_cadence =
      fast_recovery ||
      (media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
       context->source_resolution_initialized_ms > 0 &&
       now_ms - context->source_resolution_initialized_ms <= 30000);
  const int kFrameRateWindowMs = fast_cadence ? 500 : 1000;
  const int kFrameRateHealthyDurationMs = fast_cadence ? 500 : 2000;
  const int kUpgradeProbeMinDurationMs =
      context->resolution_upgrade_probe_fast ? 1000 : 2000;
  // A completed trial already observes output at the new size.
  const int kPostUpgradeProtectionMs =
      fast_cadence ? 200 : (balanced_screen_content ? 1000 : 2000);
  const int upgrade_cooldown_ms =
      fast_cadence ? 200 : (balanced_screen_content ? 1000 : 3000);
  context->last_encoder_quality_stats = encoded_frame.QualityStats();
  if (context->last_encoder_quality_stats.HasQp()) {
    const float normalized_qp = std::clamp(
        context->last_encoder_quality_stats.NormalizedQp(), 0.0f, 1.0f);
    context->normalized_qp_ewma =
        context->normalized_qp_ewma < 0.0f
            ? normalized_qp
            : context->normalized_qp_ewma * (1.0f - kQpEwmaAlpha) +
                  normalized_qp * kQpEwmaAlpha;
  }

  const uint64_t capture_input_total =
      context->capture_input_frame_total.load(std::memory_order_acquire);
  const uint64_t pacer_rejected_total =
      context->pacer_rejected_frame_total.load(std::memory_order_acquire);
  const uint64_t encode_queue_dropped_total =
      context->encode_queue_dropped_frame_total.load(
          std::memory_order_acquire);
  if (context->frame_admission_window_started_ms == 0) {
    context->frame_admission_window_started_ms = now_ms;
    context->frame_admission_window_capture_start = capture_input_total;
    context->frame_admission_window_pacer_rejected_start =
        pacer_rejected_total;
    context->frame_admission_window_encode_queue_dropped_start =
        encode_queue_dropped_total;
  } else {
    const int64_t admission_window_ms =
        now_ms - context->frame_admission_window_started_ms;
    if (admission_window_ms >=
        VideoAdaptationPolicy::kFrameHealthWindowMs) {
      context->frame_admission_capture_samples =
          capture_input_total - context->frame_admission_window_capture_start;
      context->frame_admission_pacer_rejected_samples =
          pacer_rejected_total -
          context->frame_admission_window_pacer_rejected_start;
      context->frame_admission_encode_queue_dropped_samples =
          encode_queue_dropped_total -
          context->frame_admission_window_encode_queue_dropped_start;
      context->measured_capture_input_frame_rate = static_cast<int>(
          (context->frame_admission_capture_samples * 1000 +
           admission_window_ms / 2) /
          admission_window_ms);
      context->measured_pacer_rejection_percent =
          context->frame_admission_capture_samples > 0
              ? static_cast<int>(
                    (context->frame_admission_pacer_rejected_samples * 100 +
                     context->frame_admission_capture_samples / 2) /
                    context->frame_admission_capture_samples)
              : 0;
      context->measured_encode_queue_drop_percent =
          context->frame_admission_capture_samples > 0
              ? static_cast<int>(
                    (context->frame_admission_encode_queue_dropped_samples *
                         100 +
                     context->frame_admission_capture_samples / 2) /
                    context->frame_admission_capture_samples)
              : 0;
      context->frame_admission_metrics_ready = true;
      context->frame_admission_window_started_ms = now_ms;
      context->frame_admission_window_capture_start = capture_input_total;
      context->frame_admission_window_pacer_rejected_start =
          pacer_rejected_total;
      context->frame_admission_window_encode_queue_dropped_start =
          encode_queue_dropped_total;
    }
  }

  bool encoded_frame_rate_window_updated = false;
  if (context->encoded_frame_rate_window_started_ms == 0) {
    context->encoded_frame_rate_window_started_ms = now_ms;
    context->encoded_frame_rate_window_capture_start = capture_input_total;
    // This frame is the interval boundary; count subsequent arrivals only.
    context->encoded_frame_rate_window_frame_count = 0;
  } else {
    ++context->encoded_frame_rate_window_frame_count;
    const int64_t frame_rate_window_ms =
        now_ms - context->encoded_frame_rate_window_started_ms;
    if (frame_rate_window_ms >= kFrameRateWindowMs) {
      context->measured_encoded_frame_rate = static_cast<int>(
          (static_cast<int64_t>(context->encoded_frame_rate_window_frame_count) *
               1000 +
           frame_rate_window_ms / 2) /
          frame_rate_window_ms);
      // Sample capture input over the exact same window as encoded output so
      // variable-rate sources do not create phantom capture-vs-encode gaps
      // between asynchronous 500 ms and 1000 ms windows.
      const uint64_t window_capture_samples =
          capture_input_total >= context->encoded_frame_rate_window_capture_start
              ? capture_input_total -
                    context->encoded_frame_rate_window_capture_start
              : 0;
      context->measured_window_capture_frame_rate = static_cast<int>(
          (window_capture_samples * 1000 + frame_rate_window_ms / 2) /
          frame_rate_window_ms);
      const bool window_capture_limited =
          VideoAdaptationPolicy::IsCaptureLimited(
              effective_fps_cap, true,
              context->measured_window_capture_frame_rate,
              context->measured_encoded_frame_rate, balanced);
      context->encoded_frame_rate_ready = true;
      if (context->encoded_frame_rate_valid_window_count <
          context->encoded_frame_rate_windows.size()) {
        const size_t idx = context->encoded_frame_rate_valid_window_count++;
        context->encoded_frame_rate_windows[idx] =
            context->measured_encoded_frame_rate;
        context->encoded_frame_rate_window_capture_limited[idx] =
            window_capture_limited;
      } else {
        for (size_t i = 1; i < context->encoded_frame_rate_windows.size();
             ++i) {
          context->encoded_frame_rate_windows[i - 1] =
              context->encoded_frame_rate_windows[i];
          context->encoded_frame_rate_window_capture_limited[i - 1] =
              context->encoded_frame_rate_window_capture_limited[i];
        }
        context->encoded_frame_rate_windows.back() =
            context->measured_encoded_frame_rate;
        context->encoded_frame_rate_window_capture_limited.back() =
            window_capture_limited;
      }
      encoded_frame_rate_window_updated = true;
      const int window_upgrade_frame_rate =
          VideoAdaptationPolicy::EffectiveUpgradeFrameRate(
              effective_fps_cap, true,
              context->measured_window_capture_frame_rate, balanced);
      if (context->measured_encoded_frame_rate >= window_upgrade_frame_rate) {
        if (context->encoded_frame_rate_healthy_since_ms == 0) {
          context->encoded_frame_rate_healthy_since_ms = now_ms;
        }
      } else {
        context->encoded_frame_rate_healthy_since_ms = 0;
      }
      context->encoded_frame_rate_window_started_ms = now_ms;
      context->encoded_frame_rate_window_capture_start = capture_input_total;
      context->encoded_frame_rate_window_frame_count = 0;
    }
  }

  // 0 Hz screenshare: an idle stream encodes only 2 fps heartbeat frames by
  // design, so the raw encoded/capture frame-rate comparisons below would
  // misread intentional suppression as encoder failure or a capture-limited
  // source and trigger spurious resolution downgrades. While idle, both the
  // low-frame-rate and capture-limited verdicts are masked; pacer/queue
  // pressure signals stay live because heartbeats still exercise them.
  const bool zero_hz_idle = zero_hz_screenshare_enabled_ &&
                            context->zero_hz_detector.idle();
  const bool encoded_frame_rate_below_minimum =
      !zero_hz_idle && context->encoded_frame_rate_ready &&
      context->measured_encoded_frame_rate < minimum_frame_rate;
  const bool encoded_frame_rate_persistently_low =
      !zero_hz_idle &&
      VideoAdaptationPolicy::IsEncodedFrameRatePersistentlyLow(
          effective_fps_cap, context->encoded_frame_rate_windows,
          context->encoded_frame_rate_window_capture_limited,
          context->encoded_frame_rate_valid_window_count, balanced);
  const auto frame_health = VideoAdaptationPolicy::EvaluateFrameHealth(
      effective_fps_cap, encoded_frame_rate_persistently_low,
      context->frame_admission_metrics_ready,
      context->measured_capture_input_frame_rate,
      context->frame_admission_capture_samples,
      context->frame_admission_pacer_rejected_samples,
      context->frame_admission_encode_queue_dropped_samples, balanced);
  const bool capture_limited_metrics_ready =
      context->encoded_frame_rate_ready || context->frame_admission_metrics_ready;
  const int capture_limited_fps =
      context->encoded_frame_rate_ready
          ? context->measured_window_capture_frame_rate
          : context->measured_capture_input_frame_rate;
  const bool capture_limited =
      !zero_hz_idle &&
      VideoAdaptationPolicy::IsCaptureLimited(
          effective_fps_cap, capture_limited_metrics_ready, capture_limited_fps,
          context->measured_encoded_frame_rate, balanced);
  const bool in_encoder_cold_start_grace =
      VideoAdaptationPolicy::InEncoderColdStartGrace(
          now_ms, context->source_resolution_initialized_ms);
  const bool startup_critical_encode_backlog_candidate =
      !in_encoder_cold_start_grace &&
      queue_delay_ms >= kCriticalQueueDelayMs &&
      (!context->encoded_frame_rate_ready ||
       context->measured_encoded_frame_rate < kCriticalFrameRate);
  if (startup_critical_encode_backlog_candidate) {
    ++context->encode_exceed_count;
  } else {
    context->encode_exceed_count = 0;
  }
  if (context->encode_queue_delay_tracking_started_ms == 0) {
    context->encode_queue_delay_tracking_started_ms = now_ms;
  }
  context->encode_queue_delay_samples.emplace_back(now_ms, queue_delay_ms);
  while (!context->encode_queue_delay_samples.empty() &&
         context->encode_queue_delay_samples.front().first <
             now_ms - kQueueDelayWindowMs) {
    context->encode_queue_delay_samples.pop_front();
  }

  int64_t queue_delay_sum_ms = 0;
  std::vector<int> queue_delay_values;
  queue_delay_values.reserve(context->encode_queue_delay_samples.size());
  for (const auto& [_, delay_ms] : context->encode_queue_delay_samples) {
    queue_delay_sum_ms += delay_ms;
    queue_delay_values.push_back(delay_ms);
  }
  if (!queue_delay_values.empty()) {
    context->average_encode_queue_delay_ms = static_cast<int>(
        (queue_delay_sum_ms + queue_delay_values.size() / 2) /
        queue_delay_values.size());
    const size_t p95_index =
        (queue_delay_values.size() * 95 + 99) / 100 - 1;
    std::nth_element(queue_delay_values.begin(),
                     queue_delay_values.begin() + p95_index,
                     queue_delay_values.end());
    context->p95_encode_queue_delay_ms = queue_delay_values[p95_index];
  }
  context->encode_queue_delay_window_ready =
      now_ms - context->encode_queue_delay_tracking_started_ms >=
      kQueueDelayWindowMs;

  const bool normal_queue_pressure =
      context->encode_queue_delay_window_ready &&
      encoded_frame_rate_below_minimum &&
      context->average_encode_queue_delay_ms >= delay_threshold_ms;
  const bool severe_queue_pressure =
      context->encode_queue_delay_window_ready &&
      context->p95_encode_queue_delay_ms >= frame_budget_ms * 2;
  const bool critical_queue_pressure =
      context->encode_queue_delay_window_ready &&
      context->p95_encode_queue_delay_ms >= kCriticalQueueDelayMs;

  auto update_pressure_since = [now_ms](bool pressure, int64_t* since_ms) {
    if (pressure) {
      if (*since_ms == 0) {
        *since_ms = now_ms;
      }
    } else {
      *since_ms = 0;
    }
  };
  update_pressure_since(normal_queue_pressure || severe_queue_pressure,
                        &context->encode_backlog_since_ms);
  update_pressure_since(severe_queue_pressure,
                        &context->severe_encode_backlog_since_ms);
  update_pressure_since(critical_queue_pressure,
                        &context->critical_encode_backlog_since_ms);
  update_pressure_since(frame_health.capture_frame_rate_low,
                        &context->low_capture_frame_rate_since_ms);
  update_pressure_since(frame_health.pacer_rejection_high,
                        &context->high_pacer_rejection_since_ms);
  update_pressure_since(frame_health.encode_queue_drop_high,
                        &context->high_encode_queue_drop_since_ms);

  const bool sustained_encode_backlog =
      context->encode_backlog_since_ms > 0 &&
      now_ms - context->encode_backlog_since_ms >= kQueueBacklogSustainMs;
  const bool sustained_severe_encode_backlog =
      context->severe_encode_backlog_since_ms > 0 &&
      now_ms - context->severe_encode_backlog_since_ms >=
          kQueueBacklogSustainMs;
  const bool sustained_critical_encode_backlog =
      context->critical_encode_backlog_since_ms > 0 &&
      now_ms - context->critical_encode_backlog_since_ms >=
          kCriticalQueueBacklogSustainMs;
  const bool startup_critical_encode_backlog =
      context->encode_exceed_count >= 3;
  const bool sustained_low_encoded_frame_rate =
      frame_health.encoded_frame_rate_low;
  const bool sustained_low_capture_frame_rate =
      VideoAdaptationPolicy::IsFrameHealthPressureSustained(
          now_ms, context->low_capture_frame_rate_since_ms);
  const bool sustained_high_pacer_rejection =
      VideoAdaptationPolicy::IsFrameHealthPressureSustained(
          now_ms, context->high_pacer_rejection_since_ms);
  const bool sustained_high_encode_queue_drop =
      VideoAdaptationPolicy::IsFrameHealthPressureSustained(
          now_ms, context->high_encode_queue_drop_since_ms);
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
  if (encoded_frame_rate_window_updated &&
      get_logger()->should_log(spdlog::level::debug)) {
    const size_t low_frame_rate_window_count =
        VideoAdaptationPolicy::CountLowFrameRateWindows(
            effective_fps_cap,
            context->encoded_frame_rate_windows,
            context->encoded_frame_rate_valid_window_count, balanced);
    const int64_t since_ms = now_ms - kQueueDelayWindowMs;
    const auto [copy_avg, copy_p95] = context->encode_copy_timing.Summary(since_ms);
    const auto [sync_avg, sync_p95] = context->encode_sync_timing.Summary(since_ms);
    const auto [upload_avg, upload_p95] = context->encoder_upload_timing.Summary(since_ms);
    const auto [submit_avg, submit_p95] = context->encoder_submit_timing.Summary(since_ms);
    LOG_DEBUG(
        "Video frame health: channel={} encoded_fps={} low_windows={}/{} "
        "capture_fps={} pacer_reject_percent={} "
        "encode_queue_drop_percent={} delay_avg_ms={} delay_p95_ms={} "
        "resolution={}x{} rate_dropped_total={} cwnd_dropped_total={} "
        "encoder_target_bps={} cwnd_drop_interval={} media_budget_bps={} "
        "encoded_bps={} encoder_utilization={} keyframe_bytes={} pacer_queue_ms={} "
        "applied_target_bps={} encoder_input_fps={} encoder_network_utilization={} "
        "max_frame_bytes={} max_delta_frame_bytes={} max_keyframe_bytes={} "
        "pacer_oldest_ms={} qp={} normalized_qp_ewma={} "
        "applied_input_fps={} pacer_rejected_total={} "
        "pacer_rejected_expected_queue_only_total={} "
        "pacer_rejected_oldest_wait_only_total={} pacer_rejected_both_total={} "
        "copy_avg_us={} copy_p95_us={} encode_sync_avg_us={} "
        "encode_sync_p95_us={} enc_upload_avg_us={} enc_upload_p95_us={} "
        "enc_submit_avg_us={} enc_submit_p95_us={}",
        channel_name, context->measured_encoded_frame_rate,
        low_frame_rate_window_count,
        context->encoded_frame_rate_valid_window_count,
        context->measured_capture_input_frame_rate,
        context->measured_pacer_rejection_percent,
        context->measured_encode_queue_drop_percent,
        context->average_encode_queue_delay_ms,
        context->p95_encode_queue_delay_ms, encoded_frame.EncodedWidth(),
        encoded_frame.EncodedHeight(),
        context->video_rate_control.rate_dropped_frames(),
        context->video_rate_control.cwnd_dropped_frames(),
        context->video_rate_control.encoder_target_bps(),
        context->video_rate_control.cwnd_drop_interval(),
        context->video_rate_control.target_bitrate_bps(),
        context->video_rate_control.encoded_bitrate_bps(now_ms),
        context->video_rate_control.encoder_utilization(),
        context->video_rate_control.last_keyframe_bytes(),
        paced_sender_ ? paced_sender_->ExpectedQueueTime().ms() : 0,
        context->applied_target_bitrate.value_or(0),
        context->video_rate_control.encoder_input_fps(now_ms),
        context->video_rate_control.encoder_network_utilization(now_ms),
        context->video_rate_control.max_frame_bytes(now_ms),
        context->video_rate_control.max_delta_frame_bytes(now_ms),
        context->video_rate_control.max_keyframe_bytes(now_ms),
        paced_sender_ ? paced_sender_->OldestPacketWaitTime().ms() : 0,
        context->last_encoder_quality_stats.qp, context->normalized_qp_ewma,
        context->applied_input_frame_rate,
        context->pacer_rejected_frame_total.load(std::memory_order_relaxed),
        context->pacer_rejected_expected_queue_only_total.load(
            std::memory_order_relaxed),
        context->pacer_rejected_oldest_wait_only_total.load(std::memory_order_relaxed),
        context->pacer_rejected_both_total.load(std::memory_order_relaxed),
        copy_avg, copy_p95, sync_avg, sync_p95, upload_avg, upload_p95,
        submit_avg, submit_p95);
  }
#endif
  if (context->resolution_upgrade_probe_active &&
      VideoAdaptationPolicy::IsProbeEncodedFrame(
          context->source_width, context->source_height,
          context->resolution_upgrade_probe_target_width,
          context->resolution_upgrade_probe_target_height,
          static_cast<int>(encoded_frame.EncodedWidth()),
          static_cast<int>(encoded_frame.EncodedHeight()))) {
    if (context->resolution_upgrade_probe_measurement_started_ms == 0) {
      // Measure capture and output over the same interval, starting after the
      // encoder has applied the new size and produced its first key frame.
      context->resolution_upgrade_probe_measurement_started_ms = now_ms;
      context->resolution_upgrade_probe_capture_start = capture_input_total;
      LOG_INFO(
          "Resolution upgrade probe measurement started: channel={} "
          "apply_latency_ms={}",
          channel_name, now_ms - context->resolution_upgrade_probe_started_ms);
    } else {
      ++context->resolution_upgrade_probe_sample_count;
    }
  }

  if (encoded_frame_rate_window_updated && !zero_hz_idle && !capture_limited &&
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
      sustained_high_encode_queue_drop && context->encoded_frame_rate_ready &&
      context->measured_encoded_frame_rate < minimum_upgrade_frame_rate && context->codec) {
    context->codec->NotifyEncoderOverload();
  }

  // Resolution priority adapts temporal load through the frame dropper before
  // encoding. Keep its spatial detail while the network budget recovers.
  if (maintain_resolution || IsLocalScreen()) {
    return;
  }

  auto set_encoding_speed_priority =
      [&](bool prioritize_speed) -> bool {
    if (!task_queue_encode_ || context->encoding_speed_priority_update_failed)
      return false;
    if (context->encoding_speed_priority_update_generation) return true;

    // This function runs from the encoder output callback. A synchronous
    // property setter can wait for EncodeFrame/Invalidate, which can itself
    // be waiting for this callback. Serialize it with Encode instead.
    const auto generation = context->video_settings_generation;
    context->encoding_speed_priority_update_generation = generation;
    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    std::weak_ptr<StreamContext> weak_context = context;
    std::weak_ptr<MediaCodec> weak_codec = context->codec;
    task_queue_encode_->PostTask([weak_self, weak_context, weak_codec,
                                 channel_name, prioritize_speed, generation] {
      auto self = weak_self.lock();
      auto context = weak_context.lock();
      auto codec = weak_codec.lock();
      if (!self || !context || !codec) return;
      std::unique_lock lock(self->stream_senders_mutex_);
      const auto current = self->stream_senders_.find(channel_name);
      if (!self->is_running_.load() ||
          current == self->stream_senders_.end() ||
          current->second != context || context->codec != codec ||
          context->encoding_speed_priority_update_generation != generation)
        return;
      if (context->video_settings_generation != generation) {
        context->encoding_speed_priority_update_generation.reset();
        return;
      }
      lock.unlock();
      const int result =
          codec->SetPrioritizeEncodingSpeedOverQuality(prioritize_speed);
      lock.lock();
      if (context->encoding_speed_priority_update_generation != generation)
        return;
      context->encoding_speed_priority_update_generation.reset();
      if (!self->is_running_.load() || context->codec != codec ||
          context->video_settings_generation != generation)
        return;
      context->encoding_speed_priority_update_failed = result != 0;
      if (result != 0) {
        LOG_WARN("Encoder speed priority rejected for [{}]; using resolution "
                 "adaptation", channel_name);
        return;
      }
      context->encoding_speed_priority_enabled = prioritize_speed;
      context->encode_exceed_count = 0;
      context->encode_below_threshold_count = 0;
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      LOG_INFO("Encoder speed priority applied: channel={} enabled={}",
               channel_name, prioritize_speed);
    });
    return true;
  };

  if (!context->resolution_upgrade_probe_active &&
      !context->encoding_speed_priority_enabled &&
      (sustained_encode_backlog || startup_critical_encode_backlog) &&
      context->codec &&
      media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
      context->codec->SupportsDynamicEncodingSpeedPriority()) {
    if (set_encoding_speed_priority(true)) {
      // The encode queue resets observation windows after applying the change.
      return;
    }
    // If the encoder rejects the property, fall through to the existing
    // resolution downgrade instead of repeatedly delaying adaptation.
  }

  const bool balanced_pipeline_healthy =
      balanced && !context->resolution_upgrade_probe_active &&
      context->encoding_speed_priority_enabled &&
      context->encoded_frame_rate_ready &&
      context->measured_encoded_frame_rate >= minimum_upgrade_frame_rate &&
      context->encoded_frame_rate_healthy_since_ms > 0 &&
      now_ms - context->encoded_frame_rate_healthy_since_ms >=
          kFrameRateHealthyDurationMs &&
      (!context->encode_queue_delay_window_ready ||
       (context->average_encode_queue_delay_ms < delay_threshold_ms &&
        context->p95_encode_queue_delay_ms < frame_budget_ms)) &&
      (context->normalized_qp_ewma < 0.0f ||
       context->normalized_qp_ewma <= kMaxNormalizedQpForUpgrade);
  if (balanced_pipeline_healthy) {
    if (set_encoding_speed_priority(false)) {
      return;
    }
  }

  auto base = [&]() -> std::pair<int, int> {
    if (context->target_width && context->target_height)
      return {*context->target_width, *context->target_height};
    return {static_cast<int>(encoded_frame.EncodedWidth()),
            static_cast<int>(encoded_frame.EncodedHeight())};
  };

  if (context->resolution_upgrade_probe_active) {
    const bool measurement_started =
        context->resolution_upgrade_probe_measurement_started_ms > 0;
    const int64_t probe_duration_ms =
        measurement_started
            ? now_ms - context->resolution_upgrade_probe_measurement_started_ms
            : 0;
    const bool probe_start_timed_out =
        !measurement_started &&
        now_ms - context->resolution_upgrade_probe_started_ms >=
            kUpgradeProbeInputWaitMs;
    const uint64_t probe_capture_samples =
        measurement_started
            ? capture_input_total -
                  context->resolution_upgrade_probe_capture_start
            : 0;
    const int probe_frame_rate = VideoAdaptationPolicy::ProbeMeasuredFrameRate(
        context->resolution_upgrade_probe_sample_count, probe_duration_ms);
    const bool probe_backlogged =
        sustained_severe_encode_backlog || sustained_critical_encode_backlog ||
        // A one-second trial finishes before the ordinary pressure sustain
        // timer; inspect its full queue window before accepting the new size.
        (context->resolution_upgrade_probe_fast &&
         probe_duration_ms >= kUpgradeProbeMinDurationMs &&
         severe_queue_pressure) ||
        (startup_critical_encode_backlog &&
         probe_duration_ms >= downgrade_cooldown_ms);
    const bool insufficient_capture =
        balanced_screen_content &&
        probe_capture_samples <
            VideoAdaptationPolicy::kMinimumPacerAdmissionSamples;
    const int probe_capture_frame_rate =
        VideoAdaptationPolicy::ProbeMeasuredFrameRate(
            static_cast<int64_t>(probe_capture_samples), probe_duration_ms);
    const int probe_required_frame_rate =
        VideoAdaptationPolicy::EffectiveUpgradeFrameRate(
            effective_fps_cap, probe_capture_samples >= 8,
            probe_capture_frame_rate, balanced);
    const bool probe_frame_rate_too_low =
        VideoAdaptationPolicy::IsProbeFrameRateConclusivelyLow(
            probe_duration_ms, insufficient_capture, probe_frame_rate,
            probe_required_frame_rate);
    const bool probe_qp_too_high =
        probe_duration_ms >= kUpgradeProbeMinDurationMs &&
        context->normalized_qp_ewma >= 0.0f &&
        context->normalized_qp_ewma > kMaxNormalizedQpForUpgrade;

    if (probe_start_timed_out || probe_backlogged || probe_frame_rate_too_low ||
        probe_qp_too_high) {
      const int rollback_width =
          context->resolution_upgrade_probe_base_width;
      const int rollback_height =
          context->resolution_upgrade_probe_base_height;
      const int failed_width =
          context->resolution_upgrade_probe_target_width;
      const int failed_height =
          context->resolution_upgrade_probe_target_height;
      const int backoff_ms = context->BackoffResolutionUpgrade(now_ms);

      LOG_INFO(
          "Resolution upgrade probe failed: channel={} reason={} fps={} "
          "required_fps={} delay_avg_ms={} delay_p95_ms={} qp={} "
          "target={}x{} rollback={}x{} backoff_ms={}",
          channel_name,
          probe_start_timed_out
              ? "resolution_not_applied"
              : (probe_backlogged
                     ? "encode_backlog"
                     : (probe_frame_rate_too_low ? "low_frame_rate" : "high_qp")),
          probe_frame_rate, probe_required_frame_rate,
          context->average_encode_queue_delay_ms,
          context->p95_encode_queue_delay_ms,
          context->last_encoder_quality_stats.qp, failed_width, failed_height,
          rollback_width, rollback_height, backoff_ms);
      // Roll back to the pre-probe base: the size the stream was just measured
      // healthy at. Rolling back to the largest rung below the failed trial
      // instead was rejected — for a multi-rung fast-recovery jump that rung
      // can sit far above what the encoder sustains, so the stream lands in
      // saturated territory and pays the saturation downgrade's walk down in
      // degraded frame rate before it recovers. The failed trial incriminated
      // only the size it ran at; the base below it is the last size with
      // evidence. The throughput ceiling recorded below, not the rollback,
      // carries the memory of how high the ladder may climb: it blocks the
      // failed trial itself while leaving every skipped rung inside
      // [base, ceiling base] free to be probed on their own evidence.
      context->target_width = rollback_width;
      context->target_height = rollback_height;
      // A probe that fails because the encoder cannot produce the configured
      // frame rate at the trial size has measured a hardware throughput
      // ceiling, not a network condition. Remember it so the same trial is
      // not repeated on every backoff expiry; repeating it oscillates the
      // output between the sustainable size and seconds of degraded frame
      // rate at the unreachable one. The ceiling is not permanent: a
      // transient (thermal spike, a concurrent encode burst) can produce the
      // same evidence, so the re-probe backoff re-examines it later.
      const bool trial_was_at_or_above_ceiling =
          VideoAdaptationPolicy::IsBlockedByEncoderThroughputCeiling(
              static_cast<int64_t>(failed_width) * failed_height,
              context->encoder_throughput_ceiling.BaseArea());
      if ((probe_frame_rate_too_low || probe_backlogged) &&
          !insufficient_capture) {
        // The blocking boundary is the largest ladder rung strictly below the
        // failed size. A failed trial only incriminates the size it ran at; it
        // says nothing about the rungs below it that the trial skipped. When the
        // probe stepped a single rung the rollback size is exactly one rung
        // below the failed trial, but a fast-recovery jump can leap several
        // rungs at once — recording the pre-jump startup rung as the safe
        // boundary would pin the stream there, because every rung the jump
        // skipped then sits above the ceiling base and is blocked from ordinary
        // upgrade probes even though none of them was ever measured. The
        // boundary must itself be a rung the upgrade ladder can step onto, or it
        // can never be reached by probing: GetNextLower of the failed size is
        // not that rung because the up and down ladders are not exact inverses
        // (even rounding and the geometric area step differ), so
        // GetNextLower(native) lands between two upward rungs and is never
        // probed. Walking the upward ladder from the rollback size and taking
        // the highest rung still strictly below the failed area yields a
        // boundary that is reachable, strictly below the failed size (so the
        // failed size and its rounding variants stay blocked), and leaves every
        // skipped rung at or below it free to be probed on their own evidence.
        int ceiling_base_width = rollback_width;
        int ceiling_base_height = rollback_height;
        if (resolution_adapter_) {
          const int64_t failed_area =
              static_cast<int64_t>(failed_width) * failed_height;
          int step_w = rollback_width;
          int step_h = rollback_height;
          for (int guard = 0; guard < 64; ++guard) {
            const auto up = resolution_adapter_->GetNextHigherResolution(
                step_w, step_h, context->source_width, context->source_height);
            if (up.first <= 0 || up.second <= 0) break;
            if (static_cast<int64_t>(up.first) * up.second >= failed_area)
              break;
            step_w = up.first;
            step_h = up.second;
          }
          ceiling_base_width = step_w;
          ceiling_base_height = step_h;
        }
        context->encoder_throughput_ceiling.Set(
            failed_width, failed_height, ceiling_base_width, ceiling_base_height,
            probe_frame_rate, now_ms);
        if (trial_was_at_or_above_ceiling) {
          // This trial was launched because the ceiling's re-probe backoff
          // expired (the throughput gate otherwise blocks targets at or above
          // the ceiling). The ceiling is still real, so advance the
          // exponential ladder; the rollback above has already bounded the
          // degraded frame rate to the probe duration.
          const int64_t reprobe_backoff_ms =
              context->encoder_throughput_ceiling.BackoffReprobe(now_ms);
          LOG_INFO(
              "Encoder throughput ceiling retained: channel={} ceiling={}x{} "
              "next_reprobe_backoff_ms={}",
              channel_name, failed_width, failed_height, reprobe_backoff_ms);
        }
      }
      context->last_resolution_change_ms = now_ms;
      context->encode_exceed_count = 0;
      context->encode_below_threshold_count = 0;
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      context->post_upgrade_protection_until_ms = 0;
      return;
    }

    if (probe_duration_ms >= kUpgradeProbeMinDurationMs &&
        insufficient_capture) {
      if (probe_duration_ms < kUpgradeProbeInputWaitMs) return;
      // Sparse input cannot establish encoder capacity. Keep the trial size,
      // then require fresh frame health before another step; do not attribute
      // the missing input to the encoder or increase its failure backoff.
      context->ClearResolutionUpgradeProbe();
      context->next_resolution_upgrade_probe_ms = now_ms + upgrade_cooldown_ms;
      context->last_resolution_change_ms = now_ms;
      context->ResetEncodedFrameRateTracking();
      context->ResetEncodeQueueDelayTracking();
      return;
    }
    if (probe_duration_ms >= kUpgradeProbeMinDurationMs) {
      LOG_INFO(
          "Resolution upgrade probe succeeded: channel={} target={}x{} "
          "fps={} required_fps={} qp={} delay_avg_ms={} delay_p95_ms={} "
          "duration_ms={} samples={}",
          channel_name, context->resolution_upgrade_probe_target_width,
          context->resolution_upgrade_probe_target_height, probe_frame_rate,
          probe_required_frame_rate, context->last_encoder_quality_stats.qp,
          context->average_encode_queue_delay_ms,
          context->p95_encode_queue_delay_ms, probe_duration_ms,
          context->resolution_upgrade_probe_sample_count);
      if (context->target_width == context->source_width &&
          context->target_height == context->source_height) {
        context->initial_resolution_recovery = false;
      }
      // Sustaining the configured frame rate at this size disproves the
      // learned ceiling once the trial reaches or exceeds it: the encoder
      // capacity the ceiling remembered has returned. Reset the re-probe
      // ladder so a later regression starts again from the shortest backoff.
      if (context->encoder_throughput_ceiling.BaseArea() > 0 &&
          probe_frame_rate >= minimum_upgrade_frame_rate &&
          static_cast<int64_t>(context->resolution_upgrade_probe_target_width) *
                  context->resolution_upgrade_probe_target_height >=
              context->encoder_throughput_ceiling.BaseArea()) {
        LOG_INFO(
            "Encoder throughput ceiling cleared: channel={} was={}x{} "
            "sustained={}x{} fps={}",
            channel_name, context->encoder_throughput_ceiling.Width(),
            context->encoder_throughput_ceiling.Height(),
            context->resolution_upgrade_probe_target_width,
            context->resolution_upgrade_probe_target_height, probe_frame_rate);
        context->encoder_throughput_ceiling.Clear();
      }
      context->ResetResolutionUpgradeProbe();
      context->last_resolution_change_ms = now_ms;
      context->post_upgrade_protection_until_ms =
          now_ms + kPostUpgradeProtectionMs;
      // Keep the successful trial's queue observations for the next recovery
      // decision. Clearing them adds another warmup interval at every rung.
      if (!balanced_screen_content) {
        context->ResetEncodeQueueDelayTracking();
      }
    }
    return;
  }

  const bool in_post_upgrade_protection =
      now_ms < context->post_upgrade_protection_until_ms;
  const bool protection_emergency =
      sustained_critical_encode_backlog ||
      (context->encoded_frame_rate_ready &&
       context->measured_encoded_frame_rate < kCriticalFrameRate &&
       sustained_encode_backlog);
  if (in_post_upgrade_protection && !protection_emergency) {
    return;
  }

  const bool should_downgrade = startup_critical_encode_backlog ||
                                sustained_encode_backlog ||
                                (maintain_frame_rate &&
                                 VideoAdaptationPolicy::ShouldDowngradeForFrameHealth(
                                     sustained_low_encoded_frame_rate,
                                     capture_limited,
                                     sustained_high_pacer_rejection,
                                     sustained_high_encode_queue_drop));

  // The same pressure can move the temporal or spatial ladder. The selected
  // preference decides which one may move on this measurement window.
  const bool fps_ladder_pressure =
      startup_critical_encode_backlog || sustained_encode_backlog ||
      VideoAdaptationPolicy::ShouldDowngradeForFrameHealth(
          sustained_low_encoded_frame_rate, capture_limited,
          sustained_high_pacer_rejection, sustained_high_encode_queue_drop);
  const int cap_before_ladder = EffectiveFrameRateCap(context);
  EvaluateFpsCapLadder(channel_name, context, capture_limited, zero_hz_idle,
                       fps_ladder_pressure, now_ms);
  const bool fps_cap_stepped_this_tick =
      EffectiveFrameRateCap(context) != cap_before_ladder;
  // If the ladder just absorbed the pressure temporally, do not also take a
  // spatial step on the same evidence — the measurement window was reset and
  // the next tick re-evaluates at the new cadence. A spatial downgrade that
  // remains necessary still happens on a later tick once the cap has either
  // reached its floor or proven insufficient.
  if (fps_cap_stepped_this_tick &&
      EffectiveFrameRateCap(context) < cap_before_ladder) {
    return;
  }
  // Upgrade
  if (!should_downgrade) {
    if (!context->target_width || !context->target_height) return;
    if (!context->mapped_target_width || !context->mapped_target_height) {
      return;
    }
    if (context->resolution_upgrade_network_blocked) {
      return;
    }
    auto [bw, bh] = base();
    auto [nw, nh] = resolution_adapter_
                        ? resolution_adapter_->GetNextHigherResolution(
                              bw, bh, context->source_width,
                              context->source_height)
                        : std::pair<int, int>{-1, -1};
    if (nw <= 0 || nh <= 0 || nw * nh <= bw * bh) {
      return;
    }

    constexpr int64_t kFastRecoveryMaxPixels = 1280 * 720;
    const bool can_skip_small_rung =
        balanced_screen_content &&
        static_cast<int64_t>(bw) * bh < kFastRecoveryMaxPixels &&
        context->resolution_upgrade_probe_failure_count == 0 &&
        context->frame_admission_metrics_ready &&
        context->frame_admission_capture_samples >=
            VideoAdaptationPolicy::kMinimumPacerAdmissionSamples &&
        context->frame_admission_pacer_rejected_samples == 0 &&
        context->frame_admission_encode_queue_dropped_samples * 100 <
            context->frame_admission_capture_samples *
                VideoAdaptationPolicy::kEncodeQueueDropThresholdPercent &&
        context->encode_queue_delay_window_ready &&
        context->average_encode_queue_delay_ms <
            std::max(1, frame_budget_ms / 4) &&
        context->p95_encode_queue_delay_ms < frame_budget_ms &&
        context->normalized_qp_ewma >= 0.0f &&
        context->normalized_qp_ewma <= 0.5f;
    if (can_skip_small_rung) {
      const auto second = resolution_adapter_->GetNextHigherResolution(
          nw, nh, context->source_width, context->source_height);
      const int64_t second_area =
          static_cast<int64_t>(second.first) * second.second;
      if (second.first > 0 && second.second > 0 &&
          second_area <= kFastRecoveryMaxPixels &&
          second_area <= static_cast<int64_t>(*context->mapped_target_width) *
                             *context->mapped_target_height) {
        nw = second.first;
        nh = second.second;
      }
    }

    if (fast_recovery) {
      int quality_width = context->source_width,
          quality_height = context->source_height;
      if (resolution_adapter_->GetResolution(
              std::numeric_limits<int>::max(), context->source_width,
              context->source_height, &quality_width, &quality_height) == 0) {
        nw = std::min(*context->mapped_target_width, quality_width);
        nh = std::min(*context->mapped_target_height, quality_height);
      }
    }
    if (keyframe_recovery) {
      nw = context->keyframe_resolution_recovery->width;
      nh = context->keyframe_resolution_recovery->height;
    }
    if (context->mapped_target_width && context->mapped_target_height &&
        nw * nh > *context->mapped_target_width *
                      *context->mapped_target_height) {
      nw = *context->mapped_target_width;
      nh = *context->mapped_target_height;
    }
    if (nw * nh <= bw * bh) {
      return;
    }
    // Once a keyframe has demonstrated a budget limit, a preserved static
    // ceiling must not repeatedly launch trials the current send budget cannot
    // carry. Probing the network can raise this temporary admission ceiling.
    if (context->keyframe_limited_upgrade &&
        context->keyframe_size_budget_bytes > 0) {
      int budget_width = 0, budget_height = 0;
      const int bitrate = static_cast<int>(std::min<int64_t>(
          std::numeric_limits<int>::max(),
          static_cast<int64_t>(context->keyframe_size_budget_bytes) * 8000 /
              kDesktopKeyFrameBudgetMs));
      if (resolution_adapter_->GetResolution(
              bitrate, context->source_width, context->source_height,
              &budget_width, &budget_height) == 0 &&
          static_cast<int64_t>(budget_width) * budget_height <
              static_cast<int64_t>(nw) * nh) {
        nw = budget_width;
        nh = budget_height;
      }
      if (static_cast<int64_t>(nw) * nh <= static_cast<int64_t>(bw) * bh ||
          (!keyframe_recovery &&
           static_cast<int64_t>(nw) * nh >= context->keyframe_failed_pixels &&
           context->keyframe_size_budget_bytes <
               context->keyframe_failed_bytes &&
           now_ms - context->keyframe_failure_ms < 30000)) {
        return;
      }
    }
    if (nw * nh <= bw * bh) {
      return;
    }
    // The encoder has already demonstrated it cannot sustain the configured
    // frame rate at or above the remembered size. Higher network bandwidth
    // does not change that hardware ceiling, so the trial is not repeated on
    // every backoff expiry. The ceiling is still re-examined with an
    // exponential backoff: a transient overload (thermal spike, a concurrent
    // encode burst, a ceiling learned while the UI was animating) must not
    // pin the session at half resolution for its lifetime. The re-probe is
    // the ordinary upgrade probe below, which measures the frame rate at the
    // larger size for about a second and rolls back when it collapses.
    bool ceiling_reprobe = false;
    if (VideoAdaptationPolicy::IsBlockedByEncoderThroughputCeiling(
            static_cast<int64_t>(nw) * nh,
            context->encoder_throughput_ceiling.BaseArea())) {
      if (!VideoAdaptationPolicy::IsEncoderThroughputReprobeDue(
              now_ms, context->encoder_throughput_ceiling.ReprobeMs())) {
        return;
      }
      // Launching a re-probe into a still-saturated encoder re-measures the
      // overload it already lives in and costs a second of degraded frame
      // rate for nothing. Treat saturation as a reason to defer the deadline
      // by one backoff step instead of advancing the ladder: the probe never
      // ran, so this says nothing about capacity. An encoder that stays
      // saturated at the lower resolution is re-examined at most once per
      // backoff interval, bounding the probe rate for a permanently slow
      // encoder.
      if (VideoAdaptationPolicy::IsEncoderSaturated(
              sustained_encode_backlog, sustained_severe_encode_backlog,
              sustained_critical_encode_backlog,
              startup_critical_encode_backlog,
              sustained_high_encode_queue_drop,
              context->encoded_frame_rate_ready,
              context->measured_encoded_frame_rate,
              minimum_upgrade_frame_rate)) {
        context->encoder_throughput_ceiling.DeferReprobe(now_ms);
        return;
      }
      LOG_INFO(
          "Encoder throughput re-probe: channel={} ceiling={}x{} "
          "trial={}x{} step={}",
          channel_name, context->encoder_throughput_ceiling.Width(),
          context->encoder_throughput_ceiling.Height(), nw, nh,
          context->encoder_throughput_ceiling.ReprobeStep());
      ceiling_reprobe = true;
    }
    // During the initial fast-recovery window the bandwidth ceiling is already
    // confirmed — that is what makes the larger size the probe target at all.
    // Requiring a further sustained-healthy ageing of the lower size on top of
    // the first healthy measurement window adds no information in that case:
    // the probe itself measures the encoder frame rate at the new size for a
    // full second and rolls back cheaply if it collapses, so an optimistic
    // trial costs little and a sound one saves the whole ageing delay. The
    // measured healthy frame rate (the window that produced `healthy_since`)
    // is still required — only the extra ageing is relaxed, and only for the
    // initial recovery where the bandwidth confirmation is fresh. Steady-state
    // probes keep the full sustained-healthy requirement.
    const bool need_healthy_age = !initial_fast_recovery;
    const int effective_upgrade_frame_rate =
        (context->encoded_frame_rate_ready &&
         !sustained_high_encode_queue_drop && !sustained_high_pacer_rejection)
            ? VideoAdaptationPolicy::EffectiveUpgradeFrameRate(
                  effective_fps_cap, true,
                  context->measured_window_capture_frame_rate, balanced)
            : minimum_upgrade_frame_rate;
    if (!context->encoded_frame_rate_ready ||
        context->measured_encoded_frame_rate < effective_upgrade_frame_rate ||
        context->encoded_frame_rate_healthy_since_ms == 0 ||
        (need_healthy_age &&
         now_ms - context->encoded_frame_rate_healthy_since_ms <
             kFrameRateHealthyDurationMs) ||
        context->normalized_qp_ewma > kMaxNormalizedQpForUpgrade ||
        now_ms < context->next_resolution_upgrade_probe_ms ||
        now_ms - context->last_resolution_change_ms < upgrade_cooldown_ms) {
      return;
    }

    LOG_INFO("Resolution upgrade probe started: channel={} {}x{} -> {}x{}",
             channel_name, bw, bh, nw, nh);
    // Consume the early return only when the trial starts. A failed trial must
    // fall back to the ordinary budget hold and increasing retry backoff.
    if (keyframe_recovery) context->keyframe_resolution_recovery.reset();
    if (nw == context->source_width && nh == context->source_height) {
      context->native_resolution_probe_attempted = true;
    }
    context->resolution_upgrade_probe_active = true;
    // A ceiling re-probe uses the fast measurement window so a failed trial
    // costs at most about a second of degraded frame rate before rollback.
    context->resolution_upgrade_probe_fast = fast_recovery || ceiling_reprobe;
    context->resolution_upgrade_probe_base_width = bw;
    context->resolution_upgrade_probe_base_height = bh;
    context->resolution_upgrade_probe_target_width = nw;
    context->resolution_upgrade_probe_target_height = nh;
    context->resolution_upgrade_probe_sample_count = 0;
    context->resolution_upgrade_probe_started_ms = now_ms;
    context->resolution_upgrade_probe_measurement_started_ms = 0;
    context->target_width = nw;
    context->target_height = nh;
    context->encode_below_threshold_count = 0;
    context->last_resolution_change_ms = now_ms;
    context->ResetEncodedFrameRateTracking();
    context->ResetEncoderQualityTracking();
    context->ResetEncodeQueueDelayTracking();
    context->post_upgrade_protection_until_ms = 0;
    return;
  }

  // Downgrade
  auto [bw, bh] = base();
  if (context->last_resolution_change_ms > 0 &&
      now_ms - context->last_resolution_change_ms < downgrade_cooldown_ms) {
    context->encode_exceed_count = 0;
    return;
  }

  int downgrade_steps = 1;
  if (!context->encoded_frame_rate_ready) {
    downgrade_steps = startup_critical_encode_backlog ? 3 : 1;
  } else if (context->measured_encoded_frame_rate < 10 ||
             sustained_critical_encode_backlog) {
    downgrade_steps = 3;
  } else if (context->measured_encoded_frame_rate < kCriticalFrameRate) {
    downgrade_steps = 2;
  }

  int nw = bw;
  int nh = bh;
  for (int step = 0; step < downgrade_steps; ++step) {
    const auto next = resolution_adapter_
                          ? resolution_adapter_->GetNextLowerResolution(
                                nw, nh, context->source_width,
                                context->source_height)
                          : std::pair<int, int>{-1, -1};
    if (next.first <= 0 || next.second <= 0) {
      break;
    }
    nw = next.first;
    nh = next.second;
  }
  if (nw <= 0 || nh <= 0 || nw >= bw || nh >= bh) {
    context->encode_exceed_count = 0;
    return;
  }

  LOG_INFO(
      "Adaptive resolution downgrade: channel={} policy={} delay_avg_ms={} "
      "delay_p95_ms={} budget_ms={} encoded_fps={} capture_fps={} "
      "pacer_reject_percent={} encode_queue_drop_percent={} "
      "low_encoded={} low_capture={} high_pacer_reject={} "
      "high_encode_queue_drop={} qp={} steps={} {}x{} -> {}x{}",
      channel_name, maintain_frame_rate ? "frame_rate" : "balanced",
      context->average_encode_queue_delay_ms,
      context->p95_encode_queue_delay_ms, frame_budget_ms,
      context->measured_encoded_frame_rate,
      context->measured_capture_input_frame_rate,
      context->measured_pacer_rejection_percent,
      context->measured_encode_queue_drop_percent,
      sustained_low_encoded_frame_rate, sustained_low_capture_frame_rate,
      sustained_high_pacer_rejection,
      sustained_high_encode_queue_drop,
      context->last_encoder_quality_stats.qp, downgrade_steps, bw, bh, nw, nh);
  context->target_width = nw;
  context->target_height = nh;
  // A downgrade driven by encoder saturation — sustained encode backlog or
  // admission drops from full in-flight slots — proves the encoder cannot
  // sustain the configured frame rate at the size being left. Remember it as
  // a hardware ceiling so network recovery alone cannot probe straight back
  // into the same overload. Capture- or network-limited downgrades carry no
  // such evidence and leave the ceiling unset.
  if (VideoAdaptationPolicy::ShouldLatchEncoderThroughputCeiling(
          sustained_encode_backlog, sustained_high_encode_queue_drop,
          context->encoded_frame_rate_ready, capture_limited)) {
    // The downgrade target is the size the stream is moving to because the
    // larger one saturated: it is the largest size still considered safe, so
    // it becomes the ceiling's blocking boundary.
    context->encoder_throughput_ceiling.Set(bw, bh, nw, nh,
                                            context->measured_encoded_frame_rate,
                                            now_ms);
  }
  context->last_resolution_change_ms = now_ms;
  // A smaller output does not establish that the failed larger size works.
  context->ClearResolutionUpgradeProbe();
  context->ResetEncodedFrameRateTracking();
  context->ResetEncoderQualityTracking();
  context->ResetEncodeQueueDelayTracking();
  context->post_upgrade_protection_until_ms = 0;
}

int IceTransportController::EffectiveFrameRateCap(
    const std::shared_ptr<StreamContext>& context) const {
  // 0 means the per-stream cap has not been initialized yet (a context that
  // predates the ladder); fall back to the configured ceiling in that case.
  // When the ladder is disabled the cap is pinned to the configured rate so
  // behavior is bit-identical to the pre-ladder static cap.
  if (!fps_cap_ladder_enabled_) return media_config_.max_frame_rate;
  return VideoAdaptationPolicy::FrameRateCap(media_config_.max_frame_rate,
                                              context->current_fps_cap, IsLocalScreen());
}

void IceTransportController::ApplyFpsCapTransition(
    const std::string& channel_name,
    const std::shared_ptr<StreamContext>& context, int new_cap,
    const char* cause, int64_t now_ms) {
  const int old_cap = EffectiveFrameRateCap(context);
  if (new_cap <= 0 || new_cap == old_cap || IsLocalScreen()) return;
  // An active resolution probe is judging the encoder against the cadence it
  // was launched at. Changing the cap now rewrites that frame-rate bar
  // mid-trial: a 90->60 step landing inside a 1 s probe turned a measured
  // 76 fps (below the 90 fps bar of 82) into a pass against the 60 fps bar of
  // 55 and kept a size the launch cadence could not sustain. The probe's own
  // backlog/frame-rate verdict ends it within a bounded window; defer the cap
  // decision until then so the trial measures one operating point.
  if (context->resolution_upgrade_probe_active) return;
  LOG_INFO("FPS cap step {}: {} -> {} (configured={}, cause={})",
           new_cap < old_cap ? "down" : "up", old_cap, new_cap,
           media_config_.max_frame_rate, cause);
  context->current_fps_cap = new_cap;
  context->fps_cap_last_transition_ms = now_ms;
  context->fps_cap_healthy_since_ms = 0;
  // Reset the encoded-frame-rate measurement window so samples collected at
  // the previous cadence cannot be misread as a failure (or a false recovery)
  // at the new one. Bitrate, resolution and keyframe state survive — only the
  // rate statistics are cadence-dependent.
  context->ResetEncodedFrameRateTracking();
  // Push the new target rate to the encoder. This is best-effort and purely a
  // hint — the cadence gate and rate-control dropper already enforce the cap on
  // admission, so correctness never depends on it. It MUST NOT be called
  // synchronously here: this runs under stream_senders_mutex_ (adaptation/CC
  // thread) and a synchronous codec property setter can block on the codec's
  // internal lock while EncodeFrame/Invalidate holds that lock waiting for the
  // output callback, which itself needs stream_senders_mutex_ — an ABBA
  // deadlock (the same hazard the encoding-speed-priority path serializes
  // against by posting to the encode queue). Post it there instead, dropping
  // the lock for the actual setter exactly like that path does.
  if (context->codec && task_queue_encode_) {
    std::weak_ptr<IceTransportController> weak_self = shared_from_this();
    std::weak_ptr<StreamContext> weak_context = context;
    std::weak_ptr<MediaCodec> weak_codec = context->codec;
    task_queue_encode_->PostTask(
        [weak_self, weak_context, weak_codec, channel_name, new_cap] {
          auto self = weak_self.lock();
          auto context = weak_context.lock();
          auto codec = weak_codec.lock();
          if (!self || !context || !codec) return;
          std::unique_lock lock(self->stream_senders_mutex_);
          const auto current = self->stream_senders_.find(channel_name);
          if (!self->is_running_.load() ||
              current == self->stream_senders_.end() ||
              current->second != context || context->codec != codec)
            return;
          // Skip a stale setter if the cap has already moved past this one.
          if (context->current_fps_cap != new_cap) return;
          lock.unlock();
          codec->SetTargetFrameRate(new_cap);
        });
  }
  // The resolution adapter scales its required bitrate by sqrt(fps/30). Now
  // that encoding runs at a lower cadence the spatial rung the same bitrate
  // affords is larger — update the adapter so resolution adaptation does not
  // needlessly downscale while we are already saving bits temporally.
  if (resolution_adapter_) {
    resolution_adapter_->SetPreferences(video_quality_, new_cap,
                                        media_config_.video_degradation_preference);
  }
}

void IceTransportController::EvaluateFpsCapLadder(
    const std::string& channel_name,
    const std::shared_ptr<StreamContext>& context, bool capture_limited,
    bool zero_hz_idle, bool should_downgrade_for_health, int64_t now_ms) {
  if (!fps_cap_ladder_enabled_) return;
  const int configured = media_config_.max_frame_rate;
  if (!VideoAdaptationPolicy::IsFpsCapLadderRelevant(configured)) return;
  const auto pref = media_config_.video_degradation_preference;
  const int cap = EffectiveFrameRateCap(context);

  // 0 Hz interaction: a static screen produces almost no frames, so the
  // encoded-rate measurements are meaningless for capacity. Never step the
  // cap while idle; the wake transition already resets rate tracking and the
  // cap resumes evaluating once real content flows.
  if (zero_hz_idle) return;

  const bool stepdown_cooled =
      context->fps_cap_last_transition_ms == 0 ||
      now_ms - context->fps_cap_last_transition_ms >=
          VideoAdaptationPolicy::kFpsCapStepDownCooldownMs;

  // Fine spatial steps keep motion smooth without committing to a much lower
  // cadence. At the spatial floor, reducing cadence can still relieve load.
  if (should_downgrade_for_health && stepdown_cooled &&
      VideoAdaptationPolicy::ShouldStepDownFpsCapBeforeResolution(
          configured, cap, pref, capture_limited)) {
    if (pref == MiniRtcVideoDegradationPreference::MaintainFrameRate && resolution_adapter_) {
      const auto lower = resolution_adapter_->GetNextLowerResolution(
          context->target_width.value_or(context->source_width),
          context->target_height.value_or(context->source_height),
          context->source_width, context->source_height);
      if (lower.first > 0) return;
    }
    const int next = VideoAdaptationPolicy::NextLowerFrameRateCap(cap);
    ApplyFpsCapTransition(channel_name, context, next, "frame_health", now_ms);
    return;
  }

  // Step up: only when the stream is measurably healthy at the current cap,
  // the preference ladder has headroom above, and both the longer hold and
  // the longer cooldown have elapsed. Healthy means the measured encoded rate
  // reaches the upgrade bar for the *current* cap (we are comfortably
  // sustaining everything we are allowed to send).
  const int upgrade_bar = VideoAdaptationPolicy::UpgradeFrameRate(cap, false);
  const bool healthy_now = context->encoded_frame_rate_ready &&
                           context->measured_encoded_frame_rate >= upgrade_bar;
  if (healthy_now) {
    if (context->fps_cap_healthy_since_ms == 0) {
      context->fps_cap_healthy_since_ms = now_ms;
    }
  } else {
    context->fps_cap_healthy_since_ms = 0;
  }

  const bool stepup_cooled =
      context->fps_cap_last_transition_ms == 0 ||
      now_ms - context->fps_cap_last_transition_ms >=
          VideoAdaptationPolicy::kFpsCapStepUpCooldownMs;
  const bool stepup_held =
      context->fps_cap_healthy_since_ms > 0 &&
      now_ms - context->fps_cap_healthy_since_ms >=
          VideoAdaptationPolicy::kFpsCapStepUpHoldMs;
  const bool not_blocked = now_ms >= context->fps_cap_stepup_ineligible_until_ms;

  // Anti-oscillation guard: encoded-rate health is measured at the encoder,
  // which the network does not limit, so a capped stream almost always reads
  // healthy and would step straight back up — only for the bandwidth ceiling
  // to force it down again (an observed 48<->60 ping-pong). Pixel-priority
  // modes recover the cap only once the spatial size is native: a higher cap
  // would shrink the affordable size and cost pixels. MaintainFrameRate is
  // the opposite contract — it recovers the configured cadence on encoder
  // health alone, because waiting for native would ratchet the cap down
  // forever whenever the link cannot afford native at any cadence. A cadence
  // change is also deferred while a spatial probe is measuring at the current
  // one (ApplyFpsCapTransition enforces the same rule).
  const int64_t source_area =
      static_cast<int64_t>(context->source_width) * context->source_height;
  const int64_t current_area =
      static_cast<int64_t>(context->target_width.value_or(context->source_width)) *
      context->target_height.value_or(context->source_height);
  const bool resolution_at_native =
      source_area <= 0 || current_area >= source_area;
  const bool native_required =
      VideoAdaptationPolicy::FpsCapStepUpNeedsNativeResolution(
          media_config_.video_degradation_preference);
  const bool resolution_recovered = !native_required || resolution_at_native;
  if (!should_downgrade_for_health && healthy_now && stepup_held &&
      stepup_cooled && not_blocked && !capture_limited &&
      !context->resolution_upgrade_probe_active && resolution_recovered &&
      VideoAdaptationPolicy::ShouldStepUpFpsCap(configured, cap)) {
    const int next =
        VideoAdaptationPolicy::NextHigherFrameRateCap(cap, configured);
    ApplyFpsCapTransition(channel_name, context, next, "recovered", now_ms);
  }
}

void IceTransportController::FullIntraRequest() {
  FullIntraRequestAllVideoStreams();
}

void IceTransportController::FullIntraRequestAllVideoStreams() {
  std::vector<std::string> channel_names;
  {
    std::shared_lock lock(stream_senders_mutex_);
    for (const auto& stream_sender : stream_senders_) {
      const auto& context = stream_sender.second;
      if (context && context->type == StreamType::kVideo) {
        channel_names.push_back(stream_sender.first);
      }
    }
  }

  if (channel_names.empty()) {
    // Preserve an early request until the first video sender is available.
    b_force_i_frame_ = true;
    return;
  }

  std::lock_guard<std::mutex> lock(force_i_frame_streams_mutex_);
  for (const auto& channel_name : channel_names) {
    force_i_frame_streams_.insert(channel_name);
  }
}

void IceTransportController::FullIntraRequest(uint32_t media_ssrc) {
  std::string channel_name;
  if (media_ssrc != 0) {
    std::shared_lock lock(stream_senders_mutex_);
    for (const auto& [name, context] : stream_senders_) {
      if (context && context->type == StreamType::kVideo &&
          context->ssrc.value_or(0) == media_ssrc) {
        channel_name = name;
        break;
      }
    }
  }

  if (media_ssrc != 0 && channel_name.empty()) {
    LOG_WARN("Ignoring FIR for unknown media SSRC {}", media_ssrc);
    return;
  }
  FullIntraRequest(channel_name);
}

int IceTransportController::OnVideoEncoded(
    const std::string& channel_name,
    const std::shared_ptr<StreamContext>& context, int queue_delay_ms,
    bool measure_encode_delay, const EncodedFrame& encoded_frame,
    uint64_t settings_generation, bool* submitted) {
  if (!is_running_.load()) {
    return -1;
  }

  frames_encoded_total_.fetch_add(1, std::memory_order_acq_rel);
  if (!first_encoded_output_logged_.exchange(true, std::memory_order_acq_rel)) {
    LOG_INFO(
        "First encoded frame output: remote={} codec={} resolution={}x{} "
        "since_ready_ms={}",
        remote_user_id_, VideoCodecTypeName(video_codec_type_),
        encoded_frame.EncodedWidth(), encoded_frame.EncodedHeight(),
        MediaReadyElapsedMs());
  }

  // Asynchronous encoders can finish after the transport has stopped. Avoid
  // putting their output into a paused pacer or continuing its reference chain.
  if (!media_transport_ready_.load()) {
    context->video_stage_callback_drop_total.fetch_add(1, std::memory_order_relaxed);
    FullIntraRequest(channel_name);
    return 0;
  }

  {
    std::unique_lock lock(stream_senders_mutex_);
    if (video_send_paused_) {
      context->video_stage_callback_drop_total.fetch_add(1, std::memory_order_relaxed);
      return 0;
    }
    auto it = stream_senders_.find(channel_name);
    if (it == stream_senders_.end() || it->second != context ||
        !context->transceiver ||
        context->video_settings_generation != settings_generation) {
      context->video_stage_callback_drop_total.fetch_add(1, std::memory_order_relaxed);
      return -1;
    }

    context->last_active_time = clock_->CurrentTimeMs();
    const bool keyframe =
        encoded_frame.FrameType() == VideoFrameType::kVideoFrameKey;
    size_t budget = context->keyframe_size_budget_bytes;
    if (context->discarded_keyframe_capture_us > 0 &&
        encoded_frame.CapturedTimestamp() > 0 &&
        encoded_frame.CapturedTimestamp() <=
            context->discarded_keyframe_capture_us) {
      return 0;
    }
    const int64_t now_ms = clock_->CurrentTimeMs();
    if (context->startup_keyframe_pending &&
        (context->resolution_upgrade_network_blocked ||
         now_ms - context->startup_keyframe_started_ms >=
             kStartupKeyFrameTimeoutMs)) {
      context->FinishStartupKeyframe();
      budget = context->keyframe_size_budget_bytes;
    }
    if (budget > 0 && keyframe && encoded_frame.Size() > budget) {
      bool startup_retry = false;
      if (context->startup_keyframe_pending) {
        startup_retry = ++context->startup_keyframe_retry_count == 1;
        if (!startup_retry) {
          context->FinishStartupKeyframe();
          budget = context->keyframe_size_budget_bytes;
        }
      }
      // One modest overshoot at a proven healthy size can be scene-dependent.
      // Discard it and request one fresh keyframe before changing resolution.
      // Never send over budget or grant this retry to an unproven upgrade.
      const bool retry_same_resolution =
          media_config_.video_degradation_preference ==
              MiniRtcVideoDegradationPreference::Balanced &&
          media_config_.video_content_type == MiniRtcVideoContentType::ScreenContent &&
          !context->resolution_upgrade_probe_active &&
          !context->awaiting_budget_keyframe &&
          !context->resolution_upgrade_network_blocked &&
          context->keyframe_budget_retry_count == 0 &&
          encoded_frame.EncodedWidth() == context->target_width &&
          encoded_frame.EncodedHeight() == context->target_height &&
          context->encoded_frame_rate_ready &&
          context->measured_encoded_frame_rate >=
              VideoAdaptationPolicy::UpgradeFrameRate(
                  media_config_.max_frame_rate, true) &&
          context->encoded_frame_rate_healthy_since_ms > 0 &&
          now_ms - context->encoded_frame_rate_healthy_since_ms >= 2000 &&
          now_ms - context->last_resolution_change_ms >= 2000 &&
          context->encode_queue_delay_window_ready &&
          context->p95_encode_queue_delay_ms <= 33 &&
          context->normalized_qp_ewma >= 0 &&
          context->normalized_qp_ewma <= 0.60f &&
          static_cast<double>(encoded_frame.Size()) <= budget * 1.25;
      if (retry_same_resolution) {
        context->keyframe_resolution_recovery =
            StreamContext::KeyframeResolutionRecovery{
                static_cast<int>(encoded_frame.EncodedWidth()),
                static_cast<int>(encoded_frame.EncodedHeight()),
                now_ms + 30000};
        context->keyframe_same_resolution_retry = true;
        context->keyframe_budget_retry_count = 1;
        context->awaiting_budget_keyframe = true;
        context->discarded_keyframe_capture_us =
            std::max(context->discarded_keyframe_capture_us,
                     encoded_frame.CapturedTimestamp());
        FullIntraRequest(channel_name);
        return 0;
      }
      // Preserve the hard send budget, but a small first overshoot only needs
      // a proportional resize. Repeated or large overshoots need more headroom
      // because size does not scale exactly with area across key frames.
      const bool small_first_overshoot =
          context->keyframe_budget_retry_count == 0 &&
          static_cast<double>(encoded_frame.Size()) <=
              static_cast<double>(budget) * 1.10;
      const double headroom = small_first_overshoot ? 0.98 : 0.8;
      double scale = std::sqrt(headroom * static_cast<double>(budget) /
                               encoded_frame.Size());
      if (startup_retry) {
        // The first screen gets one smaller attempt with its extra budget.
        // Leave enough headroom to avoid spending startup on tiny resizes.
        scale = std::min(scale, 0.75);
      }
      context->keyframe_budget_retry_count =
          std::min(1000, context->keyframe_budget_retry_count + 1);
      const int width = std::max(
          2, static_cast<int>(encoded_frame.EncodedWidth() * scale) & ~1);
      const int height = std::max(
          2, static_cast<int>(encoded_frame.EncodedHeight() * scale) & ~1);
      NoteKeyframeBudgetFailure(context, width, height);
      context->keyframe_failed_pixels =
          static_cast<int64_t>(encoded_frame.EncodedWidth()) *
          encoded_frame.EncodedHeight();
      context->keyframe_failed_bytes =
          encoded_frame.Size() + encoded_frame.Size() / 20;
      context->keyframe_failure_ms = clock_->CurrentTimeMs();
      context->last_resolution_change_ms = clock_->CurrentTimeMs();
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      context->post_upgrade_protection_until_ms = 0;
      context->discarded_keyframe_capture_us =
          std::max(context->discarded_keyframe_capture_us,
                   encoded_frame.CapturedTimestamp());
      FullIntraRequest(channel_name);
      return 0;
    }
    if (context->awaiting_budget_keyframe && !keyframe) {
      // These frames may reference the key frame we discarded, including
      // output already in flight in an asynchronous hardware encoder.
      FullIntraRequest(channel_name);
      return 0;
    }
    if (keyframe) {
      if (context->startup_keyframe_pending) {
        context->FinishStartupKeyframe();
      }
      if (context->keyframe_resolution_recovery) {
        auto& recovery = *context->keyframe_resolution_recovery;
        const int64_t pixels =
            static_cast<int64_t>(encoded_frame.EncodedWidth()) *
            encoded_frame.EncodedHeight();
        const int64_t target_pixels =
            static_cast<int64_t>(recovery.width) * recovery.height;
        if (encoded_frame.EncodedWidth() == recovery.width &&
            encoded_frame.EncodedHeight() == recovery.height) {
          context->keyframe_resolution_recovery.reset();
        } else if (pixels > 0 && pixels < target_pixels &&
                   pixels * 2 >= target_pixels &&
                   clock_->CurrentTimeMs() < recovery.expires_ms) {
          // Only extrapolate from a nearby, successfully encoded size. Keep
          // 25% margin and enforce the hard budget again at the trial size.
          recovery.projected_bytes = static_cast<double>(encoded_frame.Size()) *
                                     target_pixels / pixels * 1.25;
        }
      }
      context->awaiting_budget_keyframe = false;
      context->keyframe_same_resolution_retry = false;
      context->keyframe_budget_retry_count = 0;
    }
    context->video_rate_control.Fill(encoded_frame.Size(), keyframe,
                                     clock_->CurrentTimeMs());
  }

  if (measure_encode_delay) {
    MaybeDegradeResolutionOnEncodeTime(channel_name, queue_delay_ms,
                                       encoded_frame, settings_generation);
  }

  std::shared_lock lock(stream_senders_mutex_);
  if (!is_running_.load()) {
    return -1;
  }
  if (video_send_paused_) return 0;

  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || it->second != context ||
      !context->transceiver ||
      context->video_settings_generation != settings_generation) {
    return -1;
  }

  const int64_t now_ms = clock_->CurrentTimeMs();
  const int64_t encoded_ms = encoded_frame.EncodedTimestamp() / 1000;
  context->video_send_diagnostics.OnEncoded(
      encoded_frame.CapturedTimestamp(),
      encoded_ms > 0 && encoded_ms <= now_ms ? encoded_ms : now_ms,
      encoded_frame.FrameType() == VideoFrameType::kVideoFrameKey,
      encoded_frame.Size());
  const int result = context->transceiver->SendVideo(encoded_frame);
  if (submitted) *submitted = result >= 0;
  if (result < 0) {
    context->video_send_diagnostics.OnPacketDiscarded(
        encoded_frame.CapturedTimestamp());
  }
  return result;
}

int IceTransportController::SendAudio(const MiniRtcAudioFrame* audio_frame,
                                      const std::string& channel_name) {
  if (!is_running_.load() || !audio_frame || !audio_frame->data ||
      audio_frame->size == 0) {
    return -1;
  }

  std::shared_lock lock(stream_senders_mutex_);
  if (audio_send_paused_) return 0;
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second) {
    if (!is_running_.load()) {
      return -1;
    }
    LOG_ERROR("Failed to find stream sender [{}]", channel_name);
    return -1;
  }
  auto& context = it->second;
  if (!CheckStreamContext(channel_name, context, StreamType::kAudio)) {
    return -1;
  }

  const int64_t captured_timestamp_us =
      audio_frame->captured_timestamp != 0
          ? static_cast<int64_t>(audio_frame->captured_timestamp)
          : clock_->CurrentTimeUs();
  int ret = context->codec->Encode(
      reinterpret_cast<const uint8_t*>(audio_frame->data), audio_frame->size,
      [this, channel_name, context, captured_timestamp_us](
          char* encoded_audio_buffer, size_t size,
          uint32_t samples_per_channel) -> int {
        context->last_active_time = clock_->CurrentTimeMs();
        return context->transceiver->SendAudio(
            encoded_audio_buffer, size, samples_per_channel,
            captured_timestamp_us);
      });

  return ret;
}

int IceTransportController::SendData(const char* data, size_t size,
                                     const std::string& channel_name) {
  if (!is_running_.load()) {
    return -1;
  }

  std::shared_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second) {
    if (!is_running_.load()) {
      return -1;
    }
    LOG_ERROR("Failed to find stream sender [{}]", channel_name);
    return -1;
  }
  auto& context = it->second;
  if (!CheckStreamContext(channel_name, context, StreamType::kData)) {
    return -1;
  }

  return context->transceiver->SendData(data, size);
}

int IceTransportController::SendReliableData(const char* data, size_t size,
                                             const std::string& channel_name) {
  if (!is_running_.load()) {
    return -1;
  }

  std::shared_lock lock(stream_senders_mutex_);
  auto it = stream_senders_.find(channel_name);
  if (it == stream_senders_.end() || !it->second) {
    if (!is_running_.load()) {
      return -1;
    }
    LOG_ERROR("Failed to find stream sender [{}]", channel_name);
    return -1;
  }
  auto& context = it->second;
  if (!CheckStreamContext(channel_name, context, StreamType::kData)) {
    return -1;
  }

  return context->transceiver->SendReliableData(data, size);
}

void IceTransportController::UpdateNetworkAvaliablity(bool network_available) {
  ice_ready_.store(network_available);
  if (!network_available) {
    dtls_ready_.store(false);
  }
  UpdateMediaTransportState();
}

void IceTransportController::SetVideoJitterBufferDisabled(bool disabled) {
  video_jitter_buffer_disabled_.store(disabled, std::memory_order_relaxed);
  // Propagate to any video receive channels that already exist. Channels
  // constructed later pick the flag up in AddVideoReceiveChannel.
  std::shared_lock lock(stream_receivers_mutex_);
  for (auto& [_, context] : stream_receivers_) {
    if (context && context->type == StreamType::kVideo && context->transceiver) {
      context->transceiver->SetVideoJitterBufferDisabled(disabled);
    }
  }
}

void IceTransportController::SetVideoGapCompensation(bool enabled) {
  video_gap_compensation_mode_.store(enabled ? 1 : 0,
                                     std::memory_order_relaxed);
  // Same ordering as SetVideoJitterBufferDisabled: publish first, then apply
  // to current channels under the receiver lock. AddVideoReceiveChannel holds
  // the exclusive lock, so a channel cannot be created between the publish and
  // the sweep without observing the new mode.
  std::shared_lock lock(stream_receivers_mutex_);
  for (auto& [_, context] : stream_receivers_) {
    if (context && context->type == StreamType::kVideo && context->transceiver) {
      context->transceiver->SetVideoGapCompensation(enabled);
    }
  }
}

void IceTransportController::SetNetworkPath(NetworkPath path) {
  const bool relay_path = path == NetworkPath::kRelay;
  network_path_.store(path);
  {
    std::shared_lock recv_lock(stream_receivers_mutex_);
    for (auto& [_, context] : stream_receivers_) {
      if (context && context->type == StreamType::kVideo && context->transceiver) {
        context->transceiver->SetRelayPath(relay_path);
      }
    }
  }
  if (!task_queue_cc_ || !controller_) return;

  // Queue the reset while holding the adapter lock, before any packet on the
  // new route can enqueue its sent/feedback notification to congestion control.
  std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
  rtc::NetworkRoute route;
  route.connected = true;
  route.local = route.local.CreateWithTurn(relay_path);
  const uint64_t route_id = transport_feedback_adapter_.SetNetworkRoute(route);
  task_queue_cc_->PostTask([this, path, relay_path, route_id] {
    if (!controller_) return;
    cc_route_id_ = route_id;
    ResetFecAdaptation(false);
    const auto now = webrtc_clock_->CurrentTime();
    if (paced_sender_) {
      paced_sender_->PauseProbingUntil(now);
      if (media_config_.video_content_type ==
          MiniRtcVideoContentType::ScreenContent) {
        paced_sender_->SetQueueTimeLimit(
            TimeDelta::Millis(DesktopPacerQueueLimitMs(relay_path)));
      }
    }
    PostUpdates(controller_->SetNetworkPath(path, now));
  });
}

bool IceTransportController::CanProbeWithoutMedia() {
  std::shared_lock lock(stream_senders_mutex_);
  for (const auto& [_, context] : stream_senders_) {
    if (context && context->type == StreamType::kVideo &&
        context->transceiver && context->transceiver->CanGeneratePadding()) {
      return true;
    }
  }
  return false;
}

void IceTransportController::UpdateMediaTransportState() {
  const bool transport_ready =
      ice_ready_.load() && (!enable_srtp_ || dtls_ready_.load());
  const bool allow_probe_without_media =
      transport_ready && CanProbeWithoutMedia();
  if (transport_ready && !media_transport_ready_.load()) {
    // Arm every video stream before publishing readiness to capture threads.
    // Repeated ICE READY notifications must not request extra key frames.
    if (clock_) {
      media_ready_time_us_.store(clock_->CurrentTimeUs(),
                                 std::memory_order_release);
    }
    FullIntraRequestAllVideoStreams();
  }
  const bool was_transport_ready =
      media_transport_ready_.exchange(transport_ready);

  if (task_queue_pacer_ && paced_sender_) {
    auto paced_sender = paced_sender_;
    task_queue_pacer_->PostTask(
        [paced_sender, allow_probe_without_media, transport_ready,
         was_transport_ready]() mutable {
          paced_sender->SetAllowProbeWithoutMediaPacket(
              allow_probe_without_media);
          paced_sender->SetTransportReady(transport_ready);
          if (transport_ready && !was_transport_ready) {
            paced_sender->EnsureStarted();
          }
        });
  }

  if (task_queue_cc_ && controller_) {
    task_queue_cc_->PostTask(
        [this, transport_ready, was_transport_ready]() mutable {
          if (!controller_) {
            return;
          }
          if (transport_ready != was_transport_ready) {
            ResetFecAdaptation();
            webrtc::NetworkAvailability msg;
            msg.at_time = webrtc::Timestamp::Millis(
                webrtc_clock_->TimeInMilliseconds());
            msg.network_available = transport_ready;
            PostUpdates(controller_->OnNetworkAvailability(msg));
          }
        });
  }
}

int64_t IceTransportController::MediaReadyElapsedMs() const {
  const int64_t ready_us = media_ready_time_us_.load(std::memory_order_acquire);
  if (ready_us == 0 || !clock_) {
    return -1;
  }
  return (clock_->CurrentTimeUs() - ready_us) / 1000;
}

IceTransportController::SessionFrameStats
IceTransportController::GetSessionFrameStats() const {
  SessionFrameStats stats;
  stats.frames_encoded = frames_encoded_total_.load(std::memory_order_acquire);
  stats.frames_sent = frames_sent_total_.load(std::memory_order_acquire);
  stats.frames_decoded = frames_decoded_total_.load(std::memory_order_acquire);
  stats.creation_time_us = creation_time_us_;
  stats.first_sent_time_us = first_sent_time_us_.load(std::memory_order_acquire);
  stats.first_decoded_time_us = first_decoded_time_us_.load(std::memory_order_acquire);
  stats.media_ready_time_us =
      media_ready_time_us_.load(std::memory_order_acquire);
  stats.codec_type = video_codec_type_;
  stats.max_frame_rate = media_config_.max_frame_rate;
  {
    std::shared_lock lock(stream_senders_mutex_);
    for (const auto& [name, context] : stream_senders_) {
      if (context && context->type == StreamType::kVideo &&
          context->direction == StreamDirection::kSend) {
        stats.video_send_frames_in +=
            context->video_stage_in_total.load(std::memory_order_relaxed);
      }
    }
  }
  return stats;
}

std::function<int(const char*, size_t)>
IceTransportController::CreateUnpacedSendFunction(StreamType type) {
  std::weak_ptr<IceTransportController> weak_self = shared_from_this();
  // Each channel has its own serialized sender thread and scratch buffer.
  return [weak_self, type, protected_packet = std::vector<uint8_t>()](
             const char* data, size_t size) mutable -> int {
    auto self = weak_self.lock();
    if (!self || !self->ice_agent_) {
      return -2;
    }
    if (self->PrepareUnpacedPacket(data, size, protected_packet) < 0) return -1;

    const int result = self->ice_agent_->Send(data, size);
    if (result >= 0 && self->ice_io_statistics_) {
      if (type == StreamType::kAudio) {
        self->ice_io_statistics_->UpdateAudioOutboundBytes(
            static_cast<uint32_t>(size));
      } else {
        self->ice_io_statistics_->UpdateDataOutboundBytes(
            static_cast<uint32_t>(size));
      }
    }
    return result;
  };
}

int IceTransportController::PrepareUnpacedPacket(
    const char*& data, size_t& size, std::vector<uint8_t>& protected_packet) {
  if (!media_transport_ready_.load() || !data || size < 4 ||
      (static_cast<uint8_t>(data[0]) >> 6) != 2) {
    return -1;
  }
  // Sender reports retain the RTCP path. Only a negotiated capability may
  // enable audio/data SRTP; a decryption error never changes that mode.
  const uint8_t packet_type = static_cast<uint8_t>(data[1]);
  const bool is_rtcp = packet_type >= 192 && packet_type <= 223;
  if (enable_srtp_ && audio_data_srtp_enabled_ && !is_rtcp) {
    const int result = ProtectOutgoingPacket(data, size, protected_packet);
    if (result < 0) {
      LOG_ERROR("SRTP protect failed: {} ({})",
                SrtpEngine::ErrToStr(static_cast<srtp_err_status_t>(-result)),
                -result);
      return -1;
    }
    data = reinterpret_cast<const char*>(protected_packet.data());
    size = protected_packet.size();
  }
  return 0;
}

int IceTransportController::ProtectOutgoingPacket(
    const char* data, size_t size, std::vector<uint8_t>& protected_packet) {
  if (!data || size < 12 ||
      size > static_cast<size_t>(std::numeric_limits<int>::max() - 16)) {
    return -static_cast<int>(srtp_err_status_bad_param);
  }
  // The maps remain immutable after this acquire observes publication.
  if (!dtls_ready_.load()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }
  const auto* bytes = reinterpret_cast<const uint8_t*>(data);
  const uint32_t ssrc = (static_cast<uint32_t>(bytes[8]) << 24) |
                        (static_cast<uint32_t>(bytes[9]) << 16) |
                        (static_cast<uint32_t>(bytes[10]) << 8) | bytes[11];
  auto it = ssrc_to_srtp_sender_.find(ssrc);
  if (it == ssrc_to_srtp_sender_.end() || !it->second ||
      !it->second->valid()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }
  protected_packet.resize(size + 16);
  std::memcpy(protected_packet.data(), data, size);
  int len = static_cast<int>(size);
  const int result = it->second->protectRtp(protected_packet.data(), &len);
  if (result == 0) {
    protected_packet.resize(static_cast<size_t>(len));
  }
  return result;
}

int IceTransportController::ProtectOutgoingPacketInPlace(
    uint8_t* buffer, size_t size, size_t* protected_size) {
  if (!buffer || !protected_size || size < 12 ||
      size > static_cast<size_t>(std::numeric_limits<int>::max() - 16)) {
    return -static_cast<int>(srtp_err_status_bad_param);
  }
  if (!dtls_ready_.load()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }
  const uint32_t ssrc = (static_cast<uint32_t>(buffer[8]) << 24) |
                        (static_cast<uint32_t>(buffer[9]) << 16) |
                        (static_cast<uint32_t>(buffer[10]) << 8) | buffer[11];
  auto it = ssrc_to_srtp_sender_.find(ssrc);
  if (it == ssrc_to_srtp_sender_.end() || !it->second ||
      !it->second->valid()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }
  int len = static_cast<int>(size);
  const int result = it->second->protectRtp(buffer, &len);
  if (result == 0) {
    *protected_size = static_cast<size_t>(len);
  }
  return result;
}

int IceTransportController::DecryptIncomingPacket(uint8_t* buffer, int* size,
                                                  uint32_t* out_ssrc) {
  if (!buffer || !size || *size < 12) {
    return -static_cast<int>(srtp_err_status_bad_param);
  }

  uint8_t version = (buffer[0] >> 6) & 0x03;
  if (version != 2) {
    return -static_cast<int>(srtp_err_status_bad_param);
  }

  uint32_t ssrc = (static_cast<uint32_t>(buffer[8]) << 24) |
                  (static_cast<uint32_t>(buffer[9]) << 16) |
                  (static_cast<uint32_t>(buffer[10]) << 8) |
                  (static_cast<uint32_t>(buffer[11]));
  if (out_ssrc) {
    *out_ssrc = ssrc;
  }

  if (!dtls_ready_.load()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }
  auto it = ssrc_to_srtp_receiver_.find(ssrc);
  if (it == ssrc_to_srtp_receiver_.end() || !it->second ||
      !it->second->valid()) {
    return -static_cast<int>(srtp_err_status_no_ctx);
  }

  int len = *size;
  const int result = it->second->unprotectRtp(buffer, &len);
  if (result < 0) {
    return result;
  }

  *size = len;
  return 0;
}

int IceTransportController::OnReceiveVideoRtpPacket(const char* data,
                                                    size_t size,
                                                    uint32_t ssrc) {
  std::shared_lock lock(stream_receivers_mutex_);
  const auto name_it = ssrc_to_name_.find(ssrc);
  if (name_it != ssrc_to_name_.end()) {
    const auto recv_it = stream_receivers_.find(name_it->second);
    if (recv_it != stream_receivers_.end() && recv_it->second &&
        recv_it->second->transceiver) {
      return recv_it->second->transceiver->OnReceiveRtpPacket(data, size);
    }
  }
  return -1;
}

int IceTransportController::OnReceiveAudioRtpPacket(const char* data,
                                                    size_t size,
                                                    uint32_t ssrc) {
  std::shared_lock lock(stream_receivers_mutex_);
  const auto name_it = ssrc_to_name_.find(ssrc);
  if (name_it != ssrc_to_name_.end()) {
    const auto recv_it = stream_receivers_.find(name_it->second);
    if (recv_it != stream_receivers_.end() && recv_it->second &&
        recv_it->second->transceiver) {
      return recv_it->second->transceiver->OnReceiveRtpPacket(data, size);
    }
  }

  return -1;
}

int IceTransportController::OnReceiveDataRtpPacket(const char* data,
                                                   size_t size, uint32_t ssrc) {
  std::shared_lock lock(stream_receivers_mutex_);
  const auto name_it = ssrc_to_name_.find(ssrc);
  if (name_it != ssrc_to_name_.end()) {
    const auto recv_it = stream_receivers_.find(name_it->second);
    if (recv_it != stream_receivers_.end() && recv_it->second &&
        recv_it->second->transceiver) {
      return recv_it->second->transceiver->OnReceiveRtpPacket(data, size);
    }
  } else {
    LOG_ERROR("Can not find ssrc {}", ssrc);
  }

  return -1;
}

int IceTransportController::OnReceiveDataAckRtpPacket(
    const char* data, size_t size, uint32_t ssrc,
    const std::string& channel_name) {
  std::shared_lock lock(stream_senders_mutex_);
  const auto sender_it = stream_senders_.find(channel_name);
  if (sender_it != stream_senders_.end() && sender_it->second &&
      sender_it->second->transceiver) {
    return sender_it->second->transceiver->OnReceiveRtpPacket(data, size);
  }

  return -1;
}

void IceTransportController::OnReceiveCompleteFrame(
    std::unique_ptr<ReceivedFrame> received_frame, const std::string& channel_name,
    std::shared_ptr<DecodeReservation> reservation) {
  if (!task_queue_decode_) {
    LOG_ERROR("Decode task queue is nullptr");
    return;
  }

  if (!received_frame || !is_running_.load()) return;
  const std::weak_ptr<IceTransportController> weak_self = shared_from_this();
  const auto backlog = reservation->backlog;
  auto submit = [weak_self, channel_name, received_frame = std::move(received_frame),
                 reservation = std::move(reservation), encoded_delivered = false](
                    IceTransportController* self, bool inline_only) mutable {
    std::shared_ptr<MediaCodec> codec;
    std::shared_ptr<MediaChannel> transceiver;
    std::shared_ptr<StreamContext> stream_context;
    OnReceiveVideo on_receive_video = nullptr;
    std::string remote_user_id;
    void* user_data = nullptr;

    {
      std::shared_lock lock(self->stream_receivers_mutex_);
      auto it = self->stream_receivers_.find(channel_name);
      if (it == self->stream_receivers_.end() || !it->second) {
        LOG_ERROR("Failed to find stream receiver [{}]", channel_name);
        return true;
      }

      auto& context = it->second;
      if (!self->CheckStreamContext(channel_name, context, StreamType::kVideo)) {
        return true;
      }

      codec = context->codec;
      transceiver = context->transceiver;
      stream_context = context;
      on_receive_video = self->on_receive_video_;
      remote_user_id = self->remote_user_id_;
      user_data = self->user_data_;
    }

    if (inline_only && (!codec || reservation->previously_pending >= kMaxPendingDecodeOutputs))
      return false;
    // The encoded observer borrows the bytes before decoding and may request
    // an IDR. A cold/recovery fallback must not deliver this frame twice.
    if (!encoded_delivered && self->on_receive_encoded_video_ &&
        self->video_codec_type_ == VideoCodecType::H264 &&
        self->on_receive_encoded_video_(
            received_frame->Buffer(), received_frame->Size(),
            received_frame->CapturedTimestamp(), remote_user_id.data(),
            remote_user_id.size(), channel_name.data(), channel_name.size(),
            user_data) != 0 && transceiver) {
      transceiver->RequestKeyFrame();
    }
    encoded_delivered = true;
    if (!codec) {
      const bool missed_frames = stream_context->next_codec_attempt_ms != 0;
      codec = self->CreateVideoCodec(stream_context);
      if (!codec) return true;
      if (missed_frames) transceiver->RequestKeyFrame();
    }
    if (reservation->previously_pending >= kMaxPendingDecodeOutputs &&
        reservation->backlog->pending > kMaxPendingDecodeOutputs) {
      codec->RecoverAtKeyFrame();
    }
    std::function<void(const DecodedFrame*)> on_decoded =
        [on_receive_video, remote_user_id = std::move(remote_user_id), channel_name,
         user_data, weak_context = std::weak_ptr<StreamContext>(stream_context),
         weak_self,
         reservation](const DecodedFrame* decoded_frame) {
          auto stream_context = weak_context.lock();
          if (!decoded_frame || !stream_context) return;
          if (auto self = weak_self.lock()) {
            if (self->frames_decoded_total_.fetch_add(1, std::memory_order_acq_rel) == 0)
              self->first_decoded_time_us_.store(self->clock_->CurrentTimeUs(),
                                                 std::memory_order_release);
            if (!self->first_frame_decoded_logged_.exchange(
                    true, std::memory_order_acq_rel)) {
              LOG_INFO(
                  "First frame decoded: remote={} codec={} resolution={}x{} "
                  "since_ready_ms={}",
                  self->remote_user_id_,
                  VideoCodecTypeName(self->video_codec_type_),
                  decoded_frame->DecodedWidth(), decoded_frame->DecodedHeight(),
                  self->MediaReadyElapsedMs());
            }
          }
          // Asynchronous decoders deliver here on their own thread, so keep
          // the reset atomic rather than tied to the Decode call.
          stream_context->decode_inputs_without_output.store(0, std::memory_order_relaxed);
          if (!on_receive_video) {
            return;
          }

          MiniRtcVideoFrame minirtc_video_frame{};
          minirtc_video_frame.data = (const char*)decoded_frame->Buffer();
          minirtc_video_frame.width = decoded_frame->DecodedWidth();
          minirtc_video_frame.height = decoded_frame->DecodedHeight();
          minirtc_video_frame.size = decoded_frame->Size();
          minirtc_video_frame.captured_timestamp = decoded_frame->CapturedTimestamp();
          minirtc_video_frame.received_timestamp = decoded_frame->ReceivedTimestamp();
          minirtc_video_frame.decode_start_timestamp = decoded_frame->DecodeStartTimestamp();
          minirtc_video_frame.decoded_timestamp = decoded_frame->DecodedTimestamp();
          minirtc_video_frame.native_frame = decoded_frame->NativeFrame();
          on_receive_video(&minirtc_video_frame, remote_user_id.data(),
                           remote_user_id.size(), channel_name.data(),
                           channel_name.size(), user_data);
          // First-frame timing instrumentation (audio line): one INFO line per
          // stream. capture-to-decode-complete uses the sender's clock
          // corrected capture timestamp when available, so on LAN it
          // approximates glass-to-decoder latency.
          if (!stream_context->first_video_frame_logged.exchange(
                  true, std::memory_order_relaxed)) {
            const int64_t now_us =
                stream_context->controller_clock
                    ? stream_context->controller_clock->CurrentTimeUs()
                    : 0;
            const int64_t capture_to_decode_us =
                (decoded_frame->CapturedTimestamp() && now_us &&
                 now_us >= (int64_t)decoded_frame->CapturedTimestamp())
                    ? now_us - (int64_t)decoded_frame->CapturedTimestamp()
                    : -1;
            LOG_INFO(
                "First video frame on stream [{}]: decode_complete "
                "capture_to_decode={}us size={}x{}",
                channel_name, capture_to_decode_us,
                decoded_frame->DecodedWidth(), decoded_frame->DecodedHeight());
          }
        };
    auto& inputs = stream_context->decode_inputs_without_output;
    inputs.fetch_add(1, std::memory_order_relaxed);
    int num_frame_returned;
    if (inline_only) {
      // Probe and submit in one pass. A declined frame has not been consumed
      // and cannot have created or drained a session on the RTP thread.
      const auto result = codec->TryDecodeInline(*received_frame, on_decoded);
      if (!result) {
        int count = inputs.load(std::memory_order_relaxed);
        while (count > 0 && !inputs.compare_exchange_weak(
                   count, count - 1, std::memory_order_relaxed)) {}
        return false;
      }
      num_frame_returned = *result;
    } else {
      num_frame_returned = codec->Decode(std::move(received_frame), std::move(on_decoded));
    }
    if (num_frame_returned < 0 && transceiver) {
      LOG_WARN("Decoder failed for stream [{}], requesting key frame",
               channel_name);
      transceiver->RequestKeyFrame();
    }
    // A decoder fed only delta access units parses them, emits nothing, and
    // reports success, so no existing recovery path fires. Without this check
    // the stream stays blank until the sender's next scheduled keyframe, which
    // is up to a full GOP away. Ask for a synchronization point as soon as the
    // run of unanswered input is long enough to have produced a frame.
    if (stream_context && transceiver) {
      const int inputs_without_output =
          stream_context->decode_inputs_without_output.load(
              std::memory_order_relaxed);
      if (inputs_without_output >= kInputsWithoutDecodedOutput) {
        const int64_t now_ms = self->clock_->CurrentTimeMs();
        auto& last = stream_context->last_decode_stall_request_ms;
        int64_t previous = last.load(std::memory_order_relaxed);
        if (now_ms - previous >= kDecodeStallRequestIntervalMs &&
            last.compare_exchange_strong(previous, now_ms, std::memory_order_relaxed)) {
          stream_context->decode_inputs_without_output.store(
              0, std::memory_order_relaxed);
          LOG_WARN("Decoder delivered no frame for {} inputs on stream [{}]; "
                   "requesting a key frame",
                   inputs_without_output, channel_name);
          transceiver->RequestKeyFrame();
        }
      }
    }
    return true;
  };

  // Do not overtake an older fallback on this stream, even once it has
  // left the task queue. Other streams and accepted asynchronous submissions
  // are independent of that queue.
  if (inline_decode_enabled_ && backlog->on_worker.load(std::memory_order_acquire) == 0 &&
      submit(this, true)) return;
  backlog->on_worker.fetch_add(1, std::memory_order_release);
  task_queue_decode_->PostTask([weak_self, backlog, task = std::move(submit)]() mutable {
    // WorkerThread retains its last callable while idle. Move out all frame
    // state so even a dropped decode releases its reservation on this exit.
    auto submit = std::move(task);
    if (auto self = weak_self.lock()) submit(self.get(), false);
    backlog->on_worker.fetch_sub(1, std::memory_order_release);
  });
}

void IceTransportController::OnReceiveCompleteAudio(
    const char* data, size_t size, const std::string& channel_name,
    AudioPlayoutKind kind) {
  std::shared_lock lock(stream_receivers_mutex_);
  auto it = stream_receivers_.find(channel_name);
  if (it == stream_receivers_.end() || !it->second) {
    LOG_ERROR("Failed to find stream receiver [{}]", channel_name);
    return;
  }
  auto& context = it->second;
  if (!CheckStreamContext(channel_name, context, StreamType::kAudio)) {
    return;
  } else {
    auto decoder = std::static_pointer_cast<AudioDecoder>(context->codec);
    const auto forward = [this, channel_name](uint8_t* pcm, int pcm_size) {
      if (on_receive_audio_) {
        on_receive_audio_((const char*)pcm, pcm_size, remote_user_id_.data(),
                          remote_user_id_.size(), channel_name.data(),
                          channel_name.size(), user_data_);
      }
    };
    // The receive jitter buffer emits frames with an explicit playout kind:
    //   kNormal/kReordered - decode the payload as-is
    //   kPlc               - no payload; conceal exactly one grid position
    // Concealment is PLC-only: the production sender is OPUS_APPLICATION_VOIP
    // with 10 ms frames, which produces super-wideband CELT-dominant packets
    // that overwhelmingly carry no LBRR redundancy (opus_packet_has_lbrr is
    // false for the large majority even when INBAND_FEC is forced on), so
    // in-band FEC is not a usable recovery path for this content.
    if (kind == AudioPlayoutKind::kPlc) {
      // 10 ms frames at 48 kHz; the grid matches the sender's fixed frame
      // duration. The decoder's own PLC state determines the output.
      decoder->DecodeLoss(480, forward);
      return;
    }
    decoder->DecodeNormal(reinterpret_cast<const uint8_t*>(data), size,
                          forward);
  }
}

void IceTransportController::OnReceiveCompleteData(
    const char* data, size_t size, const std::string& channel_name) {
  if (on_receive_data_) {
    on_receive_data_(data, size, remote_user_id_.data(), remote_user_id_.size(),
                     channel_name.data(), channel_name.size(), user_data_);
  }
}

// std::string toHex(const std::vector<uint8_t>& vec) {
//   std::ostringstream oss;
//   for (uint8_t b : vec) {
//     oss << std::hex << std::uppercase << std::setw(2) << std::setfill('0')
//         << static_cast<int>(b);
//   }
//   return oss.str();
// }

int IceTransportController::OnDtlsHandshakeDone(void* user_ptr) {
  if (!enable_srtp_ || dtls_ready_.load()) return 0;
  if (!ice_agent_ ||
      !ice_agent_->ExportSrtpKeys(local_key_, local_salt_, remote_key_,
                                  remote_salt_, offer_peer_)) {
    LOG_ERROR("Failed to export SRTP keys");
    return MiniRtcDirectSrtpKeyExportFailed;
  }
  if (!InstallSrtpSessions()) {
    LOG_ERROR("Failed to initialize SRTP sessions");
    return MiniRtcDirectSrtpInstallFailed;
  }
  dtls_ready_.store(true);
  UpdateMediaTransportState();
  return 0;
}

bool IceTransportController::InstallSrtpSessions() {
  if (local_key_.size() != 16 || local_salt_.size() != 12 ||
      remote_key_.size() != 16 || remote_salt_.size() != 12) {
    return false;
  }

  // Build all directions before publishing readiness to the sender threads.
  decltype(ssrc_to_srtp_sender_) senders;
  decltype(ssrc_to_srtp_receiver_) receivers;
  SrtpEngine::Params sender_params;
  std::memcpy(sender_params.key, local_key_.data(), 16);
  std::memcpy(sender_params.salt, local_salt_.data(), 12);
  SrtpEngine::Params receiver_params;
  std::memcpy(receiver_params.key, remote_key_.data(), 16);
  std::memcpy(receiver_params.salt, remote_salt_.data(), 12);

  auto add_sender = [&](uint32_t ssrc) {
    if (ssrc == 0 || senders.count(ssrc)) return true;
    sender_params.ssrc = ssrc;
    auto session = SrtpEngine::CreateSenderPtr(sender_params);
    if (!session || !session->valid()) return false;
    senders.emplace(ssrc, std::move(session));
    return true;
  };
  auto add_receiver = [&](uint32_t ssrc) {
    if (ssrc == 0 || receivers.count(ssrc)) return true;
    receiver_params.ssrc = ssrc;
    auto session = SrtpEngine::CreateReceiverPtr(receiver_params);
    if (!session || !session->valid()) return false;
    receivers.emplace(ssrc, std::move(session));
    return true;
  };

  {
    std::shared_lock lock(stream_senders_mutex_);
    for (const auto& [_, context] : stream_senders_) {
      if (!context || (context->type != StreamType::kVideo &&
                       !audio_data_srtp_enabled_)) continue;
      const uint32_t ssrc = context->ssrc.value_or(0);
      if (!add_sender(ssrc)) return false;
      if (context->type == StreamType::kVideo && video_rtx_enabled_ &&
          !add_sender(context->rtx_ssrc.value_or(0))) {
        return false;
      }
      // KCP ACKs return with the original data stream's SSRC, but are
      // authenticated using the remote peer's sending key.
      if (context->type == StreamType::kData && context->reliable &&
          !add_receiver(ssrc)) {
        return false;
      }
    }
  }
  {
    std::shared_lock lock(stream_receivers_mutex_);
    for (const auto& [_, context] : stream_receivers_) {
      if (!context || (context->type != StreamType::kVideo &&
                       !audio_data_srtp_enabled_)) continue;
      const uint32_t ssrc = context->ssrc.value_or(0);
      if (!add_receiver(ssrc)) return false;
      if (context->type == StreamType::kVideo &&
          !add_receiver(context->rtx_ssrc.value_or(0))) {
        return false;
      }
      // Reliable receivers send RTP-wrapped ACKs on the incoming SSRC.
      if (context->type == StreamType::kData && context->reliable &&
          !add_sender(ssrc)) {
        return false;
      }
    }
  }

  ssrc_to_srtp_sender_.swap(senders);
  ssrc_to_srtp_receiver_.swap(receivers);
  return true;
}

int IceTransportController::UpdateVideoBitrateLimit(int max_bitrate_bps) {
  if (!is_running_.load() || !task_queue_cc_ || max_bitrate_bps < 0 ||
      max_bitrate_bps > kMaxCustomBitrateBps) return -1;
  const int effective_bitrate_bps = ClampRequestedBitrateLimit(max_bitrate_bps);
  std::weak_ptr<IceTransportController> weak = shared_from_this();
  return task_queue_cc_->PostTask([weak, effective_bitrate_bps] {
    auto self = weak.lock();
    if (!self || !self->is_running_.load()) return;
    if (self->video_bitrate_limit_bps_ == effective_bitrate_bps) return;
    self->video_bitrate_limit_bps_ = effective_bitrate_bps;
    if (self->controller_) {
      self->controller_->SetMaxTotalAllocatedBitrate(
          DataRate::BitsPerSec(effective_bitrate_bps));
      // The congestion-control target is otherwise clamped to the process
      // ceiling, so an application budget above that could never be reached
      // even on a perfect LAN. Let the estimate ramp toward the configured
      // budget; values at or below the ceiling keep the ceiling as the bound.
      // A zero budget means "no application cap" and keeps the ceiling too.
      self->controller_->SetMaxTargetBitrate(DataRate::BitsPerSec(
          std::max(effective_bitrate_bps, MaxNetworkBitrateCap())));
    }
    if (self->paced_sender_)
      self->paced_sender_->SetProbeBitrateLimit(effective_bitrate_bps);
    self->UpdateFecProtection();
    self->UpdateVideoBitrateAllocation();
  }) ? 0 : -1;
}

int IceTransportController::SetVideoSendPaused(bool paused) {
  std::unique_lock lock(stream_senders_mutex_);
  if (!is_running_.load() || !task_queue_pacer_ || !paced_sender_) return -1;
  if (video_send_paused_ == paused) return 0;

  std::vector<uint32_t> ssrcs;
  std::vector<std::shared_ptr<VideoChannelSend>> channels;
  for (auto& [name, context] : stream_senders_) {
    if (!context || context->type != StreamType::kVideo) continue;
    if (context->ssrc) ssrcs.push_back(*context->ssrc);
    if (context->rtx_ssrc) ssrcs.push_back(*context->rtx_ssrc);
    if (context->transceiver)
      channels.push_back(
          std::static_pointer_cast<VideoChannelSend>(context->transceiver));
  }
  // Serialize purge/resume with packet delivery, without waiting on a pacer
  // callback that may itself need stream_senders_mutex_. Posting under this
  // lock also preserves the order of concurrent pause/resume calls.
  if (!task_queue_pacer_->PostTask(
          [pacer = paced_sender_, paused, pause_time = webrtc_clock_->CurrentTime(),
           ssrcs = std::move(ssrcs),
           channels = std::move(channels)] {
            pacer->SetVideoSendPaused(paused, ssrcs, pause_time);
            if (paused)
              for (auto& channel : channels) channel->ResetSendState();
          })) return -1;

  video_send_paused_ = paused;
  video_frame_cadences_.clear();
  for (auto& [name, context] : stream_senders_) {
    if (!context || context->type != StreamType::kVideo) continue;
    // Invalidate queued raw frames and late asynchronous encoder callbacks,
    // even if they finish after a quick pause/resume cycle.
    ++context->video_settings_generation;
    context->video_rate_control.Reset();
    context->video_send_diagnostics.EndAdmissionRun();
    if (!paused) {
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      FullIntraRequest(name);
    }
  }
  return 0;
}

int IceTransportController::SetAudioSendPaused(bool paused) {
  std::unique_lock lock(stream_senders_mutex_);
  if (!is_running_.load()) return -1;
  if (audio_send_paused_ == paused) return 0;
  for (auto& [name, context] : stream_senders_)
    if (context && context->type == StreamType::kAudio && context->transceiver)
      context->transceiver->SetSendPaused(paused);
  audio_send_paused_ = paused;
  return 0;
}

int IceTransportController::UpdateVideoResolution(int width, int height) {
  if (!is_running_.load() ||
      !((width == 0 && height == 0) ||
        (width >= 2 && height >= 2 && width <= 16384 && height <= 16384)))
    return -1;
  std::unique_lock lock(stream_senders_mutex_);
  const bool changed = video_resolution_width_ != width ||
                       video_resolution_height_ != height;
  video_resolution_width_ = width;
  video_resolution_height_ = height;
  for (auto& [name, context] : stream_senders_) {
    if (!context || context->type != StreamType::kVideo) continue;
    // Discard pending output at the old dimensions. The next admitted frame
    // resets adaptation with the new bound and produces a fresh keyframe.
    if (changed) {
      ++context->video_settings_generation;
      context->video_rate_control.Reset();
      context->source_width = context->source_height = 0;
      context->target_width.reset();
      context->target_height.reset();
      context->mapped_target_width.reset();
      context->mapped_target_height.reset();
    }
    // Also refresh unchanged dimensions when a paused subscription resumes.
    FullIntraRequest(name);
  }
  return 0;
}

int IceTransportController::UpdateVideoSettings(
    MiniRtcVideoQuality quality, int frame_rate,
    MiniRtcVideoDegradationPreference preference) {
  if (!is_running_.load() || !task_queue_encode_) return -1;
  {
    std::shared_lock lock(stream_senders_mutex_);
    // Bandwidth/audio-only subscriptions do not need an encode-queue round
    // trip. Compare actual encoder settings, since legacy settings messages
    // can change them independently of the last preview subscription.
    if (video_quality_ == quality && media_config_.max_frame_rate == frame_rate &&
        media_config_.video_degradation_preference == preference)
      return 0;
  }
  auto completion = std::make_shared<std::promise<int>>();
  auto result = completion->get_future();
  std::weak_ptr<IceTransportController> weak = shared_from_this();
  task_queue_encode_->PostTask([weak, quality, frame_rate, preference,
                                completion] {
    auto self = weak.lock();
    if (!self || !self->is_running_.load()) {
      completion->set_value(-1);
      return;
    }
    // Neither constructing nor destroying a hardware encoder may hold the
    // adaptation lock. VideoToolbox calls can wait for output callbacks which
    // acquire that lock, and a slow codec must not stall control/audio/capture.
    struct PreparedEncoder {
      std::string name;
      std::shared_ptr<StreamContext> context;
      std::shared_ptr<MediaCodec> previous;
      MediaCodecConfig config;
      std::shared_ptr<MediaCodec> codec;
      int width = 0;
      int height = 0;
      bool speed_priority = false;
    };
    std::vector<PreparedEncoder> encoders;
    std::vector<std::shared_ptr<MediaCodec>> retired_encoders;
    std::unique_lock lock(self->stream_senders_mutex_);
    if (self->video_quality_ == quality &&
        self->media_config_.max_frame_rate == frame_rate &&
        self->media_config_.video_degradation_preference == preference) {
      completion->set_value(0);
      return;
    }
    const auto& current_config = self->media_config_;
    ResolutionAdapter adapter(quality, frame_rate, current_config.video_content_type,
                              preference);
    const int64_t transport_bitrate =
        self->video_transport_bitrate_bps_.load(std::memory_order_relaxed);
    const int fallback_bitrate =
        transport_bitrate > MINIRTC_INIT_BITRATE
            ? static_cast<int>(std::min<int64_t>(
                  transport_bitrate, std::numeric_limits<int>::max()))
            : MINIRTC_INIT_BITRATE;
    const bool use_viewport = self->IsLocalScreen() ||
        (preference == MiniRtcVideoDegradationPreference::MaintainResolution &&
         (quality == MiniRtcVideoQualityHigh || self->video_resolution_width_ > 0));
    for (auto& [name, context] : self->stream_senders_) {
      if (!context || context->type != StreamType::kVideo) continue;
      auto config = current_config;
      config.limit_desktop_hevc_bursts = LimitDesktopHevcBursts(
          self->network_path_.load(std::memory_order_acquire), config.video_content_type);
#if defined(MINIRTC_DESKTOP_HEVC)
      config.hdr_main10 = context->hdr_main10;
#endif
      config.max_frame_rate = frame_rate;
      config.video_degradation_preference = preference;
      config.init_bitrate = context->applied_target_bitrate.value_or(
          context->desired_target_bitrate.value_or(fallback_bitrate));
      if (context->source_width > 0 && context->source_height > 0) {
        if (use_viewport) {
          config.init_width = context->source_width;
          config.init_height = context->source_height;
        } else {
          adapter.GetResolution(config.init_bitrate, context->source_width,
                                context->source_height, &config.init_width,
                                &config.init_height);
        }
      } else {
        config.init_width = context->target_width.value_or(config.init_width);
        config.init_height = context->target_height.value_or(config.init_height);
      }
      encoders.push_back({name, context, context->codec, config});
    }
    lock.unlock();
    for (auto& prepared : encoders) {
      // Apply settings and invalidate queued frames for every display, but
      // only recreate an encoder if this display has already needed one.
      if (!prepared.previous) continue;
      prepared.codec = VideoEncoderFactory::CreateInitializedVideoEncoder(
          self->clock_, prepared.config, self->video_codec_hardware_,
          self->video_codec_type_);
      if (!prepared.codec) {
        LOG_ERROR("Live video settings: encoder creation failed for [{}]",
                  prepared.name);
        completion->set_value(-1);
        return;
      }
      prepared.speed_priority =
          preference == MiniRtcVideoDegradationPreference::MaintainFrameRate &&
          prepared.codec->SupportsDynamicEncodingSpeedPriority() &&
          prepared.codec->SetPrioritizeEncodingSpeedOverQuality(true) == 0;
      // NVENC and OpenH264 may only report dimensions after their first output.
      // Publish the size accepted by Init so the next frame uses the new settings.
      if (prepared.codec->GetResolution(&prepared.width, &prepared.height) != 0 ||
          prepared.width <= 0 || prepared.height <= 0) {
        prepared.width = prepared.config.init_width;
        prepared.height = prepared.config.init_height;
      }
    }
    lock.lock();
    if (!self->is_running_.load()) {
      completion->set_value(-1);
      return;
    }
    for (const auto& prepared : encoders) {
      const auto it = self->stream_senders_.find(prepared.name);
      if (it == self->stream_senders_.end() || it->second != prepared.context ||
          it->second->codec != prepared.previous) {
        completion->set_value(-1);
        return;
      }
    }
    self->media_config_.max_frame_rate = frame_rate;
    self->pacing_max_frame_rate_.store(frame_rate, std::memory_order_relaxed);
    self->media_config_.video_degradation_preference = preference;
    self->video_quality_ = quality;
    self->resolution_adapter_->SetPreferences(quality, frame_rate, preference);
    self->video_frame_cadences_.clear();
    for (auto& prepared : encoders) {
      const auto& name = prepared.name;
      auto& context = prepared.context;
      if (prepared.previous) {
        retired_encoders.push_back(std::move(context->codec));
        context->codec = std::move(prepared.codec);
      }
      ++context->video_settings_generation;
      context->video_rate_control.Reset();
      if (prepared.previous) {
        const int64_t now_ms = self->clock_->CurrentTimeMs();
        context->applied_target_bitrate = prepared.config.init_bitrate;
        context->last_bitrate_write_ms = now_ms;
        context->video_rate_control.OnEncoderRateApplied(
            prepared.config.init_bitrate, frame_rate, now_ms);
      }
      // D6a: a renegotiated frame rate is a fresh ladder ceiling. Reset the
      // per-stream cap to the new configured rate and clear the transition
      // bookkeeping so the ladder re-evaluates cleanly from the top.
      context->current_fps_cap = frame_rate;
      context->fps_cap_last_transition_ms = 0;
      context->fps_cap_healthy_since_ms = 0;
      context->fps_cap_stepup_ineligible_until_ms = 0;
      context->encoding_speed_priority_enabled =
          prepared.speed_priority;
      context->encoding_speed_priority_update_generation.reset();
      context->encoding_speed_priority_update_failed = false;
      if (prepared.width > 0 && prepared.height > 0) {
        context->target_width = prepared.width;
        context->target_height = prepared.height;
      } else if (use_viewport) {
        context->target_width.reset();
        context->target_height.reset();
      }
      context->initial_resolution_recovery = true;
      context->native_resolution_probe_attempted = false;
      context->source_resolution_initialized_ms = self->clock_->CurrentTimeMs();
      context->last_resolution_change_ms = self->clock_->CurrentTimeMs();
      context->keyframe_resolution_recovery.reset();
      // A new encoder instance and frame-rate target re-open the throughput
      // question: sizes the previous configuration could not sustain may now
      // be feasible (or the reverse). The re-probe backoff ladder resets with
      // the ceiling.
      context->encoder_throughput_ceiling.Clear();
      context->keyframe_limited_upgrade = false;
      context->keyframe_failed_pixels = 0;
      context->keyframe_failed_bytes = 0;
      context->keyframe_failure_ms = 0;
      context->keyframe_same_resolution_retry = false;
      context->startup_keyframe_pending = false;
      context->mapped_target_width.reset();
      context->mapped_target_height.reset();
      context->ResetPendingBandwidthMapping();
      context->ResetResolutionUpgradeProbe();
      context->ResetEncodedFrameRateTracking();
      context->ResetEncoderQualityTracking();
      context->ResetEncodeQueueDelayTracking();
      context->post_upgrade_protection_until_ms = 0;
      context->awaiting_budget_keyframe = false;
      context->keyframe_budget_retry_count = 0;
      context->discarded_keyframe_capture_us = 0;
      context->keyframe_size_budget_bytes = 0;
      context->regular_keyframe_size_budget_bytes = 0;
      context->resolution_upgrade_network_blocked = false;
      self->FullIntraRequest(name);
    }
    lock.unlock();
    {
      std::shared_lock recv_lock(self->stream_receivers_mutex_);
      for (auto& [_, context] : self->stream_receivers_) {
        if (context && context->type == StreamType::kVideo &&
            context->transceiver) {
          context->transceiver->SetMaxFrameRate(frame_rate);
        }
      }
    }
    encoders.clear();
    retired_encoders.clear();
    LOG_INFO("Live video settings: quality={}, fps={}, preference={}",
             static_cast<int>(quality), frame_rate,
             static_cast<int>(preference));
    completion->set_value(0);
  });
  // PostTask may reject during shutdown. Drop our promise reference so a
  // discarded task yields broken_promise rather than waiting forever.
  completion.reset();
  try {
    return result.get();
  } catch (const std::future_error&) {
    return -1;
  }
}

void IceTransportController::PopulateVideoCodecStats(
    MiniRtcNetTrafficStats& stats) {
  // Copy ownership before asking a backend for its name. Some backends query
  // their worker thread, so never hold a stream lock while doing that work.
  std::vector<std::shared_ptr<MediaCodec>> encoders, decoders;
  uint64_t capture_input_frames = 0;
  uint64_t rate_dropped_frames = 0;
  uint64_t cwnd_dropped_frames = 0;
  uint64_t pacer_rejected_frames = 0;
  uint64_t encode_queue_dropped_frames = 0;
  uint64_t encode_queue_dropped_pending_tasks = 0;
  uint64_t encode_queue_dropped_in_flight = 0;
  {
    std::shared_lock lock(stream_senders_mutex_);
    for (const auto& [_, context] : stream_senders_) {
      if (!context || context->type != StreamType::kVideo) continue;
      if (context->codec) encoders.push_back(context->codec);
      capture_input_frames +=
          context->capture_input_frame_total.load(std::memory_order_relaxed);
      pacer_rejected_frames +=
          context->pacer_rejected_frame_total.load(std::memory_order_relaxed);
      encode_queue_dropped_frames +=
          context->encode_queue_dropped_frame_total.load(
              std::memory_order_relaxed);
      encode_queue_dropped_pending_tasks +=
          context->encode_queue_dropped_pending_tasks_total.load(
              std::memory_order_relaxed);
      encode_queue_dropped_in_flight +=
          context->encode_queue_dropped_in_flight_total.load(
              std::memory_order_relaxed);
      // The rate-control counters are plain counters mutated under the
      // stream-senders lock; the shared lock publishes them with the same
      // ordering the admission and encoder-output paths already rely on.
      rate_dropped_frames += context->video_rate_control.rate_dropped_frames();
      cwnd_dropped_frames += context->video_rate_control.cwnd_dropped_frames();
    }
  }
  stats.video_capture_input_frames = capture_input_frames;
  stats.video_rate_dropped_frames = rate_dropped_frames;
  stats.video_cwnd_dropped_frames = cwnd_dropped_frames;
  stats.video_pacer_rejected_frames = pacer_rejected_frames;
  stats.video_encode_queue_dropped_frames = encode_queue_dropped_frames;
  stats.video_encode_queue_dropped_pending_tasks =
      encode_queue_dropped_pending_tasks;
  stats.video_encode_queue_dropped_in_flight = encode_queue_dropped_in_flight;
  {
    std::shared_lock lock(stream_receivers_mutex_);
    int target_delay_ms = -1;
    int audio_target_delay_ms = -1;
    int received_fps = -1;
    for (const auto& [_, context] : stream_receivers_) {
      if (context && context->type == StreamType::kVideo && context->codec)
        decoders.push_back(context->codec);
      // The playout target delay is a per-receive-channel diagnostic. With a
      // single video receive stream (the normal case) there is exactly one
      // value; with several, the maximum is the conservative report because it
      // is the worst added latency any stream currently suffers. -1 (disabled
      // or no receiver) never overrides a real measurement.
      if (context && context->type == StreamType::kVideo &&
          context->transceiver) {
        const int fps = context->transceiver->ReceivedVideoFps();
        if (fps >= 0) received_fps = std::max(0, received_fps) + fps;
        const int channel_delay = context->transceiver->VideoPlayoutTargetDelayMs();
        if (channel_delay >= 0)
          target_delay_ms = target_delay_ms < 0
                                ? channel_delay
                                : std::max(target_delay_ms, channel_delay);
      }
      // The audio jitter buffer target delay is read the same way. It adapts
      // within its 30-60 ms ceiling, so the max across streams is again the
      // conservative report.
      if (context && context->type == StreamType::kAudio &&
          context->transceiver) {
        const int audio_delay = context->transceiver->AudioPlayoutTargetDelayMs();
        if (audio_delay >= 0)
          audio_target_delay_ms = audio_target_delay_ms < 0
                                      ? audio_delay
                                      : std::max(audio_target_delay_ms, audio_delay);
      }
    }
    stats.video_received_fps = received_fps;
    stats.video_target_delay_ms = target_delay_ms;
    stats.audio_target_delay_ms = audio_target_delay_ms;
  }
  const auto names = [](const auto& codecs, bool encoding) {
    std::set<std::string> unique;
    for (const auto& codec : codecs) {
      auto name = encoding ? codec->GetEncoderName() : codec->GetDecoderName();
      if (!name.empty()) unique.insert(std::move(name));
    }
    std::string result;
    for (const auto& name : unique) {
      if (!result.empty()) result += " / ";
      result += name;
    }
    return result;
  };
  std::snprintf(stats.video_encoder, sizeof(stats.video_encoder), "%s",
                names(encoders, true).c_str());
  std::snprintf(stats.video_decoder, sizeof(stats.video_decoder), "%s",
                names(decoders, false).c_str());
}

// Each media queue serializes creation for its direction. Negotiated displays
// can receive control traffic without ever needing a local video codec.
std::shared_ptr<MediaCodec> IceTransportController::CreateVideoCodec(
    const std::shared_ptr<StreamContext>& context, int encode_width, int encode_height) {
  if (!video_codec_configured_ ||
      clock_->CurrentTimeMs() < context->next_codec_attempt_ms) {
    return nullptr;
  }

  const bool sending = context->direction == StreamDirection::kSend;
  std::shared_ptr<MediaCodec> codec;
  bool speed_priority = false;
  int initial_bitrate = 0;
  if (sending) {
    MediaCodecConfig config;
    {
      std::shared_lock lock(stream_senders_mutex_);
      config = media_config_;
#if defined(MINIRTC_DESKTOP_HEVC)
      config.hdr_main10 = context->hdr_main10;
#endif
      config.max_bitrate = EffectiveEncoderBitrateCap(
          video_bitrate_limit_bps_.load(std::memory_order_relaxed));
      if (context->desired_target_bitrate.value_or(0) > 0) {
        config.init_bitrate = *context->desired_target_bitrate;
        config.average_bitrate = config.init_bitrate;
      }
    }
    config.limit_desktop_hevc_bursts = LimitDesktopHevcBursts(
        network_path_.load(std::memory_order_acquire), config.video_content_type);
    initial_bitrate = config.init_bitrate;
    if (encode_width > 0 && encode_height > 0) {
      config.init_width = encode_width;
      config.init_height = encode_height;
    }
    codec = VideoEncoderFactory::CreateInitializedVideoEncoder(
        clock_, config, video_codec_hardware_, video_codec_type_);
    speed_priority =
        codec && config.video_degradation_preference ==
                     MiniRtcVideoDegradationPreference::MaintainFrameRate &&
        codec->SupportsDynamicEncodingSpeedPriority() &&
        codec->SetPrioritizeEncodingSpeedOverQuality(true) == 0;
  } else {
    codec = VideoDecoderFactory::CreateInitializedVideoDecoder(
        clock_, video_codec_hardware_, video_codec_type_, native_video_output_);
  }
  if (!codec) {
    context->next_codec_attempt_ms =
        clock_->CurrentTimeMs() + kVideoCodecRetryIntervalMs;
    LOG_ERROR("Failed to initialize video {} for [{}]",
              sending ? "encoder" : "decoder", context->name);
    return nullptr;
  }
  LOG_INFO("Use video {} [{}] for [{}]", sending ? "encoder" : "decoder",
           sending ? codec->GetEncoderName() : codec->GetDecoderName(),
           context->name);
  std::unique_lock lock(sending ? stream_senders_mutex_
                                : stream_receivers_mutex_);
  if (!is_running_.load()) return nullptr;
  context->codec = codec;
  context->encoding_speed_priority_enabled = speed_priority;
  if (sending) {
    const int64_t now_ms = clock_->CurrentTimeMs();
    context->applied_target_bitrate = initial_bitrate;
    context->last_bitrate_write_ms = now_ms;
    context->video_rate_control.OnEncoderRateApplied(
        initial_bitrate, media_config_.max_frame_rate, now_ms);
  }
  // D6a: a freshly created encoder must honor the stream's current effective
  // cap, not the configured ceiling it was initialized with — the cap may
  // already have been stepped down before this encoder existed. Best-effort
  // hint; encoders without a dynamic rate target simply ignore it.
  if (sending && fps_cap_ladder_enabled_) {
    codec->SetTargetFrameRate(EffectiveFrameRateCap(context));
  }
  return codec;
}

int IceTransportController::ConfigureStreamCodecs(
    bool hardware_acceleration, VideoCodecType codec_type) {
  video_codec_type_ = codec_type;
  video_codec_hardware_ = hardware_acceleration;
  video_codec_configured_ = true;
  bool audio_sender_init_first_time = true;
  bool audio_receiver_init_first_time = true;

  {
    std::unique_lock lock(stream_senders_mutex_);
    for (auto& [channel_name, context] : stream_senders_) {
      if (!context) {
        LOG_ERROR("Failed to find stream sender [{}]", channel_name);
        return -1;
      }

      if (context->type != StreamType::kAudio || context->codec) continue;
      auto encoder = std::make_shared<AudioEncoder>(
          48000, media_config_.audio_channels, 480);
      if (encoder->Init(media_config_) != 0) {
        LOG_ERROR("Audio encoder [{}] init failed", channel_name);
        return -1;
      }
      context->codec = std::move(encoder);
      if (audio_sender_init_first_time) {
        LOG_INFO("Use audio encoder [{}]", context->codec->GetEncoderName());
        audio_sender_init_first_time = false;
      }
    }
  }

  {
    std::unique_lock lock(stream_receivers_mutex_);
    for (auto& [channel_name, context] : stream_receivers_) {
      if (!context) {
        LOG_ERROR("Failed to find stream receiver [{}]", channel_name);
        return -1;
      }
      if (context->type != StreamType::kAudio || context->codec) continue;
      auto decoder = std::make_shared<AudioDecoder>(
          48000, media_config_.audio_channels, 480);
      if (decoder->Init() != 0) {
        LOG_ERROR("Audio decoder [{}] init failed", channel_name);
        return -1;
      }
      context->codec = std::move(decoder);
      if (audio_receiver_init_first_time) {
        LOG_INFO("Create audio decoder [{}] finish",
                 context->codec->GetDecoderName());
        audio_receiver_init_first_time = false;
      }
    }
  }

  return 0;
}

int IceTransportController::CreateCodecs(rtp::PAYLOAD_TYPE video_pt,
                                         bool hardware_acceleration) {
  if (video_codec_configured_ && audio_codec_inited_) {
    return 0;
  }

  hardware_acceleration_ = hardware_acceleration;

  int ret = -1;

  if (rtp::PAYLOAD_TYPE::AV1 == video_pt) {
#if defined(__APPLE__) || defined(__ANDROID__) || defined(__OHOS__)
    ret = ConfigureStreamCodecs(hardware_acceleration_, VideoCodecType::AV1);
#else
    if (hardware_acceleration_) {
      hardware_acceleration_ = false;
      LOG_WARN("Only support software codec for AV1");
    }
    ret = ConfigureStreamCodecs(false, VideoCodecType::AV1);
#endif
  } else if (video_pt == rtp::H265) {
    ret = ConfigureStreamCodecs(hardware_acceleration_, VideoCodecType::H265);
  } else if (rtp::PAYLOAD_TYPE::H264 == video_pt) {
#if defined(_WIN32) || defined(__APPLE__) || defined(__ANDROID__) || defined(__OHOS__)
    ret = ConfigureStreamCodecs(hardware_acceleration_, VideoCodecType::H264);
#elif USE_CUDA && !defined(__aarch64__) && !defined(__arm__)
    // Each factory probes and initializes its own direction independently.
    ret = ConfigureStreamCodecs(hardware_acceleration_, VideoCodecType::H264);
#else
    ret = ConfigureStreamCodecs(false, VideoCodecType::H264);
#endif
  }

  if (ret == 0) {
    audio_codec_inited_ = true;
  }

  return ret;
}

void IceTransportController::OnSenderReport(const SenderReport& sender_report) {
  std::shared_lock lock(stream_receivers_mutex_);
  auto name_it = ssrc_to_name_.find(sender_report.SenderSsrc());
  if (name_it == ssrc_to_name_.end()) {
    LOG_WARN("Ignoring sender report for unknown SSRC {}",
             sender_report.SenderSsrc());
    return;
  }
  auto receiver_it = stream_receivers_.find(name_it->second);
  if (receiver_it != stream_receivers_.end() && receiver_it->second &&
      receiver_it->second->transceiver) {
    receiver_it->second->transceiver->OnSenderReport(sender_report);
  }
}

void IceTransportController::OnTransportRtt(double rtt_ms) {
  if (!std::isfinite(rtt_ms) || rtt_ms < 0 || rtt_ms > 2000) return;
  if (ice_io_statistics_) ice_io_statistics_->RecordRtt(rtt_ms);
  const int64_t receiver_rtt_ms = std::llround(rtt_ms);
  std::shared_lock lock(stream_receivers_mutex_);
  for (const auto& [_, context] : stream_receivers_) {
    if (context && context->type == StreamType::kVideo && context->transceiver)
      context->transceiver->OnRttUpdate(receiver_rtt_ms);
  }
}

void IceTransportController::OnTransportClockOffset(int64_t offset_us,
                                                    int64_t rtt_us) {
  std::shared_lock lock(stream_receivers_mutex_);
  for (const auto& [_, context] : stream_receivers_) {
    if (context && context->type == StreamType::kVideo && context->transceiver)
      context->transceiver->OnClockOffset(offset_us, rtt_us);
  }
}

void IceTransportController::ResetTransportClockOffset() {
  std::shared_lock lock(stream_receivers_mutex_);
  for (const auto& [_, context] : stream_receivers_) {
    if (context && context->type == StreamType::kVideo && context->transceiver)
      context->transceiver->ResetClockOffset();
  }
}

void IceTransportController::OnReceiverReport(
    const std::vector<RtcpReportBlock>& report_block_datas) {
  if (report_block_datas.empty()) return;

  // The report block source SSRC identifies the local media sender whose SR
  // produced this RTT sample. Update its RTX history directly, then share the
  // lowest valid sample with video receivers because all streams use this ICE
  // path. This gives NACK a transport RTT before it has to bootstrap from RTX.
  std::optional<int64_t> transport_rtt_ms;
  {
    std::shared_lock lock(stream_senders_mutex_);
    for (const RtcpReportBlock& report_block : report_block_datas) {
      for (const auto& [_, context] : stream_senders_) {
        if (context && context->type == StreamType::kVideo &&
            context->transceiver &&
            context->ssrc.value_or(0) == report_block.SourceSsrc()) {
          // Loss/jitter evidence feeds loss-aware RTX suppression even when
          // the block carries no usable RTT sample. Jitter arrives in RTP
          // timestamp units of the media clock (90 kHz for video).
          context->transceiver->OnLossUpdate(
              report_block.FractionLost() / 255.0f,
              static_cast<int64_t>(report_block.Jitter()) / 90);
          if (report_block.HasRtt() && report_block.LastRtt() > 0 &&
              report_block.LastRtt() <= 2000) {
            context->transceiver->OnRttUpdate(report_block.LastRtt());
          }
          break;
        }
      }
      if (!report_block.HasRtt() || report_block.LastRtt() <= 0 ||
          report_block.LastRtt() > 2000) {
        continue;
      }

      transport_rtt_ms =
          transport_rtt_ms.has_value()
              ? std::min(*transport_rtt_ms, report_block.LastRtt())
              : report_block.LastRtt();
    }
  }

  if (transport_rtt_ms.has_value()) OnTransportRtt(*transport_rtt_ms);

}

void IceTransportController::OnCongestionControlFeedback(
    const webrtc::rtcp::CongestionControlFeedback& feedback) {
  task_queue_trans_fb_->PostTask([this, feedback]() mutable {
    std::optional<webrtc::TransportPacketsFeedback> feedback_msg;
    {
      std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
      feedback_msg =
          transport_feedback_adapter_.ProcessCongestionControlFeedback(
              feedback, Timestamp::Micros(clock_->CurrentTimeUs()));
    }
    if (feedback_msg.has_value() && task_queue_cc_) {
      task_queue_cc_->PostTask([this, feedback_msg]() mutable {
        if (controller_ && feedback_msg->route_id == cc_route_id_) {
          PostUpdates(
              controller_->OnTransportPacketsFeedback(feedback_msg.value()));
          UpdateCongestedState();
        }
      });
    }
  });
}

void IceTransportController::OnReceiveNack(
    uint32_t media_ssrc,
    const std::vector<uint16_t>& nack_sequence_numbers) {
  std::shared_lock lock(stream_senders_mutex_);
  if (video_send_paused_) return;
  for (auto& [channel_name, context] : stream_senders_) {
    if (context && context->type == StreamType::kVideo &&
        context->transceiver && context->ssrc.value_or(0) == media_ssrc) {
      context->transceiver->OnReceiveNack(nack_sequence_numbers);
      return;
    }
  }
  LOG_WARN("Ignoring NACK for unknown media SSRC {}", media_ssrc);
}

IceTransportController::PacketFeedbackRegistration
IceTransportController::RegisterPacketForFeedback(
    const webrtc::RtpPacketToSend& packet,
    const webrtc::PacedPacketInfo& pacing_info, size_t send_size) {
  PacketFeedbackRegistration registration;
  registration.send_time_ms = clock_->CurrentTimeMs();
  registration.send_size = send_size;
  const std::optional<int64_t> transport_seq =
      packet.transport_sequence_number();
  registration.tracked = transport_seq.has_value();
  if (!registration.tracked) {
    return registration;
  }

  rtc::SentPacket sent_packet;
  sent_packet.packet_id = static_cast<int>(*transport_seq);
  sent_packet.send_time_ms = registration.send_time_ms;
  sent_packet.info.included_in_feedback = true;
  sent_packet.info.included_in_allocation = true;
  sent_packet.info.packet_size_bytes = send_size;
  sent_packet.info.packet_type = rtc::PacketType::kData;

  {
    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    registration.fec_feedback_id = transport_feedback_adapter_.AddPacket(
        packet, pacing_info, send_size - packet.size(),
        webrtc::Timestamp::Millis(registration.send_time_ms));
    registration.sent_packet =
        transport_feedback_adapter_.ProcessSentPacket(sent_packet);
  }
  return registration;
}

void IceTransportController::RollbackPacketFeedback(
    const webrtc::RtpPacketToSend& packet,
    const PacketFeedbackRegistration& registration) {
  if (!registration.tracked) {
    return;
  }
  std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
  transport_feedback_adapter_.RemoveFecSend(registration.fec_feedback_id);
  transport_feedback_adapter_.RemovePacket(packet);
}

void IceTransportController::OnSentPacket(
    const webrtc::RtpPacketToSend& packet,
    const PacketFeedbackRegistration& registration,
    const webrtc::PacedPacketInfo& pacing_info) {
  if (registration.tracked) {
    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    transport_feedback_adapter_.CommitFecSend(registration.fec_feedback_id);
  }
  if (!registration.tracked) {
    LOG_WARN(
        "Sent packet without transport_sequence_number (ssrc={}, "
        "rtp_seq={}), falling back to untracked allocation.",
        packet.Ssrc(), packet.SequenceNumber());

    rtc::SentPacket sent_packet;
    sent_packet.packet_id = -1;
    sent_packet.send_time_ms = registration.send_time_ms;
    sent_packet.info.included_in_feedback = false;
    sent_packet.info.included_in_allocation = true;
    sent_packet.info.packet_size_bytes = registration.send_size;
    sent_packet.info.packet_type = rtc::PacketType::kData;

    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    transport_feedback_adapter_.ProcessSentPacket(sent_packet);
  }

  if (task_queue_cc_) {
    const size_t packet_size = registration.send_size;
    const webrtc::Timestamp sent_time =
        webrtc::Timestamp::Millis(registration.send_time_ms);
    const int probe_id = pacing_info.probe_cluster_id;
    const bool is_video =
        packet.packet_type() == webrtc::RtpPacketMediaType::kVideo;
    const auto sent_packet = registration.sent_packet;
    task_queue_cc_->PostTask([this, packet_size, sent_time, probe_id, is_video,
                              sent_packet] {
      if (controller_ && sent_packet && sent_packet->route_id == cc_route_id_) {
        controller_->OnSentPacket(packet_size, sent_time, probe_id, is_video,
                                  sent_packet->data_in_flight);
      }
    });
  }
}

void IceTransportController::PostUpdates(webrtc::NetworkControlUpdate update) {
  if (update.congestion_window) {
    congestion_window_size_ = *update.congestion_window;
    UpdateCongestedState();
  }

  if (update.pacer_config && task_queue_pacer_ && paced_sender_) {
    const DataRate data_rate = update.pacer_config->data_rate();
    const DataRate pad_rate = update.pacer_config->pad_rate();
    const auto burst = SelectBurstProfile(
        network_path_.load(std::memory_order_acquire),
        pacing_max_frame_rate_.load(std::memory_order_relaxed),
        update.pacer_config->low_rtt_direct);
    paced_sender_->SetPacingConfig(burst, data_rate, pad_rate);
  }

  if (!update.probe_cluster_configs.empty() && task_queue_pacer_ &&
      paced_sender_) {
    auto probe_cluster_configs = std::move(update.probe_cluster_configs);
    task_queue_pacer_->PostTask([this, probe_cluster_configs = std::move(
                                           probe_cluster_configs)]() mutable {
      paced_sender_->CreateProbeClusters(std::move(probe_cluster_configs));
    });
  }

  if (update.target_rate) {
    {
      std::unique_lock lock(stream_senders_mutex_);
      cwnd_reduce_ratio_ = update.target_rate->cwnd_reduce_ratio;
    }
    available_transport_bitrate_ = std::max<int64_t>(0, update.target_rate->target_rate.bps());
    target_bitrate_ = available_transport_bitrate_;
    video_network_estimate_ = update.target_rate->network_estimate;
  }
  UpdateFecProtection();

  // A stable estimate need not produce another target-rate notification.
  // Advance confirmation timers on regular controller ticks as well.
  if (video_network_estimate_) {
    std::unique_lock lock(stream_senders_mutex_);
    if (!stream_senders_.empty()) {
      // Resolution decisions use the same media budget as encoder updates.
      int video_count = 0;
      for (auto& [_, context] : stream_senders_) {
        if (context->last_active_time.has_value()) {
          if (clock_->CurrentTimeMs() - context->last_active_time.value() <
              100) {
            if (context->type == StreamType::kVideo) {
              video_count++;
            }
          }
        }
      }
      // Allocate bandwidth to video channels
      if (video_count > 0) {
        const auto& network_estimate = *video_network_estimate_;
        const bool maintain_frame_rate =
            media_config_.video_degradation_preference ==
            MiniRtcVideoDegradationPreference::MaintainFrameRate;
        const bool allow_spatial_downgrade =
            !IsLocalScreen() && media_config_.video_degradation_preference !=
            MiniRtcVideoDegradationPreference::MaintainResolution;
        const bool is_screen_content =
            media_config_.video_content_type ==
            MiniRtcVideoContentType::ScreenContent;
        const int64_t network_rtt_ms =
            network_estimate.round_trip_time.IsFinite()
                ? network_estimate.round_trip_time.ms()
                : std::numeric_limits<int64_t>::max();
        const bool static_content_candidate =
            VideoAdaptationPolicy::IsStaticContentCandidate(
                is_screen_content, network_estimate.in_alr,
                network_estimate.loss_rate_ratio, network_rtt_ms);
        const bool static_content_network_critical =
            VideoAdaptationPolicy::IsStaticContentNetworkCritical(
                network_estimate.loss_rate_ratio, network_rtt_ms);
        for (auto& [channel_name, context] : stream_senders_) {
          if (!context->codec || context->type != StreamType::kVideo ||
              !context->last_active_time ||
              clock_->CurrentTimeMs() - *context->last_active_time >= 100) {
            continue;
          }
          const int sub_target_bitrate = static_cast<int>(context->fec_protection.media_bitrate_bps);

          int source_width = context->source_width;
          int source_height = context->source_height;
          // A viewport change clears these dimensions until the next captured
          // frame. Do not query the codec under stream_senders_mutex_: Encode
          // can be waiting for an output callback that needs this same lock.
          if (source_width <= 0 || source_height <= 0) {
            continue;
          }

          const int64_t now_ms = clock_->CurrentTimeMs();
          context->resolution_upgrade_network_blocked =
              allow_spatial_downgrade && is_screen_content &&
              static_content_network_critical;
          const bool was_frozen = context->freeze_resolution;
          if (!context->static_content_candidate_initialized ||
              context->static_content_candidate != static_content_candidate) {
            context->static_content_candidate = static_content_candidate;
            context->static_content_candidate_initialized = true;
            context->static_content_candidate_since_ms = now_ms;
          }

          const int64_t candidate_duration_ms =
              now_ms - context->static_content_candidate_since_ms;
          if (!context->freeze_resolution && static_content_candidate &&
              candidate_duration_ms >=
                  VideoAdaptationPolicy::kStaticContentEnterHoldMs) {
            context->freeze_resolution = true;
          } else if (context->freeze_resolution &&
                     (!is_screen_content ||
                      static_content_network_critical)) {
            // Severe loss or RTT deterioration overrides the exit hold. Small
            // estimate movements use the normal hysteresis below so a static
            // desktop does not oscillate between native and mapped sizes.
            context->freeze_resolution = false;
          } else if (context->freeze_resolution &&
                     !static_content_candidate &&
                     candidate_duration_ms >=
                         VideoAdaptationPolicy::
                             kStaticContentExitHoldMs) {
            context->freeze_resolution = false;
          }

          if (!allow_spatial_downgrade) {
            int locked_width = source_width;
            int locked_height = source_height;
            // The source already contains the v2 bound. Do not impose a
            // second legacy 16:9 pixel budget on portrait or ultrawide streams.
            const bool use_viewport = IsLocalScreen() ||
                video_quality_ == MiniRtcVideoQualityHigh || video_resolution_width_ > 0;
            if (!use_viewport &&
                resolution_adapter_->GetResolution(
                    std::numeric_limits<int>::max(), source_width,
                    source_height, &locked_width, &locked_height) != 0) {
              continue;
            }
            context->mapped_target_width = locked_width;
            context->mapped_target_height = locked_height;
            context->ResetPendingBandwidthMapping();
            const bool use_native =
                static_cast<int64_t>(locked_width) * locked_height >=
                static_cast<int64_t>(source_width) * source_height;
            if (use_native) {
              if (context->target_width.has_value() ||
                  context->target_height.has_value()) {
                context->target_width.reset();
                context->target_height.reset();
                context->last_resolution_change_ms = now_ms;
                context->ResetEncodedFrameRateTracking();
                context->ResetEncoderQualityTracking();
                context->ResetEncodeQueueDelayTracking();
                context->post_upgrade_protection_until_ms = 0;
              }
            } else if (context->target_width != locked_width ||
                       context->target_height != locked_height) {
              context->target_width = locked_width;
              context->target_height = locked_height;
              context->last_resolution_change_ms = now_ms;
              context->ResetEncodedFrameRateTracking();
              context->ResetEncoderQualityTracking();
              context->ResetEncodeQueueDelayTracking();
              context->post_upgrade_protection_until_ms = 0;
            }
            continue;
          }

          int target_width = -1;
          int target_height = -1;
          if (resolution_adapter_->GetResolution(
                  sub_target_bitrate, source_width, source_height,
                  &target_width, &target_height) != 0) {
            continue;
          }
          // D6a proactive trade: when the offered bitrate cannot sustain the
          // native resolution at the current FPS cap, the ladder prefers to
          // spend temporal headroom before pixels. Step the cap down one rung
          // (paced by the step-down cooldown) and recompute the mapped size at
          // the lower coefficient — the same bandwidth then affords a larger
          // picture. Without this the proactive mapper would lock in a low
          // resolution at full frame rate and the reactive pressure signals
          // would never fire, so the ladder could never engage.
          // Do not trade fps for resolution during initial fast recovery: the
          // bandwidth probe is still climbing, so the instantaneous estimate is
          // artificially low and stepping the cap down now would lock in a low
          // frame rate before native@full-fps has even been attempted (and the
          // cadence/encoder reconfiguration mid-ramp destabilizes the stream).
          const bool in_initial_fast_recovery =
              context->initial_resolution_recovery &&
              context->source_resolution_initialized_ms > 0 &&
              now_ms - context->source_resolution_initialized_ms <=
                  VideoAdaptationPolicy::kFpsCapBandwidthTradeStartupFreezeMs;
          if (!in_initial_fast_recovery &&
              fps_cap_ladder_enabled_ &&
              VideoAdaptationPolicy::IsFpsCapLadderRelevant(
                  media_config_.max_frame_rate) &&
              !context->zero_hz_detector.idle() &&
              target_width > 0 && target_height > 0 &&
              static_cast<int64_t>(target_width) * target_height <
                  static_cast<int64_t>(source_width) * source_height &&
              VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(
                  media_config_.video_degradation_preference) &&
              VideoAdaptationPolicy::ShouldStepDownFpsCapBeforeResolution(
                  media_config_.max_frame_rate, EffectiveFrameRateCap(context),
                  media_config_.video_degradation_preference,
                  /*capture_limited=*/false)) {
            const bool cap_cooled =
                context->fps_cap_last_transition_ms == 0 ||
                now_ms - context->fps_cap_last_transition_ms >=
                    VideoAdaptationPolicy::kFpsCapStepDownCooldownMs;
            if (cap_cooled) {
              ApplyFpsCapTransition(
                  channel_name, context,
                  VideoAdaptationPolicy::NextLowerFrameRateCap(
                      EffectiveFrameRateCap(context)),
                  "bandwidth_headroom", now_ms);
              if (resolution_adapter_->GetResolution(
                      sub_target_bitrate, source_width, source_height,
                      &target_width, &target_height) != 0) {
                continue;
              }
            }
          }
          // Do not apply a bandwidth downgrade while static-content entry is
          // being confirmed. This avoids a downgrade immediately followed by
          // a quality restoration and a forced key frame.
          if (!allow_spatial_downgrade && !context->freeze_resolution &&
              static_content_candidate) {
            continue;
          }

          if (context->freeze_resolution && allow_spatial_downgrade) {
            // Low traffic must not lower a static desktop's recovery ceiling.
            // A sustained higher estimate can still raise it below, including
            // estimates learned from probing while application-limited.
            const int current_width =
                context->target_width.value_or(source_width);
            const int current_height =
                context->target_height.value_or(source_height);
            if (!context->mapped_target_width.has_value() ||
                !context->mapped_target_height.has_value()) {
              context->mapped_target_width = current_width;
              context->mapped_target_height = current_height;
            }

            if (!was_frozen) {
              LOG_INFO(
                  "Hold static-content bandwidth downgrades: channel={} "
                  "policy={} current={}x{} recovery_ceiling={}x{}",
                  channel_name,
                  maintain_frame_rate ? "frame_rate" : "balanced",
                  current_width, current_height,
                  context->mapped_target_width.value(),
                  context->mapped_target_height.value());
            }
          }

          if (context->freeze_resolution && !allow_spatial_downgrade) {
            // Quality-priority static content can use the selected quality
            // ceiling even when its instantaneous bitrate is low. Still respect
            // Low/Medium caps instead of unconditionally restoring native.
            int quality_width = -1;
            int quality_height = -1;
            if (resolution_adapter_->GetResolution(
                    std::numeric_limits<int>::max(), source_width,
                    source_height, &quality_width, &quality_height) != 0) {
              continue;
            }

            context->mapped_target_width = quality_width;
            context->mapped_target_height = quality_height;
            context->ResetPendingBandwidthMapping();

            const bool use_native =
                static_cast<int64_t>(quality_width) * quality_height >=
                static_cast<int64_t>(source_width) * source_height;
            const bool target_changed =
                use_native
                    ? context->target_width.has_value()
                    : (!context->target_width.has_value() ||
                       !context->target_height.has_value() ||
                       context->target_width.value() != quality_width ||
                       context->target_height.value() != quality_height);
            if (target_changed) {
              if (use_native) {
                context->target_width.reset();
                context->target_height.reset();
              } else {
                context->target_width = quality_width;
                context->target_height = quality_height;
              }
              context->last_resolution_change_ms = now_ms;
              context->ResetEncodedFrameRateTracking();
              context->ResetEncoderQualityTracking();
              context->ResetEncodeQueueDelayTracking();
              context->post_upgrade_protection_until_ms = 0;
              LOG_INFO(
                  "Static-content resolution: channel={} target={}x{} native={}x{}",
                  channel_name, use_native ? source_width : quality_width,
                  use_native ? source_height : quality_height, source_width,
                  source_height);
            } else if (!was_frozen) {
              LOG_INFO("Freeze resolution for static content: channel={}",
                       channel_name);
            }
            continue;
          }

          if (was_frozen && !context->freeze_resolution) {
            LOG_INFO(
                "Leave static-content resolution hold: channel={} reason={}",
                channel_name,
                !is_screen_content
                    ? "content_type"
                    : (static_content_network_critical
                           ? "network_conditions"
                           : "alr_exit_hysteresis"));
            context->ResetPendingBandwidthMapping();
            // Until a new non-ALR bandwidth ceiling is stable, prevent an
            // encode-time upgrade from using the optimistic static ceiling.
            context->mapped_target_width =
                context->target_width.value_or(source_width);
            context->mapped_target_height =
                context->target_height.value_or(source_height);
          }

          const int ceiling_width = context->mapped_target_width.value_or(
              context->target_width.value_or(source_width));
          const int ceiling_height = context->mapped_target_height.value_or(
              context->target_height.value_or(source_height));
          const int64_t ceiling_area =
              static_cast<int64_t>(ceiling_width) * ceiling_height;
          const bool raising_ceiling =
              static_cast<int64_t>(target_width) * target_height > ceiling_area;
          if (raising_ceiling && context->resolution_upgrade_network_blocked) {
            context->ResetPendingBandwidthMapping();
            continue;
          }
          if (allow_spatial_downgrade &&
              (context->freeze_resolution || static_content_candidate) &&
              !raising_ceiling) {
            context->ResetPendingBandwidthMapping();
            continue;
          }

          // Confirm the full bandwidth-supported ceiling once. Actual size
          // changes remain bounded by encode-time probes, so imposing a second
          // spatial ladder here only delays recovery. Mild static-candidate
          // changes must not reset confirmation while bandwidth still supports
          // the pending size; severe network pressure is handled above.
          const int64_t candidate_area =
              static_cast<int64_t>(target_width) * target_height;
          const int64_t pending_area =
              static_cast<int64_t>(context->pending_mapped_width.value_or(0)) *
              context->pending_mapped_height.value_or(0);
          const bool candidate_supported =
              pending_area > 0 &&
              (raising_ceiling
                   ? pending_area > ceiling_area &&
                         candidate_area >= pending_area
                   : context->pending_mapped_width == target_width &&
                         context->pending_mapped_height == target_height);
          if (!candidate_supported) {
            context->ResetPendingBandwidthMapping();
            context->pending_mapped_width = target_width;
            context->pending_mapped_height = target_height;
            context->mapping_stability_count = 1;
            context->pending_mapped_since_ms = now_ms;
            if (raising_ceiling) {
              context->pending_mapped_candidates.push_back(
                  {target_width, target_height, now_ms});
            }
            continue;
          }

          const int64_t increase_hold_ms =
              VideoAdaptationPolicy::kBandwidthMappingIncreaseStabilityMs;
          if (raising_ceiling) {
            auto& candidates = context->pending_mapped_candidates;
            int64_t supported_since_ms = now_ms;
            // Keep the original confirmation start while tracking which
            // higher sizes have remained supported. A brief spike disappears
            // on a retreat without erasing the lower candidate's progress.
            while (!candidates.empty() &&
                   static_cast<int64_t>(candidates.back().width) *
                           candidates.back().height >
                       candidate_area) {
              // A larger supported size also proves support for this smaller
              // one; carry that history through a partial retreat.
              supported_since_ms = candidates.back().since_ms;
              candidates.pop_back();
            }
            if (candidates.empty() || candidates.back().width != target_width ||
                candidates.back().height != target_height) {
              candidates.push_back(
                  {target_width, target_height, supported_since_ms});
            }
            // The front is the largest size supported throughout the recent
            // hold window. Older, smaller entries no longer affect admission.
            while (candidates.size() > 1 &&
                   now_ms - candidates[1].since_ms >= increase_hold_ms) {
              candidates.pop_front();
            }
          }

          ++context->mapping_stability_count;
          if (!VideoAdaptationPolicy::IsBandwidthMappingStable(
                  now_ms, context->pending_mapped_since_ms)) {
            continue;
          }

          if (raising_ceiling) {
            const auto& supported = context->pending_mapped_candidates.front();
            const bool latest_still_confirming =
                candidate_area >
                static_cast<int64_t>(supported.width) * supported.height;
            // A late increase may extend confirmation by at most one short
            // window. Continuous growth must not postpone all upgrades.
            if (latest_still_confirming &&
                now_ms - context->pending_mapped_since_ms <
                    VideoAdaptationPolicy::kBandwidthMappingStabilityMs +
                        increase_hold_ms) {
              continue;
            }
            target_width = supported.width;
            target_height = supported.height;
          } else {
            target_width = *context->pending_mapped_width;
            target_height = *context->pending_mapped_height;
          }
          context->mapped_target_width = target_width;
          context->mapped_target_height = target_height;
          context->ResetPendingBandwidthMapping();

          const int current_width =
              context->target_width.value_or(source_width);
          const int current_height =
              context->target_height.value_or(source_height);
          const int64_t current_area =
              static_cast<int64_t>(current_width) * current_height;
          const int64_t target_area =
              static_cast<int64_t>(target_width) * target_height;
          if (VideoAdaptationPolicy::ShouldApplyBandwidthResolutionDowngrade(
                  allow_spatial_downgrade && !context->freeze_resolution &&
                      !static_content_candidate,
                  now_ms, context->source_resolution_initialized_ms,
                  context->last_resolution_change_ms, current_area,
                  target_area)) {
            // D6a: the bitrate the network offers no longer sustains the current
            // resolution at the current FPS cap. Before spending pixels, spend
            // temporal headroom: stepping the cap down lowers the bitrate the
            // resolution needs (the adapter scales its coefficient by
            // sqrt(fps/30)), so the same bandwidth keeps the native resolution.
            // Only when the ladder is exhausted does the spatial step below run.
            if (fps_cap_ladder_enabled_ &&
                VideoAdaptationPolicy::IsFpsCapLadderRelevant(
                    media_config_.max_frame_rate) &&
                !context->zero_hz_detector.idle() &&
                VideoAdaptationPolicy::ShouldTradeFpsCapForBandwidth(
                    media_config_.video_degradation_preference) &&
                VideoAdaptationPolicy::ShouldStepDownFpsCapBeforeResolution(
                    media_config_.max_frame_rate, EffectiveFrameRateCap(context),
                    media_config_.video_degradation_preference,
                    /*capture_limited=*/false)) {
              const bool cap_cooled =
                  context->fps_cap_last_transition_ms == 0 ||
                  now_ms - context->fps_cap_last_transition_ms >=
                      VideoAdaptationPolicy::kFpsCapStepDownCooldownMs;
              if (cap_cooled) {
                ApplyFpsCapTransition(
                    channel_name, context,
                    VideoAdaptationPolicy::NextLowerFrameRateCap(
                        EffectiveFrameRateCap(context)),
                    "bandwidth", now_ms);
                // The cap transition reset rate tracking and updated the
                // adapter coefficient. Skip the spatial step this cycle; the
                // next bandwidth evaluation recomputes the mapped resolution at
                // the lower cadence and only downscales if still necessary.
                continue;
              }
            }
            // Network estimates cap the spatial ladder but only move one rung
            // at a time. Frame admission and the bounded pacer protect latency
            // while the estimate is confirmed.
            int downgrade_width = target_width;
            int downgrade_height = target_height;
            const auto next_resolution =
                resolution_adapter_->GetNextLowerResolution(
                    current_width, current_height, source_width,
                    source_height);
            if (next_resolution.first > 0 && next_resolution.second > 0) {
              const int64_t next_area =
                  static_cast<int64_t>(next_resolution.first) *
                  next_resolution.second;
              if (next_area >= target_area) {
                downgrade_width = next_resolution.first;
                downgrade_height = next_resolution.second;
              }
            }
            LOG_INFO(
                "Bandwidth resolution downgrade: channel={} bitrate={} mapped={}x{} {}x{} -> {}x{}",
                channel_name, sub_target_bitrate, target_width, target_height,
                current_width, current_height, downgrade_width,
                downgrade_height);
            context->target_width = downgrade_width;
            context->target_height = downgrade_height;
            context->last_resolution_change_ms = now_ms;
            context->encode_exceed_count = 0;
            context->encode_below_threshold_count = 0;
            context->ClearResolutionUpgradeProbe();
            context->ResetEncodedFrameRateTracking();
            context->ResetEncoderQualityTracking();
            context->ResetEncodeQueueDelayTracking();
            context->post_upgrade_protection_until_ms = 0;
          }
        }
      }
    }
    UpdateControlState();
  }

  // Refresh allocation independently of codec writes, which run with frames.
  UpdateVideoBitrateAllocation();
}

void IceTransportController::ResetFecAdaptation(bool reset_feedback) {
  if (reset_feedback) {
    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    transport_feedback_adapter_.ResetFecFeedback();
  }
  fec_feedback_snapshots_.clear();
  fec_snapshot_ms_ = -1;
  std::unique_lock lock(stream_senders_mutex_);
  for (const auto &item : stream_senders_) {
    if (!item.second)
      continue;
    item.second->fec_controller.Reset();
  }
}

void IceTransportController::UpdateFecProtection() {
  if (!task_queue_pacer_ || !paced_sender_)
    return;
  const int64_t now_ms = clock_->CurrentTimeMs();
  const int64_t rtt_ms =
      video_network_estimate_ &&
              video_network_estimate_->round_trip_time.IsFinite()
          ? std::clamp<int64_t>(video_network_estimate_->round_trip_time.ms(),
                                0, 2000)
          : 0;
  const bool new_snapshot =
      fec_snapshot_ms_ < 0 || now_ms - fec_snapshot_ms_ >= 200;
  if (new_snapshot) {
    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    fec_feedback_snapshots_ =
        transport_feedback_adapter_.FecFeedback(now_ms, rtt_ms);
    fec_snapshot_ms_ = now_ms;
  }
  const int64_t queue_ms = std::max(paced_sender_->ExpectedQueueTime().ms(),
                                    paced_sender_->OldestPacketWaitTime().ms());
  const auto mode = video_fec_enabled_ ? fec_mode_.load() : FecMode::kOff;
  const bool log = fec_log_ms_ < 0 || now_ms - fec_log_ms_ >= 5000;
  bool publish = false;
  int64_t media_total = 0, fec_total = 0;
  int64_t rtx_limit = 0, rtx_reserved = 0;
  {
    std::unique_lock lock(stream_senders_mutex_);
    const uint64_t version = ++fec_config_version_;
    auto active = [now_ms](const std::shared_ptr<StreamContext> &c) {
      return c &&
             ((c->last_active_time && now_ms - *c->last_active_time < 100) ||
              (c->type == StreamType::kVideo && c->last_capture_time &&
               now_ms - *c->last_capture_time < 100));
    };
    int videos = 0, audio = 0;
    int64_t sent_media = 0, sent_protection = 0;
    // A common one-second measurement window tracks proportions, not stale
    // absolute peaks. A target decrease immediately scales all allocations.
    for (const auto& [_, snapshot] : fec_feedback_snapshots_) {
      sent_media += snapshot.sent_bps[static_cast<size_t>(FecPacketKind::kMedia)];
      sent_protection +=
          snapshot.sent_bps[static_cast<size_t>(FecPacketKind::kRepair)] +
          snapshot.sent_bps[static_cast<size_t>(FecPacketKind::kRtx)];
    }
    const double protection_fraction = sent_media + sent_protection > 0
        ? double(sent_protection) / (sent_media + sent_protection) : 0;
    for (const auto &item : stream_senders_) {
      const auto &c = item.second;
      if (!active(c))
        continue;
      if (c->type == StreamType::kVideo)
        ++videos;
      if (c->type == StreamType::kAudio)
        ++audio;
    }
    // Audio currently bypasses the video pacer. Reserve its 32 kbit/s Opus
    // payload plus 100 RTP packets/s headers conservatively, per active stream.
    // Charge measured data instead of a fixed deduction triggered by any
    // control packet. Keep the existing 10% reservation ceiling so bulk
    // data cannot starve video while the next transport estimate settles.
    const int64_t data_bps = ice_io_statistics_
        ? std::min<int64_t>(ice_io_statistics_->DataOutboundBitrate(),
                            target_bitrate_ / 10)
        : 0;
    const int64_t other = int64_t(audio) * 64000 + data_bps;
    int64_t video_budget = std::max<int64_t>(0, target_bitrate_ - other);
    const int limit = video_bitrate_limit_bps_;
    if (limit > 0) video_budget = std::min<int64_t>(video_budget, limit);
    const int64_t share = video_budget / std::max(1, videos);
    for (const auto &item : stream_senders_) {
      const auto &c = item.second;
      if (!c || c->type != StreamType::kVideo || !c->transceiver)
        continue;
      const uint32_t ssrc = c->ssrc.value_or(0), rtx = c->rtx_ssrc.value_or(0);
      FecNetworkSnapshot network;
      network.now_ms = now_ms;
      network.rtt_ms = rtt_ms;
      network.queue_ms = queue_ms;
      network.transport_bps = target_bitrate_;
      network.congested =
          is_congested_.load() || !media_transport_ready_.load();
      auto feedback = fec_feedback_snapshots_.find(ssrc);
      if (feedback != fec_feedback_snapshots_.end())
        network.feedback = feedback->second;
      FecProtectionConfig config;
      if (active(c)) {
        c->fec_last_active_ms = now_ms;
        config = c->fec_controller.Update(mode, network);
        config = AllocateFecBudget(config, share,
                                   network.feedback.payload_fraction,
                                   protection_fraction);
        media_total += config.media_bitrate_bps;
        fec_total += config.fec_bitrate_bps;
        rtx_reserved += config.rtx_bitrate_bps;
      } else {
        config.source_ratio = 0;
        config.fec_bitrate_bps = 0;
        if (c->fec_last_active_ms >= 0 &&
            now_ms - c->fec_last_active_ms > 1000) {
          c->fec_controller.Reset();
          c->fec_last_active_ms = -1;
        }
      }
      config.version = version;
      c->fec_protection = config;
      if (log && active(c)) {
        // The preset caps the encoder, while a low-motion screen can emit
        // far less. Sample both on the existing feedback tick, without
        // addresses, device IDs or content in the diagnostic.
        if (IsLocalScreen() && c->encoded_frame_rate_ready &&
            (c->last_lan_budget_log_ms < 0 ||
             now_ms - c->last_lan_budget_log_ms >= 30000)) {
          c->last_lan_budget_log_ms = now_ms;
          LOG_INFO("LAN video budget: ssrc={} active_streams={} limit_bps={} "
                   "transport_bps={} media_bps={} applied_bps={} encoded_bps={} "
                   "encoded_fps={} queue_ms={} rtt_ms={}",
                   ssrc, videos, limit, target_bitrate_, config.media_bitrate_bps,
                   c->applied_target_bitrate.value_or(0),
                   c->video_rate_control.encoded_bitrate_bps(now_ms),
                   c->measured_encoded_frame_rate, queue_ms, rtt_ms);
        }
        const auto auxiliary = fec_feedback_snapshots_.find(rtx);
        const int64_t sent_repairs =
            auxiliary == fec_feedback_snapshots_.end()
                ? 0
                : auxiliary->second
                      .sent_bps[static_cast<size_t>(FecPacketKind::kRepair)];
        const int64_t sent_rtx =
            auxiliary == fec_feedback_snapshots_.end()
                ? 0
                : auxiliary->second
                      .sent_bps[static_cast<size_t>(FecPacketKind::kRtx)];
        LOG_DEBUG("FEC control: stream={} mode={} reason={} samples={} loss={} "
                 "rtt={} queue={} feedback_age={} ratio={} media_bps={} "
                 "fec_bps={} rtx_bps={} sent_media_bps={} sent_fec_bps={} "
                 "sent_rtx_bps={} protection_fraction={}",
                 item.first, int(mode), FecDecisionName(config.reason),
                 network.feedback.samples, network.feedback.loss_rate(), rtt_ms,
                 queue_ms,
                 network.feedback.last_feedback_ms < 0
                     ? -1
                     : now_ms - network.feedback.last_feedback_ms,
                 config.source_ratio, config.media_bitrate_bps,
                 config.fec_bitrate_bps,
                 config.rtx_bitrate_bps,
                 network.feedback
                     .sent_bps[static_cast<size_t>(FecPacketKind::kMedia)],
                 sent_repairs, sent_rtx, protection_fraction);
      }
      // Drain diagnostics even when no encoder output is considered active;
      // otherwise a fully starved stream would hide the rejection interval.
      if (log) {
        const auto snapshot = c->video_send_diagnostics.Take(now_ms);
        for (size_t kind = 0; kind < snapshot.frames.size(); ++kind) {
          const auto& timing = snapshot.frames[kind];
          if (!timing.encoded && !timing.first_packet.count &&
              !timing.last_packet.count) continue;
          LOG_DEBUG("Video send timing: stream={} frame={} interval_ms={} "
                    "encoded={} first_sent={} completed={} "
                    "encode_to_first_total_ms={} encode_to_first_max_ms={} "
                    "encode_to_last_total_ms={} encode_to_last_max_ms={} "
                    "send_span_total_ms={} send_span_max_ms={}",
                    item.first, kind ? "key" : "delta", snapshot.interval_ms,
                    timing.encoded, timing.first_packet.count,
                    timing.last_packet.count, timing.first_packet.total_ms,
                    timing.first_packet.max_ms, timing.last_packet.total_ms,
                    timing.last_packet.max_ms, timing.serialization.total_ms,
                    timing.serialization.max_ms);
        }
        if (network_path_.load(std::memory_order_relaxed) == NetworkPath::kPublicDirect &&
            (snapshot.rejected >= 5 || snapshot.queued_completion_gaps.max_ms >= 40 ||
             snapshot.frames[0].serialization.max_ms >= 40 ||
             snapshot.frames[1].serialization.max_ms >= 40)) {
          const auto& delta = snapshot.frames[0];
          const auto& key = snapshot.frames[1];
          LOG_INFO("Public video send pressure: stream={} interval_ms={} "
                   "admitted={} rejected={} rejection_span_max_ms={} "
                   "queue_estimate_max_ms={} queue_age_max_ms={} "
                   "delta_frames={} delta_bytes={} delta_frame_max_bytes={} "
                   "key_frames={} key_bytes={} key_frame_max_bytes={} "
                   "delta_send_span_max_ms={} key_send_span_max_ms={} "
                   "queued_completion_samples={} queued_completion_gap_max_ms={}",
                   item.first, snapshot.interval_ms, snapshot.admitted,
                   snapshot.rejected, snapshot.reject_run_max_ms,
                   snapshot.expected_queue_max_ms, snapshot.oldest_wait_max_ms,
                   delta.encoded, delta.encoded_bytes, delta.max_frame_bytes,
                   key.encoded, key.encoded_bytes, key.max_frame_bytes,
                   delta.serialization.max_ms, key.serialization.max_ms,
                   snapshot.queued_completion_gaps.count,
                   snapshot.queued_completion_gaps.max_ms);
        }
        if (snapshot.HasActivity()) {
          LOG_DEBUG("Video admission pressure: stream={} interval_ms={} "
                    "rejected={} reject_observed_span_max_ms={} "
                    "open_reject_observed_span_ms={} "
                    "queue_buckets_ms=lt80/80_149/150_299/ge300 "
                    "expected_queue_buckets=[{},{},{},{}] "
                    "oldest_wait_buckets=[{},{},{},{}] "
                    "expected_queue_max_ms={} oldest_wait_max_ms={} "
                    "pending_frames={} discarded_frames={} expired_frames={} "
                    "untracked_frames={}",
                    item.first, snapshot.interval_ms, snapshot.rejected,
                    snapshot.reject_run_max_ms, snapshot.reject_ongoing_ms,
                    snapshot.expected_queue[0], snapshot.expected_queue[1],
                    snapshot.expected_queue[2], snapshot.expected_queue[3],
                    snapshot.oldest_wait[0], snapshot.oldest_wait[1],
                    snapshot.oldest_wait[2], snapshot.oldest_wait[3],
                    snapshot.expected_queue_max_ms, snapshot.oldest_wait_max_ms,
                    snapshot.pending, snapshot.discarded, snapshot.expired,
                    snapshot.untracked);
        }
      }
    }
    // FEC and RTX cannot each consume an independent protection ceiling.
    // Apply the shared ceiling at both RTX admission and actual send time.
    rtx_limit = video_rtx_enabled_
        ? std::max<int64_t>(0, video_budget / 2 - fec_total) : 0;
    rtx_bitrate_limit_bps_ = rtx_limit;
    // Keep a startup admission budget for the first captured frame of a new
    // stream. Idle streams still receive zero FEC allowance.
    if (!videos) {
      FecProtectionConfig startup;
      startup.source_ratio = mode == FecMode::kOff     ? 0
                             : mode == FecMode::kFixed ? 0.25
                                                       : 0.10;
      media_total = AllocateFecBudget(startup, share, 0.94)
                        .media_bitrate_bps;
    }
    video_transport_bitrate_bps_.store(media_total);
    publish = !fec_update_queued_;
    fec_update_queued_ = true;
  }
  if (log) {
    fec_log_ms_ = now_ms;
    LOG_DEBUG("FEC pacer: dropped={} media_bps={} fec_bps={}",
             paced_sender_->FecDroppedPackets(), media_total, fec_total);
    const auto rtx_drops = paced_sender_->GetRtxDropStats();
    LOG_DEBUG("RTX pacer: dropped={} limit_bps={} reserved_bps={} deferred={} "
              "superseded={} paused={} not_ready={} congested={} expired={} "
              "budget={} deferred_overflow={} queue_discard={} shutdown={}",
              rtx_drops.total, rtx_limit, rtx_reserved,
              paced_sender_->RtxDeferredPackets(), rtx_drops.superseded,
              rtx_drops.paused, rtx_drops.not_ready, rtx_drops.congested,
              rtx_drops.expired, rtx_drops.budget, rtx_drops.deferred_overflow,
              rtx_drops.queue_discard, rtx_drops.shutdown);
  }
  if (!publish)
    return;
  std::weak_ptr<IceTransportController> weak = shared_from_this();
  if (!task_queue_pacer_->PostTask([weak] {
        auto self = weak.lock();
        if (!self)
          return;
        std::unique_lock lock(self->stream_senders_mutex_);
        self->fec_update_queued_ = false;
        if (!self->is_running_.load())
          return;
        std::map<uint32_t, int64_t> rates;
        int64_t total = 0;
        for (const auto &item : self->stream_senders_) {
          const auto &c = item.second;
          if (!c || c->type != StreamType::kVideo || !c->transceiver)
            continue;
          if (c->rtx_ssrc)
            rates[*c->rtx_ssrc] = c->fec_protection.fec_bitrate_bps;
          total += std::max<int64_t>(0, c->fec_protection.fec_bitrate_bps);
          c->transceiver->SetFecProtection(c->fec_protection);
        }
        const uint64_t version = self->fec_config_version_;
        const int64_t rtx_limit = self->rtx_bitrate_limit_bps_;
        // Already on the pacer queue: budget updates can synchronously send
        // queued packets or drop deferred RTX. Both callbacks acquire this
        // mutex, so publish the captured allocation after releasing it.
        lock.unlock();
        self->paced_sender_->SetFecBudgets(rates, total, version);
        self->paced_sender_->SetRtxBudget(rtx_limit, version);
      })) {
    std::unique_lock lock(stream_senders_mutex_);
    fec_update_queued_ = false;
  }
}

void IceTransportController::UpdateVideoBitrateAllocation() {
  if (!is_running_.load() || !task_queue_encode_) return;

  const int64_t now_ms = clock_->CurrentTimeMs();
  std::unique_lock lock(stream_senders_mutex_);
  for (const auto& [_, context] : stream_senders_) {
    if (!context || context->type != StreamType::kVideo) continue;
    if ((!context->last_active_time || now_ms - *context->last_active_time >= 100) &&
        (!context->last_capture_time || now_ms - *context->last_capture_time >= 100))
      continue;
    context->desired_target_bitrate = context->video_rate_control.SetRates(
        static_cast<int>(context->fec_protection.media_bitrate_bps),
        media_config_.min_bitrate, cwnd_reduce_ratio_, now_ms);
  }
}

void IceTransportController::ApplyVideoBitrateOnEncodeQueue(
    const std::string& channel_name,
    const std::shared_ptr<StreamContext>& context) {
  int target_bitrate;
  int active_limit = 0;
  {
    std::shared_lock lock(stream_senders_mutex_);
    target_bitrate = context->desired_target_bitrate.value_or(0);
    const int applied = context->applied_target_bitrate.value_or(0);
    active_limit = video_bitrate_limit_bps_.load(std::memory_order_relaxed);
    if (!ShouldApplyEncoderBitrate(target_bitrate, applied,
                                   clock_->CurrentTimeMs() -
                                       context->last_bitrate_write_ms,
                                   active_limit > 0 && applied > active_limit))
      return;
  }

  // Codec creation, bitrate writes and frame submissions share this queue.
  // No control-only task can occupy the slot reserved for a captured frame.
  context->codec->SetMaxBitrate(
      EffectiveEncoderBitrateCap(std::max(active_limit, target_bitrate)));
  const int result = context->codec->SetTargetBitrate(target_bitrate);
  const int64_t now_ms = clock_->CurrentTimeMs();
  if (result != 0) {
    LOG_WARN("Failed to apply video target bitrate: channel={} bitrate={}",
             channel_name, target_bitrate);
    return;
  }

  {
    std::unique_lock lock(stream_senders_mutex_);
    context->applied_target_bitrate = target_bitrate;
    context->last_bitrate_write_ms = now_ms;
    context->video_rate_control.OnEncoderRateApplied(
        target_bitrate, EffectiveFrameRateCap(context), now_ms);
  }
  LOG_INFO("encoder_target_applied: channel={} target_bps={} at_ms={}",
           channel_name, target_bitrate, now_ms);
}

void IceTransportController::UpdateControlState() {
  if (controller_) {
  }
}

void IceTransportController::UpdateCongestedState() {
  if (auto update = GetCongestedStateUpdate()) {
    is_congested_ = update.value();
    if (task_queue_pacer_ && paced_sender_) {
      task_queue_pacer_->PostTask([this, update]() mutable {
        paced_sender_->SetCongested(update.value());
      });
    }
  }
}

std::optional<bool> IceTransportController::GetCongestedStateUpdate() const {
  webrtc::DataSize outstanding_data;
  {
    std::lock_guard<std::mutex> lock(transport_feedback_adapter_mutex_);
    outstanding_data = transport_feedback_adapter_.GetOutstandingData();
  }
  bool congested = outstanding_data >= congestion_window_size_;
  if (congested != is_congested_) return congested;
  return std::nullopt;
}

bool IceTransportController::Process() {
  if (!is_running_.load()) {
    return false;
  }

  if (task_queue_cc_ && controller_) {
    task_queue_cc_->PostTask([this]() mutable {
      webrtc::ProcessInterval msg;
      msg.at_time = Timestamp::Millis(webrtc_clock_->TimeInMilliseconds());
      PostUpdates(controller_->OnProcessInterval(msg));
    });
  }

  return true;
}
}  // namespace minirtc
