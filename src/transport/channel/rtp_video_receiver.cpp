#include "rtp_video_receiver.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <vector>
#ifdef __APPLE__
#include <TargetConditionals.h>
#endif

#include "common.h"
#include "fir.h"
#include "log.h"
#include "nack.h"
#include "rtcp_sender.h"
#include "video_recovery_timing.h"

// #define SAVE_RTP_RECV_STREAM

namespace minirtc {
namespace {

constexpr uint32_t kMaxPacketsPerFrame = 4096;
// A worst-case NACK needs one four-byte PID/BLP field per packet id. Keeping a
// batch at 256 ids guarantees that one feedback block fits in the 1200-byte
// RTCP sender buffer, so every transport result maps to exactly one id batch.
constexpr size_t kMaxNackIdsPerRtcpPacket = 256;

uint32_t FramePacketCount(uint16_t start_sequence_number,
                          uint16_t end_sequence_number) {
  const uint32_t packet_count =
      static_cast<uint16_t>(end_sequence_number - start_sequence_number) + 1u;
  return packet_count <= kMaxPacketsPerFrame ? packet_count : 0;
}

uint16_t SequenceNumberAt(uint16_t start_sequence_number, uint32_t offset) {
  return static_cast<uint16_t>(start_sequence_number + offset);
}

constexpr int64_t kMaxFrameAssemblyMs = 1500;

bool IsH264KeyFrame(const uint8_t* data, size_t size) {
  if (!data || size < 4) {
    return false;
  }
  size_t offset = 0;
  while (offset + 3 < size) {
    const void* found = std::memchr(data + offset, 0, size - 3 - offset);
    if (!found) break;
    offset = static_cast<size_t>(static_cast<const uint8_t*>(found) - data);
    size_t nal_offset = 0;
    if (data[offset + 1] == 0) {
      if (data[offset + 2] == 1) {
        nal_offset = offset + 3;
      } else if (offset + 4 < size && data[offset + 2] == 0 &&
                 data[offset + 3] == 1) {
        nal_offset = offset + 4;
      }
    }
    if (nal_offset != 0 && nal_offset < size &&
        (data[nal_offset] & 0x1f) == 5) {
      return true;
    }
    ++offset;
  }
  return false;
}

}  // namespace

RtpVideoReceiver::RtpVideoReceiver(std::shared_ptr<SystemClock> clock)
    : RtpVideoReceiver(std::move(clock), nullptr) {}

RtpVideoReceiver::RtpVideoReceiver(std::shared_ptr<SystemClock> clock,
                                   std::shared_ptr<IOStatistics> io_statistics)
    : io_statistics_(io_statistics),
      is_running_(true),
      ssrc_(GenerateUniqueSsrc()),
      system_clock_(clock),
      clock_(webrtc::Clock::GetWebrtcClockShared(clock)),
      receive_side_congestion_controller_(
          clock_,
          [this](std::vector<std::unique_ptr<RtcpPacket>> packets) {
            SendCombinedRtcpPacket(std::move(packets));
          },
          [this](int64_t bitrate_bps, std::vector<uint32_t> ssrcs) {
            SendRemb(bitrate_bps, ssrcs);
          }),
      rtcp_sender_(std::make_unique<RtcpSender>(
          [this](const uint8_t* buffer, size_t size) -> int {
            if (!data_send_func_ || rtcp_stop_.load()) {
              return -1;
            }
            return data_send_func_((const char*)buffer, size);
          },
          1200)),
      nack_(std::make_unique<NackRequester>(clock_)) {
  SetPeriod(std::chrono::milliseconds(5));
  SetThreadName("RtpVideoReceiver");
  SetHighPriority(true);
  const char* trace = std::getenv("MINIRTC_TRACE_VIDEO_GAPS");
  trace_frame_gaps_ = trace && std::strcmp(trace, "1") == 0;
  const char* disable_jb = std::getenv("MINIRTC_DISABLE_VIDEO_JITTER_BUFFER");
  env_disable_video_jitter_buffer_ =
      disable_jb && disable_jb[0] != '\0' && std::strcmp(disable_jb, "0") != 0;
  if (env_disable_video_jitter_buffer_) {
    video_jitter_buffer_disabled_.store(true);
  }
  const char* max_target_env = std::getenv("MINIRTC_PLAYOUT_MAX_TARGET_MS");
  env_pin_playout_max_target_ = max_target_env && max_target_env[0] != '\0';
  last_recovery_stats_log_ms_ = clock_->CurrentTime().ms();
  rtcp_thread_ = std::thread(&RtpVideoReceiver::RtcpThread, this);

#ifdef SAVE_RTP_RECV_STREAM
  file_rtp_recv_ = fopen("rtp_recv_stream.h264", "w+b");
  if (!file_rtp_recv_) {
    LOG_WARN("Fail to open rtp_recv_stream.h264");
  }
#endif
}

RtpVideoReceiver::~RtpVideoReceiver() {
  StopRtcp();
  Stop();
  MaybeLogRecoveryStats(true);

  SSRCManager::Instance().DeleteSsrc(ssrc_);

  incomplete_h264_frame_list_.clear();
  incomplete_av1_frame_list_.clear();
  incomplete_h265_packets_.clear();
  frame_packet_counts_.clear();

  {
    std::lock_guard<std::mutex> lock(pending_frames_mtx_);
    pending_frames_.clear();
  }

#ifdef SAVE_RTP_RECV_STREAM
  if (file_rtp_recv_) {
    fflush(file_rtp_recv_);
    fclose(file_rtp_recv_);
    file_rtp_recv_ = nullptr;
  }
#endif
}

bool RtpVideoReceiver::RestoreMediaPacketFromRtx(RtpPacket& rtx_packet,
                                                 RtpPacket* media_packet) {
  const uint32_t media_ssrc = remote_ssrc_.load();
  if (!media_packet || rtx_packet.PayloadType() != rtp::VideoRtxPayloadType(media_payload_type_) ||
      rtx_packet.PayloadSize() < 2 || rtx_packet.HeaderSize() < kFixedHeaderSize ||
      media_ssrc == 0 || media_payload_type_ == rtp::PAYLOAD_TYPE::UNDEFINED ||
      media_payload_type_ == rtp::PAYLOAD_TYPE::RTX) {
    return false;
  }

  const uint8_t* rtx_payload = rtx_packet.Payload();
  const uint16_t original_sequence_number =
      static_cast<uint16_t>((rtx_payload[0] << 8) | rtx_payload[1]);
  const CopyOnWriteBuffer rtx_buffer = rtx_packet.Buffer();
  const size_t header_size = rtx_packet.HeaderSize();
  const size_t padding_size = rtx_packet.padding_size();

  CopyOnWriteBuffer media_buffer(rtx_packet.Size() - 2);
  uint8_t* dst = media_buffer.MutableData();
  if (!dst) {
    return false;
  }
  std::memcpy(dst, rtx_buffer.data(), header_size);
  const size_t media_payload_size = rtx_packet.PayloadSize() - 2;
  if (media_payload_size > 0) {
    std::memcpy(dst + header_size, rtx_payload + 2, media_payload_size);
  }
  if (padding_size > 0) {
    std::memcpy(dst + header_size + media_payload_size,
                rtx_buffer.data() + rtx_packet.Size() - padding_size,
                padding_size);
  }

  dst[1] = static_cast<uint8_t>(
      (dst[1] & 0x80) | static_cast<uint8_t>(media_payload_type_));
  dst[2] = static_cast<uint8_t>(original_sequence_number >> 8);
  dst[3] = static_cast<uint8_t>(original_sequence_number);
  dst[8] = static_cast<uint8_t>(media_ssrc >> 24);
  dst[9] = static_cast<uint8_t>(media_ssrc >> 16);
  dst[10] = static_cast<uint8_t>(media_ssrc >> 8);
  dst[11] = static_cast<uint8_t>(media_ssrc);

  return media_packet->Build(std::move(media_buffer));
}

void RtpVideoReceiver::TrackPendingFramePacket(uint32_t timestamp,
                                               uint16_t sequence_number,
                                               bool is_keyframe,
                                               int64_t arrival_time_ms) {
  std::lock_guard<std::mutex> lock(pending_frames_mtx_);
  PendingFrame& pending_frame = pending_frames_[timestamp];
  if (!pending_frame.last_sequence_number) {
    pending_frame.arrival_time = arrival_time_ms;
    pending_frame.request_generation =
        keyframe_request_generation_.load(std::memory_order_relaxed);
  }
  pending_frame.is_keyframe |= is_keyframe;
  if (!pending_frame.last_sequence_number.has_value() ||
      webrtc::AheadOf(sequence_number,
                      *pending_frame.last_sequence_number)) {
    pending_frame.last_sequence_number = sequence_number;
    // Duplicates and late repairs do not extend the receive deadline.
    pending_frame.last_progress_time = arrival_time_ms;
  }
}

bool RtpVideoReceiver::GetFrameSequenceRange(
    uint32_t timestamp, const char* codec_name,
    uint16_t* start_sequence_number, uint16_t* end_sequence_number,
    uint32_t* packet_count) {
  if (!start_sequence_number || !end_sequence_number || !packet_count) {
    return false;
  }

  auto start_it = fua_start_sequence_numbers_.find(timestamp);
  auto end_it = fua_end_sequence_numbers_.find(timestamp);
  if (start_it == fua_start_sequence_numbers_.end() ||
      end_it == fua_end_sequence_numbers_.end()) {
    return false;
  }

  *start_sequence_number = start_it->second;
  *end_sequence_number = end_it->second;
  *packet_count =
      FramePacketCount(*start_sequence_number, *end_sequence_number);
  if (*packet_count == 0) {
    LOG_WARN("Invalid {} frame sequence range [{} -> {}], timestamp {}",
             codec_name, *start_sequence_number, *end_sequence_number,
             timestamp);
    return false;
  }
  return true;
}

int RtpVideoReceiver::ReceivedVideoFps() const {
  const auto last = last_complete_us_.load(std::memory_order_relaxed);
  if (!last) return -1;
  if (system_clock_->CurrentTimeUs() - last >= 1000000) return 0;
  return received_fps_.load(std::memory_order_relaxed);
}

void RtpVideoReceiver::CommitPendingFrame(
    uint32_t timestamp, std::unique_ptr<ReceivedFrame> frame,
    bool is_keyframe, uint16_t end_sequence_number,
    bool require_existing_entry) {
  std::unique_lock<std::mutex> lock(pending_frames_mtx_);
  auto pending_it = pending_frames_.find(timestamp);
  if (require_existing_entry && pending_it == pending_frames_.end()) {
    return;
  }
  if (pending_it == pending_frames_.end()) {
    pending_it = pending_frames_.try_emplace(timestamp).first;
  }
  PendingFrame& pending_frame = pending_it->second;
  if (!pending_frame.is_complete) {
    const auto now = frame->ReceivedTimestamp();
    const auto elapsed = now - rate_start_us_;
    if (!rate_start_us_ || now - last_complete_us_.load(std::memory_order_relaxed) >= 1000000) {
      rate_frames_ = 0;
      rate_start_us_ = now;
      received_fps_.store(-1, std::memory_order_relaxed);
    } else {
      ++rate_frames_;
      if (elapsed >= 1000000) {
        received_fps_.store(static_cast<int>((rate_frames_ * 1000000LL + elapsed / 2) / elapsed),
                            std::memory_order_relaxed);
        rate_start_us_ = now;
        rate_frames_ = 0;
      }
    }
    last_complete_us_.store(now, std::memory_order_relaxed);
  }
  const int64_t first_arrival_time =
      pending_frame.arrival_time != 0 ? pending_frame.arrival_time
                                      : clock_->CurrentTime().ms();
  const uint64_t request_generation = pending_frame.last_sequence_number
      ? pending_frame.request_generation
      : keyframe_request_generation_.load(std::memory_order_relaxed);
  pending_frame = {std::move(frame), true, first_arrival_time, is_keyframe,
                   end_sequence_number};
  pending_frame.request_generation = request_generation;
  lock.unlock();
  // Deliver complete frames promptly. The periodic pass also runs while
  // packets are missing or the decoder is applying backpressure.
  RequestProcess();
}

void RtpVideoReceiver::ClearFrameMarkers(uint32_t timestamp) {
  fua_start_sequence_numbers_.erase(timestamp);
  fua_end_sequence_numbers_.erase(timestamp);
  frame_packet_counts_.erase(timestamp);
}

// Stamps receive and capture time at commit, exactly as the legacy scratch
// path did. The payload itself is written directly into the frame's single
// allocation by the reassembly loops before this seal.
void RtpVideoReceiver::StampCommitTimestamps(ReceivedFrame* frame,
                                             uint32_t timestamp) {
  const int64_t received_time_us = system_clock_->CurrentTimeUs();
  frame->SetReceivedTimestamp(received_time_us);
  frame->SetCapturedTimestamp(
      rtp_timestamp_mapper_.Estimate(timestamp, received_time_us).value_or(0));
}

std::unique_ptr<ReceivedFrame> RtpVideoReceiver::CreateReceivedFrame(
    size_t capacity, uint32_t timestamp) {
  auto frame = std::make_unique<ReceivedFrame>(capacity);
  StampCommitTimestamps(frame.get(), timestamp);
  return frame;
}

void RtpVideoReceiver::SetFecEnabled(bool enabled) {
  {
    std::lock_guard<std::mutex> lock(fec_mtx_);
    fec_receiver_.reset();
    if (enabled && RtxEnabled())
      fec_receiver_ = std::make_unique<RtpFecReceiver>(
          remote_ssrc_.load(), rtx_ssrc_.load(), uint8_t(media_payload_type_));
  }
  // FEC-aware NACK coordination: while FEC is active, the NACK requester
  // tolerates a small extra hold-off on isolated 1-2 packet gaps so trailing
  // in-flight repair packets can satisfy the loss before an unnecessary
  // NACK+RTX round trip fires. Burst losses bypass the hold-off entirely.
  if (nack_) {
    std::lock_guard<std::mutex> lock(nack_mtx_);
    nack_->SetFecActive(enabled);
  }
}

void RtpVideoReceiver::ReportCongestionControlArrival(const RtpPacket& packet,
                                                      bool ecn_ect0,
                                                      int64_t arrival_time_us) {
  webrtc::RtpPacketReceived received(packet);
  received.set_arrival_time(arrival_time_us >= 0
                                ? webrtc::Timestamp::Micros(arrival_time_us)
                                : clock_->CurrentTime());
  if (ecn_ect0) {
    received.set_ecn(EcnMarking::kEct0);
  }
  received.set_payload_type_frequency(kVideoPayloadTypeFrequency);
  received.SetAbsoluteSendTimeExtensionId(abs_send_time_ext_id_);
  receive_side_congestion_controller_.OnReceivedPacket(received,
                                                       MediaType::VIDEO);
}

void RtpVideoReceiver::InsertRtpPacket(RtpPacket& packet) {
  // Count actual RTP arrivals once. FEC reconstruction never enters here.
  if (io_statistics_)
    io_statistics_->UpdateVideoInboundBytes(static_cast<uint32_t>(packet.Size()));
  const webrtc::Timestamp arrival_time = clock_->CurrentTime();
  const int64_t arrival_time_us = arrival_time.us();
  const int64_t arrival_time_ms = arrival_time.ms();
  const bool repair = packet.PayloadType() == rtp::PAYLOAD_TYPE::RS_FEC;
  const uint32_t auxiliary_ssrc = rtx_ssrc_.load();
  if (repair && (!auxiliary_ssrc || packet.Ssrc() != auxiliary_ssrc)) return;
  const bool obsolete_repair = repair && IsFrameTimestampObsolete(packet.Timestamp());
  // FEC, RTX and padding share the auxiliary sequence space. Report actual
  // arrivals before any stream-semantic gate: a repair symbol this receiver
  // cannot apply (or a late one) still reached the wire, and successful RTX
  // must not be misreported as loss between two repair packets. Reconstructed
  // media is never fed to BWE.
  const bool actual_rtx = packet.PayloadType() == rtp::VideoRtxPayloadType(media_payload_type_) &&
                          auxiliary_ssrc != 0 && packet.Ssrc() == auxiliary_ssrc;
  if (repair || actual_rtx) {
    ReportCongestionControlArrival(packet, /*ecn_ect0=*/false, arrival_time_us);
  }
  FecSymbols recovered;
  {
    std::lock_guard<std::mutex> lock(fec_mtx_);
    if (repair && !fec_receiver_) return;
    if (fec_receiver_ && !obsolete_repair &&
        (repair || (packet.PayloadType() == media_payload_type_ &&
                    packet.Ssrc() == remote_ssrc_.load()))) {
      recovered = fec_receiver_->AddPacket(
          packet.Buffer().data(), packet.Size(), arrival_time_ms);
    }
  }
  for (const auto& bytes : recovered) {
    RtpPacket restored;
    if (restored.Build(bytes.data(), static_cast<uint32_t>(bytes.size())))
      InsertMediaPacket(restored, true, arrival_time_us);
  }
  if (!repair) InsertMediaPacket(packet, false, arrival_time_us);
}

void RtpVideoReceiver::InsertMediaPacket(RtpPacket& rtp_packet,
                                         bool fec_recovered,
                                         int64_t arrival_time_us) {
  const webrtc::Timestamp arrival_time =
      arrival_time_us >= 0 ? webrtc::Timestamp::Micros(arrival_time_us)
                           : clock_->CurrentTime();
  const int64_t arrival_time_ms = arrival_time.ms();
  const bool is_rtx = rtp_packet.PayloadType() == rtp::VideoRtxPayloadType(media_payload_type_);
  const bool is_recovered = fec_recovered || is_rtx;
  using PacketSource = NackRequester::PacketSource;
  const auto packet_source = is_rtx          ? PacketSource::kRtx
                             : fec_recovered ? PacketSource::kFec
                                             : PacketSource::kOriginal;
  const uint32_t negotiated_rtx_ssrc = rtx_ssrc_.load();
  if (is_rtx &&
      (negotiated_rtx_ssrc == 0 || rtp_packet.Ssrc() != negotiated_rtx_ssrc)) {
    LOG_WARN("Dropping unnegotiated RTX packet from SSRC {}",
             rtp_packet.Ssrc());
    return;
  }
  RtpPacket restored_media_packet;
  RtpPacket* media_packet = &rtp_packet;
  if (is_rtx) {
    if (!RestoreMediaPacketFromRtx(rtp_packet, &restored_media_packet)) {
      LOG_WARN("Failed to restore media packet from RTX SSRC {}",
               rtp_packet.Ssrc());
      return;
    }
    media_packet = &restored_media_packet;
  }

  const rtp::PAYLOAD_TYPE payload_type = media_packet->PayloadType();
  const bool is_media_payload = payload_type == media_payload_type_;
  if (is_media_payload &&
      IsFrameTimestampObsolete(media_packet->Timestamp())) {
    recovery_obsolete_packets_.fetch_add(1, std::memory_order_relaxed);
    // An obsolete frame cannot be decoded, but an original packet that reached
    // the socket still counts as delivered. RTX was reported on its own SSRC;
    // the reconstructed media packet never crossed the wire.
    if (!is_recovered) {
      ReportCongestionControlArrival(*media_packet, /*ecn_ect0=*/true,
                                     arrival_time.us());
      if (io_statistics_) {
        io_statistics_->IncrementVideoInboundRtpPacketCount();
        io_statistics_->UpdateVideoPacketLossCount(
            loss_stream_, media_packet->Ssrc(), media_packet->SequenceNumber());
      }
    }
    if (RtxEnabled()) {
      std::lock_guard<std::mutex> lock(nack_mtx_);
      nack_->OnReceivedPacket(
          media_packet->SequenceNumber(), packet_source == PacketSource::kOriginal
                                              ? PacketSource::kObsoleteOriginal
                                              : packet_source);
    }
    if (is_rtx) recovery_late_rtx_packets_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  if (is_rtx) {
    recovery_accepted_rtx_packets_.fetch_add(1,
                                             std::memory_order_relaxed);
  }

  webrtc::RtpPacketReceived rtp_packet_received(*media_packet);
  rtp_packet_received.set_arrival_time(arrival_time);
  rtp_packet_received.set_ecn(EcnMarking::kEct0);
  rtp_packet_received.set_recovered(is_recovered);
  rtp_packet_received.set_payload_type_frequency(kVideoPayloadTypeFrequency);
  rtp_packet_received.SetAbsoluteSendTimeExtensionId(
      abs_send_time_ext_id_);

  const uint8_t padding_payload_type =
      static_cast<uint8_t>(media_payload_type_) - 1;
  const uint32_t media_ssrc = remote_ssrc_.load();
  const bool is_auxiliary_padding =
      !is_recovered && media_packet->Ssrc() != media_ssrc &&
      static_cast<uint8_t>(media_packet->PayloadType()) == padding_payload_type;
  if (is_auxiliary_padding) {
    // Probe padding intentionally uses the RTX SSRC and sequence space. It
    // contributes to bandwidth estimation but must never update the media
    // sequence tracker or create an unrepairable media NACK gap.
    receive_side_congestion_controller_.OnReceivedPacket(
        rtp_packet_received, MediaType::VIDEO);
    last_recv_bytes_ = static_cast<uint32_t>(rtp_packet.PayloadSize());
    total_rtp_payload_recv_ += last_recv_bytes_;
    ++total_rtp_packets_recv_;
    if (io_statistics_) {
      io_statistics_->IncrementVideoInboundRtpPacketCount();
    }
    return;
  }

  if (!is_recovered) {
    std::lock_guard<std::mutex> stats_lock(receiver_stats_mtx_);
    webrtc::Timestamp now = arrival_time;
    uint16_t sequence_number = media_packet->SequenceNumber();
    const uint32_t packet_timestamp = rtp_packet_received.Timestamp();
    --cumulative_loss_;
    if (!last_receive_time_.has_value()) {
      last_extended_high_seq_num_ = sequence_number - 1;
      extended_high_seq_num_ = sequence_number - 1;
      last_receive_time_ = now;
      last_received_timestamp_ = packet_timestamp;
    }

    cumulative_loss_ += sequence_number - extended_high_seq_num_;
    extended_high_seq_num_ = sequence_number;

    // RFC 3550 interarrival jitter for multi-packet video frames: compare the
    // first packet of each strictly newer frame against the first packet of the
    // previous frame. Updating last_receive_time_ on every intra-frame packet
    // causes the next frame's first packet to measure pacing spread as fake
    // jitter, and checking `!=` instead of AheadOf double-counts reordered
    // packets from older frames.
    if (has_received_media_packet_.load(std::memory_order_relaxed)) {
      const webrtc::TimeDelta receive_diff = now - *last_receive_time_;
      if (receive_diff >= webrtc::TimeDelta::Seconds(5)) {
        // Discontinuity / long silence: re-anchor without polluting jitter.
        last_received_timestamp_ = packet_timestamp;
        last_receive_time_ = now;
      } else if (webrtc::AheadOf(packet_timestamp, last_received_timestamp_)) {
        uint32_t receive_diff_rtp =
            (receive_diff * rtp_packet_received.payload_type_frequency())
                .seconds<uint32_t>();
        int32_t time_diff_samples =
            receive_diff_rtp - (packet_timestamp - last_received_timestamp_);

        ReviseFrequencyAndJitter(rtp_packet_received.payload_type_frequency());

        // lib_jingle sometimes deliver crazy jumps in TS for the same stream.
        // If this happens, don't update jitter value. Use 5 secs video frequency
        // as the threshold.
        if (time_diff_samples < 5 * kVideoPayloadTypeFrequency &&
            time_diff_samples > -5 * kVideoPayloadTypeFrequency) {
          // Note we calculate in Q4 to avoid using float.
          int32_t jitter_diff_q4 =
              (std::abs(time_diff_samples) << 4) - jitter_q4_;
          jitter_q4_ += ((jitter_diff_q4 + 8) >> 4);
        }

        jitter_ = jitter_q4_ >> 4;
        last_received_timestamp_ = packet_timestamp;
        last_receive_time_ = now;
      }
    }

    has_received_media_packet_.store(true);
  }

  last_recv_bytes_ = static_cast<uint32_t>(rtp_packet.PayloadSize());
  total_rtp_payload_recv_ += static_cast<uint32_t>(rtp_packet.PayloadSize());
  total_rtp_packets_recv_++;

  if (io_statistics_) {
    io_statistics_->IncrementVideoInboundRtpPacketCount();
    if (!is_recovered) {
      io_statistics_->UpdateVideoPacketLossCount(
          loss_stream_, media_packet->Ssrc(), media_packet->SequenceNumber());
    }
  }

  const bool is_media_padding =
      !is_recovered &&
      static_cast<uint8_t>(payload_type) == padding_payload_type;
  if (!is_media_payload && !is_media_padding) {
    return;
  }

  // Sequence tracking is a transport concern and must happen after RTP
  // validation but before codec depacketization. Otherwise one malformed
  // payload hides its sequence number from NACK and can stall discovery of all
  // following losses. A corrupt payload is handled below by switching to a
  // keyframe rather than retransmitting the same bytes forever.
  if (!is_recovered) {
    receive_side_congestion_controller_.OnReceivedPacket(
        rtp_packet_received, MediaType::VIDEO);
  }
  if (RtxEnabled()) {
    std::vector<uint16_t> nack_batch;
    bool request_keyframe_for_nack_overflow = false;
    {
      std::lock_guard<std::mutex> lock(nack_mtx_);
      nack_batch = nack_->OnReceivedPacket(media_packet->SequenceNumber(),
                                           packet_source);
      request_keyframe_for_nack_overflow = nack_->ConsumeKeyFrameRequest();
    }
    SendPreparedNackBatch(std::move(nack_batch));
    if (request_keyframe_for_nack_overflow) {
      RequestKeyFrame();
    }
  }

  if (is_media_padding) {
    return;
  }

  if (payload_type == rtp::H265) {
    std::lock_guard<std::mutex> lock(frame_assembly_mtx_);
    ProcessH265RtpPacket(*media_packet, arrival_time_ms);
  } else if (payload_type == rtp::PAYLOAD_TYPE::AV1) {
    RtpPacketAv1 rtp_packet_av1(std::move(*media_packet));
    if (!rtp_packet_av1.GetFrameHeaderInfo()) {
      LOG_WARN("Invalid AV1 RTP payload at sequence {}",
               rtp_packet_av1.SequenceNumber());
      RequestKeyFrame();
      return;
    }
#ifdef SAVE_RTP_RECV_STREAM
    fwrite((unsigned char*)rtp_packet_av1.Payload(), 1,
           rtp_packet_av1.PayloadSize(), file_rtp_recv_);
#endif
    {
      std::lock_guard<std::mutex> lock(frame_assembly_mtx_);
      ProcessAv1RtpPacket(rtp_packet_av1, arrival_time_ms);
    }
  } else if (payload_type == rtp::PAYLOAD_TYPE::H264) {
    RtpPacketH264 rtp_packet_h264(std::move(*media_packet));
    if (!rtp_packet_h264.GetFrameHeaderInfo()) {
      LOG_WARN("Invalid H264 RTP payload at sequence {}",
               rtp_packet_h264.SequenceNumber());
      RequestKeyFrame();
      return;
    }
#ifdef SAVE_RTP_RECV_STREAM
    fwrite((unsigned char*)rtp_packet_h264.Payload(), 1,
           rtp_packet_h264.PayloadSize(), file_rtp_recv_);
#endif
    {
      std::lock_guard<std::mutex> lock(frame_assembly_mtx_);
      ProcessH264RtpPacket(rtp_packet_h264, arrival_time_ms);
    }
  }
}

void RtpVideoReceiver::ProcessH265RtpPacket(RtpPacket& packet,
                                            int64_t arrival_time_ms) {
  const uint8_t* payload = packet.Payload();
  const size_t size = packet.PayloadSize();
  if (size < 3 || (payload[0] & 0x80) || !(payload[1] & 7)) return;
  const uint8_t type = (payload[0] >> 1) & 63;
  const bool fu = type == 49;
  if (type >= 48 && !fu) return;
  if (fu &&
      (size < 4 || (payload[2] & 63) >= 48 || (payload[2] & 0xc0) == 0xc0))
    return;
  const uint32_t ts = packet.Timestamp();
  const uint16_t seq = packet.SequenceNumber();
  const bool marker = packet.Marker();
  const uint8_t nal_type = fu ? payload[2] & 63 : type;
  TrackPendingFramePacket(ts, seq, nal_type >= 16 && nal_type <= 21,
                          arrival_time_ms);
  {
    auto existing = incomplete_h265_packets_.find(seq);
    if (existing != incomplete_h265_packets_.end()) {
      const uint32_t old_ts = existing->second.Timestamp();
      if (old_ts != ts) {
        auto cnt_it = frame_packet_counts_.find(old_ts);
        if (cnt_it != frame_packet_counts_.end() && --cnt_it->second == 0) {
          frame_packet_counts_.erase(cnt_it);
        }
        ++frame_packet_counts_[ts];
      }
      existing->second = std::move(packet);
    } else {
      incomplete_h265_packets_.emplace(seq, std::move(packet));
      ++frame_packet_counts_[ts];
    }
  }
  if (type == 35) fua_start_sequence_numbers_[ts] = seq;
  if (marker) fua_end_sequence_numbers_[ts] = seq;

  uint16_t start, end;
  uint32_t count;
  if (!GetFrameSequenceRange(ts, "H265", &start, &end, &count)) return;
  {
    auto cnt_it = frame_packet_counts_.find(ts);
    if (cnt_it == frame_packet_counts_.end() || cnt_it->second < count) return;
  }
  // Existence validation doubles as the exact bounds computation: one start
  // code per packet covers every case (each packet begins at most one NAL)
  // and the per-packet 3-byte FU / 2-byte single-NAL header overhead is
  // removed again, so this upper bound never underallocates.
  h265_packet_its_.clear();
  h265_packet_its_.reserve(count);
  size_t capacity = 0;
  for (uint32_t i = 0; i < count; ++i) {
    auto it = incomplete_h265_packets_.find(SequenceNumberAt(start, i));
    if (it == incomplete_h265_packets_.end() || it->second.Timestamp() != ts)
      return;
    capacity += it->second.PayloadSize() + 4;
    h265_packet_its_.push_back(it);
  }

  std::unique_ptr<ReceivedFrame> frame = CreateReceivedFrame(capacity, ts);
  uint8_t* dest = frame->MutableBuffer();
  uint8_t* const storage = dest;
  bool keyframe = false;
  std::optional<uint16_t> open_fu;
  for (auto it : h265_packet_its_) {
    auto& part = it->second;
    const auto* data = part.Payload();
    size_t length = part.PayloadSize();
    const bool fragment = ((data[0] >> 1) & 63) == 49;
    const uint8_t nal = fragment ? data[2] & 63 : (data[0] >> 1) & 63;
    const bool starts_nal = !fragment || (data[2] & 0x80);
    const uint8_t header = (data[0] & 0x81) | (nal << 1);
    const uint16_t identity = (header << 8) | data[1];
    if (starts_nal) {
      if (open_fu) return;
      dest[0] = 0;
      dest[1] = 0;
      dest[2] = 0;
      dest[3] = 1;
      dest[4] = header;
      dest[5] = data[1];
      dest += 6;
      keyframe |= nal >= 16 && nal <= 21;
      if (fragment) open_fu = identity;
    } else if (open_fu != identity) {
      return;
    }
    if (fragment && (data[2] & 0x40)) open_fu.reset();
    const size_t skip = fragment ? 3 : 2;
    std::memcpy(dest, data + skip, length - skip);
    dest += length - skip;
  }
  if (open_fu) return;
  for (auto it : h265_packet_its_)
    incomplete_h265_packets_.erase(it);
  ClearFrameMarkers(ts);
  frame->SetSize(static_cast<size_t>(dest - storage));
  CommitPendingFrame(ts, std::move(frame), keyframe, end, true);
}

void RtpVideoReceiver::ProcessH264RtpPacket(RtpPacketH264& rtp_packet_h264,
                                            int64_t arrival_time_ms) {
  rtp::NAL_UNIT_TYPE nalu_type = rtp_packet_h264.NalUnitType();
  if (rtp::NAL_UNIT_TYPE::NALU == nalu_type) {
    // Byte shape is exactly the legacy output: one synthetic header byte
    // followed by the payload, with NO Annex-B start code. The packetizer
    // wraps Annex-B bytes in a synthetic indicator, so the payload already
    // carries any start codes the encoder emitted; prepending one here
    // would double the picture NAL.
    const size_t payload_size = rtp_packet_h264.PayloadSize();
    std::unique_ptr<ReceivedFrame> received_frame =
        CreateReceivedFrame(payload_size + 1, rtp_packet_h264.Timestamp());
    uint8_t* dest = received_frame->MutableBuffer();
    dest[0] = (rtp_packet_h264.ForbiddenBit() << 7) |
              (rtp_packet_h264.NalRefIdc() << 5) |
              (uint8_t)rtp_packet_h264.NalUnitType();
    std::memcpy(dest + 1, rtp_packet_h264.Payload(), payload_size);
    received_frame->SetSize(payload_size + 1);
    const bool is_keyframe =
        IsH264KeyFrame(received_frame->Buffer(), received_frame->Size());

    CommitPendingFrame(rtp_packet_h264.Timestamp(),
                       std::move(received_frame), is_keyframe,
                       rtp_packet_h264.SequenceNumber(), false);
  } else if (rtp::NAL_UNIT_TYPE::FU_A == nalu_type) {
    const uint16_t seq = rtp_packet_h264.SequenceNumber();
    const uint32_t ts = rtp_packet_h264.Timestamp();
    const bool is_start = rtp_packet_h264.FuAStart();
    const bool is_end = rtp_packet_h264.FuAEnd();
    auto existing = incomplete_h264_frame_list_.find(seq);
    if (existing != incomplete_h264_frame_list_.end()) {
      const uint32_t old_ts = existing->second.Timestamp();
      if (old_ts != ts) {
        auto cnt_it = frame_packet_counts_.find(old_ts);
        if (cnt_it != frame_packet_counts_.end() && --cnt_it->second == 0) {
          frame_packet_counts_.erase(cnt_it);
        }
        ++frame_packet_counts_[ts];
      }
      existing->second = std::move(rtp_packet_h264);
      CheckIsH264FrameCompleted(existing->second, is_start, is_end,
                                arrival_time_ms);
    } else {
      auto [it, _] = incomplete_h264_frame_list_.emplace(
          seq, std::move(rtp_packet_h264));
      ++frame_packet_counts_[ts];
      CheckIsH264FrameCompleted(it->second, is_start, is_end, arrival_time_ms);
    }
  }
}

void RtpVideoReceiver::ProcessAv1RtpPacket(RtpPacketAv1& rtp_packet_av1,
                                           int64_t arrival_time_ms) {
  const uint16_t seq = rtp_packet_av1.SequenceNumber();
  const uint32_t ts = rtp_packet_av1.Timestamp();
  auto existing = incomplete_av1_frame_list_.find(seq);
  if (existing != incomplete_av1_frame_list_.end()) {
    const uint32_t old_ts = existing->second.Timestamp();
    if (old_ts != ts) {
      auto cnt_it = frame_packet_counts_.find(old_ts);
      if (cnt_it != frame_packet_counts_.end() && --cnt_it->second == 0) {
        frame_packet_counts_.erase(cnt_it);
      }
      ++frame_packet_counts_[ts];
    }
    existing->second = std::move(rtp_packet_av1);
    CheckIsAv1FrameCompleted(existing->second, arrival_time_ms);
  } else {
    auto [it, _] =
        incomplete_av1_frame_list_.emplace(seq, std::move(rtp_packet_av1));
    ++frame_packet_counts_[ts];
    CheckIsAv1FrameCompleted(it->second, arrival_time_ms);
  }
}

bool RtpVideoReceiver::CheckIsH264FrameCompleted(RtpPacketH264& rtp_packet_h264,
                                                 bool is_start, bool is_end,
                                                 int64_t arrival_time_ms) {
  uint32_t timestamp = rtp_packet_h264.Timestamp();
  uint16_t seq = rtp_packet_h264.SequenceNumber();
  uint16_t start_seq, end_seq;
  uint32_t packet_count;

  TrackPendingFramePacket(
      timestamp, seq,
      is_start && IsH264KeyFrame(rtp_packet_h264.Payload(),
                                 rtp_packet_h264.PayloadSize()),
      arrival_time_ms);

  if (is_start) {
    fua_start_sequence_numbers_[timestamp] = seq;
  }

  if (is_end) {
    fua_end_sequence_numbers_[timestamp] = seq;
  }

  if (!GetFrameSequenceRange(timestamp, "H264", &start_seq, &end_seq,
                             &packet_count)) {
    return false;
  }
  {
    auto cnt_it = frame_packet_counts_.find(timestamp);
    if (cnt_it == frame_packet_counts_.end() || cnt_it->second < packet_count) {
      return false;
    }
  }

  h264_packet_its_.clear();
  h264_packet_its_.reserve(packet_count);
  size_t complete_frame_size = 1;
  for (uint32_t offset = 0; offset < packet_count; ++offset) {
    const uint16_t sequence_number = SequenceNumberAt(start_seq, offset);
    auto packet_it = incomplete_h264_frame_list_.find(sequence_number);
    if (packet_it == incomplete_h264_frame_list_.end() ||
        packet_it->second.Timestamp() != timestamp) {
      return false;
    }
    complete_frame_size += packet_it->second.PayloadSize();
    h264_packet_its_.push_back(packet_it);
  }

  std::unique_ptr<ReceivedFrame> received_frame =
      CreateReceivedFrame(complete_frame_size, timestamp);
  uint8_t* dest = received_frame->MutableBuffer();
  uint8_t* const storage = dest;

  // Byte shape is exactly the legacy output: one header byte reconstructed
  // from the first fragment's FU indicator/header, then the concatenated
  // fragment payloads, with NO Annex-B start code.
  auto& first_pkt = h264_packet_its_.front()->second;
  *dest++ = (first_pkt.ForbiddenBit() << 7) | (first_pkt.NalRefIdc() << 5) |
            (uint8_t)first_pkt.FuNalUnitType();
  for (auto packet_it : h264_packet_its_) {
    const size_t payload_size = packet_it->second.PayloadSize();
    memcpy(dest, packet_it->second.Payload(), payload_size);
    dest += payload_size;
    incomplete_h264_frame_list_.erase(packet_it);
  }

  received_frame->SetSize(static_cast<size_t>(dest - storage));
  const bool is_keyframe =
      IsH264KeyFrame(received_frame->Buffer(), received_frame->Size());

  ClearFrameMarkers(timestamp);
  CommitPendingFrame(timestamp, std::move(received_frame), is_keyframe,
                     end_seq, true);
  return true;
}

bool RtpVideoReceiver::PopCompleteFrame(uint16_t start_seq, uint16_t end_seq,
                                        uint32_t packet_count,
                                        uint32_t timestamp) {
  size_t complete_frame_size = 1;
  for (uint32_t offset = 0; offset < packet_count; ++offset) {
    const uint16_t seq = SequenceNumberAt(start_seq, offset);
    complete_frame_size +=
        incomplete_h264_frame_list_.find(seq)->second.PayloadSize();
  }

  std::unique_ptr<ReceivedFrame> received_frame =
      CreateReceivedFrame(complete_frame_size, timestamp);
  uint8_t* dest = received_frame->MutableBuffer();
  uint8_t* const storage = dest;

  auto& first_pkt = incomplete_h264_frame_list_.find(start_seq)->second;
  *dest++ = (first_pkt.ForbiddenBit() << 7) | (first_pkt.NalRefIdc() << 5) |
            (uint8_t)first_pkt.FuNalUnitType();
  for (uint32_t offset = 0; offset < packet_count; ++offset) {
    const uint16_t seq = SequenceNumberAt(start_seq, offset);
    auto packet_it = incomplete_h264_frame_list_.find(seq);
    const size_t payload_size = packet_it->second.PayloadSize();
    memcpy(dest, packet_it->second.Payload(), payload_size);
    dest += payload_size;
    incomplete_h264_frame_list_.erase(packet_it);
  }

  received_frame->SetSize(static_cast<size_t>(dest - storage));
  const bool is_keyframe =
      IsH264KeyFrame(received_frame->Buffer(), received_frame->Size());

  ClearFrameMarkers(timestamp);
  CommitPendingFrame(timestamp, std::move(received_frame), is_keyframe,
                     end_seq, true);
  return true;
}

bool RtpVideoReceiver::CheckIsAv1FrameCompleted(RtpPacketAv1& rtp_packet_av1,
                                                int64_t arrival_time_ms) {
  uint32_t timestamp = rtp_packet_av1.Timestamp();
  uint16_t seq = rtp_packet_av1.SequenceNumber();
  uint16_t start_seq, end_seq;
  uint32_t packet_count;

  TrackPendingFramePacket(timestamp, seq, rtp_packet_av1.IsKeyFrame(),
                          arrival_time_ms);

  if (rtp_packet_av1.Av1FrameStart()) {
    fua_start_sequence_numbers_[timestamp] = seq;
  }
  if (rtp_packet_av1.Av1FrameEnd()) {
    fua_end_sequence_numbers_[timestamp] = seq;
  }

  if (!GetFrameSequenceRange(timestamp, "AV1", &start_seq, &end_seq,
                             &packet_count)) {
    return false;
  }
  {
    auto cnt_it = frame_packet_counts_.find(timestamp);
    if (cnt_it == frame_packet_counts_.end() || cnt_it->second < packet_count) {
      return false;
    }
  }

  av1_packet_its_.clear();
  av1_packet_its_.reserve(packet_count);
  size_t complete_frame_size = 0;
  for (uint32_t offset = 0; offset < packet_count; ++offset) {
    const uint16_t sequence_number = SequenceNumberAt(start_seq, offset);
    auto packet_it = incomplete_av1_frame_list_.find(sequence_number);
    if (packet_it == incomplete_av1_frame_list_.end() ||
        packet_it->second.Timestamp() != timestamp) {
      return false;
    }
    complete_frame_size += packet_it->second.PayloadSize();
    av1_packet_its_.push_back(packet_it);
  }
  // Pop complete AV1 frame straight into its single allocation: the
  // existence pass above already proved every packet present, so exactly one
  // payload copy into the final storage happens per packet.
  const bool is_keyframe = av1_packet_its_.front()->second.IsKeyFrame();
  std::unique_ptr<ReceivedFrame> received_frame =
      CreateReceivedFrame(complete_frame_size, timestamp);
  uint8_t* dest = received_frame->MutableBuffer();
  for (auto packet_it : av1_packet_its_) {
    const size_t payload_size = packet_it->second.PayloadSize();
    memcpy(dest, packet_it->second.Payload(), payload_size);
    dest += payload_size;
    incomplete_av1_frame_list_.erase(packet_it);
  }
  received_frame->SetSize(complete_frame_size);

  ClearFrameMarkers(timestamp);
  CommitPendingFrame(timestamp, std::move(received_frame), is_keyframe,
                     end_seq, true);
  return true;
}

void RtpVideoReceiver::SetSendDataFunc(
    std::function<int(const char*, size_t)> data_send_func) {
  data_send_func_ = data_send_func;
}

int RtpVideoReceiver::SendRtcpRR(ReceiverReport& rtcp_rr) {
  if (!data_send_func_) {
    LOG_ERROR("data_send_func_ is nullptr");
    return -1;
  }

  if (data_send_func_((const char*)rtcp_rr.Buffer(), rtcp_rr.Size())) {
    LOG_ERROR("Send RR failed");
    return -1;
  }

  return 0;
}

TimeDelta AtoToTimeDelta(uint16_t receive_info) {
  // receive_info
  // +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
  // |R|ECN|  Arrival time offset    |
  // +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
  const uint16_t ato = receive_info & 0x1FFF;
  if (ato == 0x1FFE) {
    return TimeDelta::PlusInfinity();
  }
  if (ato == 0x1FFF) {
    return TimeDelta::MinusInfinity();
  }
  return TimeDelta::Seconds(ato) / 1024;
}

void RtpVideoReceiver::SendCombinedRtcpPacket(
    std::vector<std::unique_ptr<RtcpPacket>> rtcp_packets) {
  if (!data_send_func_) {
    LOG_ERROR("data_send_func_ is nullptr");
  }

  // LOG_ERROR("Send combined rtcp packet");

  std::lock_guard<std::mutex> lock(rtcp_sender_mtx_);
  for (auto& rtcp_packet : rtcp_packets) {
    rtcp_packet->SetSenderSsrc(ssrc_);
    rtcp_sender_->AppendPacket(*rtcp_packet);
    if (!rtcp_sender_->Send()) {
      LOG_WARN("Failed sending combined RTCP packet");
    }
  }
}

void RtpVideoReceiver::SendRemb(int64_t bitrate_bps,
                                std::vector<uint32_t> ssrcs) {
  if (!active_remb_module_) {
    return;
  }

  // The Add* and Remove* methods above ensure that REMB is disabled on all
  // other modules, because otherwise, they will send REMB with stale info.
  active_remb_module_->SetRemb(bitrate_bps, std::move(ssrcs));
}

void RtpVideoReceiver::ProcessPendingNacks() {
  if (!RtxEnabled() || !nack_) {
    return;
  }

  std::vector<uint16_t> nack_batch;
  {
    std::lock_guard<std::mutex> lock(nack_mtx_);
    nack_batch = nack_->ProcessNacks();
  }
  // Never execute the transport callback while holding NACK state. This keeps
  // packet ingestion and shutdown independent from a slow RTCP send.
  SendPreparedNackBatch(std::move(nack_batch));
}

RtpVideoReceiver::FrameRecoveryTiming
RtpVideoReceiver::GetFrameRecoveryTiming() {
  if (!RtxEnabled()) {
    // Without an RTX stream there is no repair path. Escalate promptly and
    // avoid holding complete newer frames behind an unrecoverable gap.
    return {80, 0, 200};
  }
  std::lock_guard<std::mutex> lock(nack_mtx_);
  if (!nack_ || !nack_->HasRttSample()) {
    // Remote desktop favors a fresh synchronization point over preserving an
    // old damaged frame. The previous two-second recovery window released
    // newer frames in large bursts, inflating decoded FPS while the viewer saw
    // long freezes. Leave enough time for an initial RTX exchange, but request
    // a key frame promptly when no RTT sample is available yet.
    return {200, 100, 600};
  }
  const int64_t rtt_ms = std::max<int64_t>(nack_->RttMs(), 1);
  recovery_rtt_ms_.store(rtt_ms, std::memory_order_relaxed);
  const int64_t soft_deadline_ms =
      video_recovery::SoftFrameRecoveryDeadlineMs(rtt_ms);
  const int64_t soft_fir_confirmation_delay_ms =
      video_recovery::SoftFirConfirmationDelayMs(rtt_ms);
  const int64_t hard_deadline_ms =
      video_recovery::HardFrameRecoveryDeadlineMs(rtt_ms);
  return {soft_deadline_ms, soft_fir_confirmation_delay_ms,
          hard_deadline_ms};
}

void RtpVideoReceiver::OnRttUpdate(int64_t rtt_ms) {
  if (!RtxEnabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(nack_mtx_);
  if (nack_) {
    nack_->UpdateRtt(rtt_ms);
    if (nack_->HasRttSample()) {
      recovery_rtt_ms_.store(std::max<int64_t>(nack_->RttMs(), 1),
                             std::memory_order_relaxed);
    }
  }
}

void RtpVideoReceiver::MaybeLogRecoveryStats(bool force) {
  constexpr int64_t kRecoveryStatsIntervalMs = 5000;
  const int64_t now_ms = clock_->CurrentTime().ms();
  const int64_t interval_ms = now_ms - last_recovery_stats_log_ms_;
  if (!force && interval_ms < kRecoveryStatsIntervalMs) {
    return;
  }
  last_recovery_stats_log_ms_ = now_ms;
  {
    std::lock_guard<std::mutex> lock(fec_mtx_);
    if (fec_receiver_) {
      const auto& fec = fec_receiver_->Stats();
      LOG_DEBUG(
          "FEC receive: channel={} source={} repair={} recovered={} expired={} "
          "rejected={} codec_errors={}",
          log_context_, fec.source_packets, fec.repair_packets,
          fec.recovered_packets, fec.expired_blocks, fec.rejected_packets,
          fec.codec_errors);
    }
  }

  const auto take = [](std::atomic<uint64_t>& counter) {
    return counter.exchange(0, std::memory_order_relaxed);
  };
  const uint64_t completed_frames = take(recovery_completed_frames_);
  const uint64_t discarded_frames = take(recovery_discarded_frames_);
  const uint64_t soft_stalls = take(recovery_soft_stalls_);
  const uint64_t hard_timeouts = take(recovery_hard_timeouts_);
  const uint64_t admission_stalls = take(recovery_admission_stalls_);
  const uint64_t obsolete_packets = take(recovery_obsolete_packets_);
  const uint64_t accepted_rtx_packets =
      take(recovery_accepted_rtx_packets_);
  const uint64_t late_rtx_packets = take(recovery_late_rtx_packets_);
  const uint64_t fir_sent = take(recovery_fir_sent_);
  const uint64_t fir_suppressed = take(recovery_fir_suppressed_);
  const uint64_t fir_failed = take(recovery_fir_failed_);
  const uint64_t soft_fir_sent = take(recovery_soft_fir_sent_);
  const uint64_t soft_fir_avoided = take(recovery_soft_fir_avoided_);
  const uint64_t soft_fir_repaired = take(recovery_soft_fir_repaired_);
  const uint64_t soft_fir_repair_total_ms =
      take(recovery_soft_fir_repair_total_ms_);
  const uint64_t soft_fir_repair_max_ms =
      take(recovery_soft_fir_repair_max_ms_);
  const int64_t soft_fir_repair_avg_ms = soft_fir_repaired != 0
      ? static_cast<int64_t>(soft_fir_repair_total_ms / soft_fir_repaired)
      : -1;
  const uint64_t fir_responses = take(recovery_fir_responses_);
  const uint64_t fir_response_total_ms =
      take(recovery_fir_response_total_ms_);
  const uint64_t fir_response_max_ms =
      take(recovery_fir_response_max_ms_);
  const int64_t fir_response_avg_ms =
      fir_responses != 0
          ? static_cast<int64_t>(fir_response_total_ms / fir_responses)
          : -1;

  const bool has_recovery_activity =
      discarded_frames != 0 || soft_stalls != 0 || hard_timeouts != 0 ||
      obsolete_packets != 0 || accepted_rtx_packets != 0 || fir_sent != 0 ||
      fir_suppressed != 0 || fir_failed != 0 || soft_fir_sent != 0 ||
      soft_fir_avoided != 0 || soft_fir_repaired != 0 || fir_responses != 0 ||
      admission_stalls != 0;
  if (!has_recovery_activity) {
    return;
  }

  const FrameRecoveryTiming recovery_timing = GetFrameRecoveryTiming();
  int64_t rtt_ms = -1;
  {
    std::lock_guard<std::mutex> lock(nack_mtx_);
    if (nack_ && nack_->HasRttSample()) {
      rtt_ms = nack_->RttMs();
    }
  }

  if (hard_timeouts != 0) {
    LOG_WARN(
        "Video recovery degraded: channel={} media_ssrc={} interval_ms={} "
        "rtt_ms={} soft_deadline_ms={} soft_fir_delay_ms={} "
        "hard_deadline_ms={} completed_frames={} "
        "discarded_frames={} soft_stalls={} hard_timeouts={} "
        "obsolete_packets={} accepted_rtx_packets={} late_rtx_packets={} "
        "fir_pending={} fir_sent={} fir_suppressed={} fir_failed={} "
        "soft_fir_sent={} soft_fir_avoided={} soft_fir_repaired={} "
        "soft_fir_repair_avg_ms={} soft_fir_repair_max_ms={} "
        "fir_response_count={} fir_response_avg_ms={} fir_response_max_ms={} "
        "admission_stalls={}",
        log_context_, remote_ssrc_.load(), interval_ms, rtt_ms,
        recovery_timing.soft_deadline_ms,
        recovery_timing.soft_fir_confirmation_delay_ms,
        recovery_timing.hard_deadline_ms, completed_frames,
        discarded_frames, soft_stalls, hard_timeouts, obsolete_packets,
        accepted_rtx_packets, late_rtx_packets,
        keyframe_request_pending_.load(std::memory_order_relaxed), fir_sent,
        fir_suppressed, fir_failed, soft_fir_sent, soft_fir_avoided,
        soft_fir_repaired, soft_fir_repair_avg_ms, soft_fir_repair_max_ms,
        fir_responses, fir_response_avg_ms, fir_response_max_ms,
        admission_stalls);
  } else {
    LOG_DEBUG(
        "Video recovery activity: channel={} media_ssrc={} interval_ms={} "
        "rtt_ms={} soft_deadline_ms={} soft_fir_delay_ms={} "
        "hard_deadline_ms={} completed_frames={} "
        "discarded_frames={} soft_stalls={} hard_timeouts={} "
        "obsolete_packets={} accepted_rtx_packets={} late_rtx_packets={} "
        "fir_pending={} fir_sent={} fir_suppressed={} fir_failed={} "
        "soft_fir_sent={} soft_fir_avoided={} soft_fir_repaired={} "
        "soft_fir_repair_avg_ms={} soft_fir_repair_max_ms={} "
        "fir_response_count={} fir_response_avg_ms={} fir_response_max_ms={} "
        "admission_stalls={}",
        log_context_, remote_ssrc_.load(), interval_ms, rtt_ms,
        recovery_timing.soft_deadline_ms,
        recovery_timing.soft_fir_confirmation_delay_ms,
        recovery_timing.hard_deadline_ms, completed_frames,
        discarded_frames, soft_stalls, hard_timeouts, obsolete_packets,
        accepted_rtx_packets, late_rtx_packets,
        keyframe_request_pending_.load(std::memory_order_relaxed), fir_sent,
        fir_suppressed, fir_failed, soft_fir_sent, soft_fir_avoided,
        soft_fir_repaired, soft_fir_repair_avg_ms, soft_fir_repair_max_ms,
        fir_responses, fir_response_avg_ms, fir_response_max_ms,
        admission_stalls);
  }
}

bool RtpVideoReceiver::IsReceivingKeyFrame() {
  const int64_t now_ms = clock_->CurrentTime().ms();
  const auto timing = GetFrameRecoveryTiming();
  std::lock_guard<std::mutex> lock(pending_frames_mtx_);
  for (const auto& [_, frame] : pending_frames_) {
    if (frame.is_keyframe &&
        (frame.is_complete ||
         (now_ms - frame.arrival_time <= kMaxFrameAssemblyMs &&
          now_ms - frame.last_progress_time <= timing.soft_deadline_ms)))
      return true;
  }
  return false;
}

void RtpVideoReceiver::MaybeRetryKeyFrameRequest() {
  const int64_t now_ms = clock_->CurrentTime().ms();
  bool awaiting_keyframe = false;
  {
    std::lock_guard<std::mutex> lock(pending_frames_mtx_);
    awaiting_keyframe = awaiting_keyframe_;
  }
  if (!awaiting_keyframe) {
    return;
  }

  if (now_ms >=
      next_keyframe_request_ms_.load(std::memory_order_relaxed)) {
    SendKeyFrameRequest(false);
  }
}

void RtpVideoReceiver::OnCompleteRecoveryFrame(uint32_t timestamp,
                                              bool is_keyframe,
                                              int64_t now_ms,
                                              uint64_t request_generation) {
  if (!keyframe_request_pending_.load(std::memory_order_acquire) &&
      !keyframe_request_in_flight_.load(std::memory_order_acquire)) {
    return;
  }
  std::lock_guard<std::mutex> lock(rtcp_sender_mtx_);
  std::lock_guard<std::mutex> pending_lock(pending_frames_mtx_);
  if (is_keyframe && !awaiting_keyframe_ &&
      request_generation ==
          keyframe_request_generation_.load(std::memory_order_relaxed) &&
      now_ms >= last_keyframe_request_ms_ &&
      (!keyframe_request_timestamp_floor_ ||
       !webrtc::AheadOf(*keyframe_request_timestamp_floor_, timestamp))) {
    keyframe_request_in_flight_.store(false, std::memory_order_release);
  }
  if (!keyframe_request_pending_.load(std::memory_order_relaxed)) return;
  const int64_t request_started_ms =
      keyframe_request_started_ms_.load(std::memory_order_relaxed);
  // Process clears awaiting_keyframe_ while accepting a synchronization
  // frame. A new explicit request may have re-entered that state before this
  // completion gets the send lock, even within the same clock millisecond.
  // An older keyframe also cannot close a newer soft frame's recovery event.
  if (awaiting_keyframe_ || now_ms < request_started_ms ||
      (soft_keyframe_request_timestamp_ &&
       webrtc::AheadOf(*soft_keyframe_request_timestamp_, timestamp)) ||
      (!is_keyframe && soft_keyframe_request_timestamp_ != timestamp)) {
    return;
  }
  if (!keyframe_request_pending_.exchange(false,
                                           std::memory_order_acq_rel)) {
    return;
  }
  keyframe_request_started_ms_.store(0, std::memory_order_relaxed);
  soft_keyframe_request_timestamp_.reset();
  // Keep the FIR send cooldown. Finishing a soft repair must not cause another
  // request merely to tidy up an already healthy decoder reference chain.

  const uint64_t response_ms =
      static_cast<uint64_t>(now_ms - request_started_ms);
  auto& completed = is_keyframe ? recovery_fir_responses_
                               : recovery_soft_fir_repaired_;
  auto& total_ms = is_keyframe ? recovery_fir_response_total_ms_
                              : recovery_soft_fir_repair_total_ms_;
  auto& max_ms = is_keyframe ? recovery_fir_response_max_ms_
                            : recovery_soft_fir_repair_max_ms_;
  completed.fetch_add(1, std::memory_order_relaxed);
  total_ms.fetch_add(response_ms, std::memory_order_relaxed);
  uint64_t previous_max = max_ms.load(std::memory_order_relaxed);
  while (previous_max < response_ms &&
         !max_ms.compare_exchange_weak(
             previous_max, response_ms, std::memory_order_relaxed)) {
  }
  LOG_DEBUG("Video recovery completed: channel={} outcome={} "
            "first_fir_age_ms={} last_fir_age_ms={}",
            log_context_, is_keyframe ? "keyframe" : "repaired_without_keyframe",
            response_ms, now_ms - last_keyframe_request_ms_);
}

void RtpVideoReceiver::DropFrameAssembly(uint32_t timestamp) {
  std::lock_guard<std::mutex> lock(frame_assembly_mtx_);
  ClearFrameMarkers(timestamp);

  for (auto it = incomplete_h264_frame_list_.begin();
       it != incomplete_h264_frame_list_.end();) {
    if (it->second.Timestamp() == timestamp) {
      it = incomplete_h264_frame_list_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = incomplete_h265_packets_.begin(); it != incomplete_h265_packets_.end();) {
    if (it->second.Timestamp() == timestamp) it = incomplete_h265_packets_.erase(it);
    else ++it;
  }
  for (auto it = incomplete_av1_frame_list_.begin();
       it != incomplete_av1_frame_list_.end();) {
    if (it->second.Timestamp() == timestamp) {
      it = incomplete_av1_frame_list_.erase(it);
    } else {
      ++it;
    }
  }
}

bool RtpVideoReceiver::IsFrameTimestampObsolete(uint32_t timestamp) {
  std::lock_guard<std::mutex> lock(pending_frames_mtx_);
  const bool already_completed =
      last_complete_frame_ts_.has_value() &&
      !webrtc::AheadOf(timestamp, *last_complete_frame_ts_);
  const bool already_discarded =
      last_discarded_frame_ts_.has_value() &&
      !webrtc::AheadOf(timestamp, *last_discarded_frame_ts_);
  return already_completed || already_discarded;
}

void RtpVideoReceiver::MarkFrameDiscardedLocked(uint32_t timestamp) {
  if (!last_discarded_frame_ts_.has_value() ||
      webrtc::AheadOf(timestamp, *last_discarded_frame_ts_)) {
    last_discarded_frame_ts_ = timestamp;
  }
}

bool RtpVideoReceiver::AdmitPlayoutFrame(const ReceivedFrame& frame) {
  std::lock_guard lock(pending_frames_mtx_);
  return !frame_admission_ || frame_admission_(frame.IsKeyFrame());
}

void RtpVideoReceiver::DeliverPlayoutFrame(std::unique_ptr<ReceivedFrame> frame) {
  if (!on_receive_complete_frame_) return;
  if (frame->IsKeyFrame()) {
    // A new sync point supersedes leading deltas that missed their slot. It
    // can still take the timed-out IDR recovery slot if callbacks stopped.
    while (!deferred_playout_.empty() && !deferred_playout_.front()->IsKeyFrame())
      deferred_playout_.pop_front();
  }
  if (deferred_playout_.empty() && AdmitPlayoutFrame(*frame)) {
    DispatchCompleteFrame(std::move(frame));
  } else {
    deferred_playout_.push_back(std::move(frame));
  }
}

void RtpVideoReceiver::DispatchCompleteFrame(
    std::unique_ptr<ReceivedFrame> frame) {
  if (!on_receive_complete_frame_ || !frame) return;
  const int64_t now_us = system_clock_ ? system_clock_->CurrentTimeUs() : 0;
  if (now_us > 0) {
    frame->SetDecodeStartTimestamp(
        std::max(frame->ReceivedTimestamp(), now_us));
  } else {
    frame->SetDecodeStartTimestamp(frame->ReceivedTimestamp());
  }
  const int64_t submitted_ms = clock_->CurrentTime().ms();
  if (first_decode_submission_ms_ < 0 ||
      (frame->IsKeyFrame() && submitted_ms - last_decode_submission_ms_ >= 32)) {
    // A recovery IDR after a gap also has to restart the output pipeline.
    first_decode_submission_ms_ = submitted_ms;
  }
  last_decode_submission_ms_ = submitted_ms;
  // Pump can release several previously queued pictures in one pass.
  if (previous_skipped_) frame->SetSkipPresentation(false);
  previous_skipped_ = frame->SkipPresentation();
  on_receive_complete_frame_(std::move(frame));
}

bool RtpVideoReceiver::Process() {
  {
    std::lock_guard<std::mutex> lock(fec_mtx_);
    if (fec_receiver_) fec_receiver_->Expire(clock_->CurrentTime().ms());
  }
  if (!is_running_.load()) {
    return false;
  }

  // Apply a pending per-connection gap-compensation switch here, on the sole
  // owner of the playout buffer. A disable also re-times frames already queued
  // under the old reserve; Pump below then releases them in decode order.
  const int gap_compensation_request =
      video_gap_compensation_request_.load(std::memory_order_relaxed);
  if (gap_compensation_request != applied_video_gap_compensation_) {
    applied_video_gap_compensation_ = gap_compensation_request;
    playout_buffer_.SetGapCompensationEnabled(gap_compensation_request != 0);
  }
  const int relay_path_request =
      relay_path_request_.load(std::memory_order_relaxed);
  const int max_frame_rate_request =
      max_frame_rate_request_.load(std::memory_order_relaxed);
  if ((relay_path_request >= 0 && relay_path_request != applied_relay_path_) ||
      (max_frame_rate_request > 0 &&
       max_frame_rate_request != applied_max_frame_rate_)) {
    if (relay_path_request >= 0) {
      applied_relay_path_ = relay_path_request;
    }
    if (max_frame_rate_request > 0) {
      applied_max_frame_rate_ = max_frame_rate_request;
    }
    if (applied_relay_path_ >= 0 && !env_pin_playout_max_target_) {
      // Interactive direct P2P/LAN caps playout delay to one frame interval
      // (16 ms at <=60 fps, 8 ms at 120 fps, 6 ms at 144 fps) while TURN
      // relay retains full 120 ms jitter headroom.
      constexpr int kRelayPlayoutMaxTargetMs = 120;
      playout_buffer_.SetMaxTargetDelayMs(
          applied_relay_path_ == 0
              ? VideoPlayoutBuffer::DirectPathMaxTargetMs(
                    applied_max_frame_rate_)
              : kRelayPlayoutMaxTargetMs);
    }
  }

  ProcessPendingNacks();
  MaybeLogRecoveryStats();
  MaybeRetryKeyFrameRequest();

  const bool direct = applied_relay_path_ == 0;
  bool starting = false;
  bool draining = false;
#if defined(__APPLE__) && TARGET_OS_OSX
  // A cold VideoToolbox setup can occupy the first output reservations
  // longer than the ordinary direct admission budget. Preserve references
  // through startup without delaying delivery or changing the jitter target.
  const int64_t check_ms = clock_->CurrentTime().ms();
  starting = first_decode_submission_ms_ < 0 ||
             check_ms - first_decode_submission_ms_ < 200;
  draining = last_decode_submission_ms_ >= 0 && check_ms - last_decode_submission_ms_ <=
             2 * VideoPlayoutBuffer::DirectPathMaxTargetMs(applied_max_frame_rate_);
#endif
  const auto admission_budget = VideoPlayoutBuffer::AdmissionBudgetMs(
      applied_max_frame_rate_, direct, starting, draining);
  while (!deferred_playout_.empty() && AdmitPlayoutFrame(*deferred_playout_.front())) {
    auto frame = std::move(deferred_playout_.front());
    deferred_playout_.pop_front();
    if (direct && !deferred_playout_.empty()) {
      const auto age_ms = (system_clock_->CurrentTimeUs() - frame->ReceivedTimestamp()) / 1000;
      frame->SetSkipPresentation(VideoPlayoutBuffer::SkipLatePresentation(
          applied_max_frame_rate_, age_ms - playout_buffer_.TargetDelayMs(),
          frame->IsKeyFrame(), true, previous_skipped_));
    }
    DispatchCompleteFrame(std::move(frame));
  }
  if (deferred_playout_.size() > 2 && !deferred_playout_.front()->IsKeyFrame()) {
    const int64_t now_us = system_clock_ ? system_clock_->CurrentTimeUs() : 0;
    const int64_t oldest_us = deferred_playout_.front()->ReceivedTimestamp();
    const int64_t max_backlog_ms =
        admission_budget + std::max(0, playout_buffer_.TargetDelayMs());
    if (now_us > 0 && oldest_us > 0 &&
        (now_us - oldest_us) > max_backlog_ms * 1000) {
      size_t dropped = 0;
      while (!deferred_playout_.empty() &&
             !deferred_playout_.front()->IsKeyFrame()) {
        deferred_playout_.pop_front();
        ++dropped;
      }
      if (dropped > 0) {
        if (deferred_playout_.empty()) {
          dropped += playout_buffer_.DiscardLeadingDeltas();
        }
        recovery_discarded_frames_.fetch_add(dropped, std::memory_order_relaxed);
        const bool need_keyframe =
            deferred_playout_.empty() && playout_buffer_.BufferedCount() == 0;
        if (need_keyframe) {
          {
            std::lock_guard<std::mutex> pending_lock(pending_frames_mtx_);
            awaiting_keyframe_ = true;
          }
          SendKeyFrameRequest(false);
        }
      }
    }
  }

  const FrameRecoveryTiming recovery_timing = GetFrameRecoveryTiming();
  while (true) {
    std::unique_ptr<ReceivedFrame> completed_frame;
    uint32_t dropped_timestamp = 0;
    bool dropped_frame = false;
    bool recovery_timed_out = false;
    std::optional<FailedKeyFrame> failed_keyframe;
    bool soft_stall_started = false;
    bool request_soft_fir = false;
    bool completed_keyframe = false;
    uint32_t recovery_timestamp = 0;
    uint64_t recovery_request_generation = 0;
    bool soft_fir_avoided = false;
    const int64_t now_ms = clock_->CurrentTime().ms();

    {
      // Always acquire NACK state before pending-frame state. Packet ingestion
      // never holds these locks in the opposite order.
      std::lock_guard<std::mutex> nack_lock(nack_mtx_);
      std::lock_guard<std::mutex> pending_lock(pending_frames_mtx_);
      if (pending_frames_.empty()) {
        break;
      }
      auto it = pending_frames_.begin();
      recovery_timestamp = it->first;
      recovery_request_generation = it->second.request_generation;
      const int64_t frame_age_ms = now_ms - it->second.arrival_time;
      const auto missing_since =
          nack_ ? nack_->FirstMissingTime(it->second.last_sequence_number)
                : std::nullopt;
      const bool has_blocking_nacks = missing_since.has_value();
      // Separate packet serialization from loss repair. A gap discovered late
      // in a large frame still gets an RTT-based repair window. Forward
      // progress and promotion to the head of the queue never restart it.
      const int64_t recovery_age_ms =
          missing_since
              ? now_ms - missing_since->ms()
              : (!it->second.is_complete
                     ? now_ms - it->second.last_progress_time
                     : frame_age_ms);
      const bool is_older_than_decoded_frame =
          last_complete_frame_ts_.has_value() &&
          !webrtc::AheadOf(it->first, *last_complete_frame_ts_);
      const int64_t now_us = system_clock_ ? system_clock_->CurrentTimeUs() : 0;
      const int64_t completed_us =
          (it->second.is_complete && it->second.frame)
              ? it->second.frame->ReceivedTimestamp()
              : 0;
      const int64_t completed_age_ms =
          (now_us > 0 && completed_us > 0 && now_us > completed_us)
              ? (now_us - completed_us) / 1000
              : 0;
      const bool complete_delta_backlog_exceeded =
          it->second.is_complete && !it->second.is_keyframe &&
          !has_blocking_nacks && pending_frames_.size() > 2 &&
          completed_age_ms > admission_budget;
      bool newer_complete_keyframe_available = false;
      if ((!it->second.is_complete || has_blocking_nacks || awaiting_keyframe_ ||
           it->second.admission_blocked_since_ms.has_value() ||
           complete_delta_backlog_exceeded) &&
          !(it->second.is_complete && it->second.is_keyframe)) {
        for (auto keyframe_it = std::next(it);
             keyframe_it != pending_frames_.end(); ++keyframe_it) {
          if (keyframe_it->second.is_complete &&
              keyframe_it->second.is_keyframe) {
            newer_complete_keyframe_available = true;
            break;
          }
        }
      }

      if (is_older_than_decoded_frame) {
        dropped_timestamp = it->first;
        dropped_frame = true;
        pending_frames_.erase(it);
      } else if (newer_complete_keyframe_available) {
        // A complete synchronization point is already available. Do not let
        // an older incomplete or admission-stalled delta frame hold it back.
        awaiting_keyframe_ = true;
        dropped_timestamp = it->first;
        dropped_frame = true;
        MarkFrameDiscardedLocked(dropped_timestamp);
        pending_frames_.erase(it);
      } else if (it->second.is_complete && awaiting_keyframe_ &&
                 !it->second.is_keyframe) {
        // An incomplete frame may still be missing its IDR header. Preserve
        // that repair opportunity; only discard known complete deltas here.
        dropped_timestamp = it->first;
        dropped_frame = true;
        if (nack_ && it->second.last_sequence_number)
          nack_->ClearUpTo(*it->second.last_sequence_number);
        MarkFrameDiscardedLocked(dropped_timestamp);
        pending_frames_.erase(it);
      } else if (it->second.is_complete &&
                 (!has_blocking_nacks || it->second.is_keyframe) &&
                 (it->second.is_keyframe ||
                  (frame_age_ms <= kMaxFrameAssemblyMs &&
                   !complete_delta_backlog_exceeded))) {
        if (frame_admission_ && !frame_admission_(it->second.is_keyframe)) {
          recovery_admission_stalls_.fetch_add(1, std::memory_order_relaxed);
          auto& since = it->second.admission_blocked_since_ms;
          if (!since) since = now_ms;
          if (!it->second.is_keyframe) break;
          // A complete IDR can recover a stalled decoder when its output
          // timeout expires. Start its wait at the first admission refusal.
          if (now_ms - *since < video_recovery::kDecodeOutputTimeoutMs) break;
          recovery_timed_out = true;
        } else {
          // Assembly verified all packets in this access unit. Missing older
          // sequence numbers cannot block an independently decodable frame.
          if (it->second.is_keyframe && nack_ && it->second.last_sequence_number) {
            nack_->ClearUpTo(*it->second.last_sequence_number);
          }
          awaiting_keyframe_ = false;
          soft_fir_avoided = it->second.recovery_escalated &&
                             !it->second.soft_fir_requested;
          last_complete_frame_ts_ = it->first;
          completed_keyframe = it->second.is_keyframe;
          completed_frame = std::move(it->second.frame);
          const auto next = std::next(it);
          if (direct && !has_blocking_nacks) {
            completed_frame->SetSkipPresentation(VideoPlayoutBuffer::SkipLatePresentation(
                applied_max_frame_rate_, completed_age_ms, completed_keyframe,
                next != pending_frames_.end() && next->second.is_complete, previous_skipped_));
          }
          pending_frames_.erase(it);
        }
      } else if (complete_delta_backlog_exceeded ||
                 frame_age_ms > kMaxFrameAssemblyMs ||
                 recovery_age_ms > recovery_timing.hard_deadline_ms) {
        recovery_timed_out = true;
      } else if (!it->second.recovery_escalated &&
                 recovery_age_ms > recovery_timing.soft_deadline_ms) {
        // Treat the soft deadline as a warning first. A short confirmation
        // window gives the aggressive NACK schedule one more chance to finish
        // without paying for an unnecessary full key frame.
        it->second.recovery_escalated = true;
        soft_stall_started = true;
      } else if (it->second.recovery_escalated &&
                 !it->second.soft_fir_requested &&
                 recovery_age_ms >
                     recovery_timing.soft_deadline_ms +
                         recovery_timing.soft_fir_confirmation_delay_ms) {
        it->second.soft_fir_requested = true;
        request_soft_fir = true;
        LOG_DEBUG("Video frame recovery FIR: channel={} timestamp={} "
                  "keyframe={} frame_age_ms={} recovery_age_ms={} missing={}",
                  log_context_, it->first, it->second.is_keyframe, frame_age_ms,
                  recovery_age_ms, has_blocking_nacks);
      } else {
        break;
      }

      if (recovery_timed_out) {
        if (it->second.is_keyframe) {
          failed_keyframe = FailedKeyFrame{it->second.arrival_time,
                                          it->second.request_generation,
                                          it->first};
        }
        dropped_timestamp = it->first;
        dropped_frame = true;
        LOG_DEBUG("Video frame recovery timeout: channel={} timestamp={} "
                  "keyframe={} frame_age_ms={} recovery_age_ms={} missing={}",
                  log_context_, it->first, it->second.is_keyframe, frame_age_ms,
                  recovery_age_ms, has_blocking_nacks);
        awaiting_keyframe_ = true;
        if (nack_ && it->second.last_sequence_number.has_value()) {
          // Only abandon losses that can affect this frame. Newer frames,
          // especially an in-flight keyframe, retain their retransmission
          // state.
          nack_->ClearUpTo(*it->second.last_sequence_number);
        }
        pending_frames_.erase(it);
        // A hard timeout is an explicit decision to abandon this timestamp.
        // Remember it before releasing the lock so late fragments cannot
        // recreate the same pending frame and time out a second time.
        MarkFrameDiscardedLocked(dropped_timestamp);
      }
    }

    if (dropped_frame) {
      recovery_discarded_frames_.fetch_add(1, std::memory_order_relaxed);
      DropFrameAssembly(dropped_timestamp);
    }

    if (soft_fir_avoided) {
      recovery_soft_fir_avoided_.fetch_add(1,
                                            std::memory_order_relaxed);
    }

    if (recovery_timed_out) {
      recovery_hard_timeouts_.fetch_add(1, std::memory_order_relaxed);
      if (failed_keyframe ||
          now_ms >=
              next_keyframe_request_ms_.load(std::memory_order_relaxed)) {
        SendKeyFrameRequest(false, failed_keyframe);
      }
      break;
    }

    if (soft_stall_started) {
      recovery_soft_stalls_.fetch_add(1, std::memory_order_relaxed);
      break;
    }

    if (request_soft_fir) {
      if (now_ms >=
          next_keyframe_request_ms_.load(std::memory_order_relaxed)) {
        if (SendKeyFrameRequest(false, std::nullopt, recovery_timestamp)) {
          recovery_soft_fir_sent_.fetch_add(1,
                                             std::memory_order_relaxed);
        }
      }
      break;
    }

    if (dropped_frame) {
      continue;
    }

    if (completed_frame) {
      if (trace_frame_gaps_) {
        const int64_t assembly_us = completed_frame->ReceivedTimestamp();
        if (last_ready_ms_ >= 0 && now_ms - last_ready_ms_ >= 45) {
          const int32_t ticks = static_cast<int32_t>(recovery_timestamp - last_ready_rtp_);
          LOG_INFO("Video delivery gap: stream={} source_ms={:.2f} assembly_ms={:.2f} "
                   "ready_ms={} assembly_to_ready_ms={:.2f} keyframe={} target_ms={}",
                   log_context_, ticks / 90.0, (assembly_us - last_assembly_us_) / 1000.0,
                   now_ms - last_ready_ms_,
                   (system_clock_->CurrentTimeUs() - assembly_us) / 1000.0,
                   completed_keyframe, playout_buffer_.TargetDelayMs());
        }
        last_ready_ms_ = now_ms;
        last_assembly_us_ = assembly_us;
        last_ready_rtp_ = recovery_timestamp;
      }
      OnCompleteRecoveryFrame(recovery_timestamp, completed_keyframe, now_ms,
                              recovery_request_generation);
      recovery_completed_frames_.fetch_add(1, std::memory_order_relaxed);
      completed_frame->SetKeyFrame(completed_keyframe);
      if (video_jitter_buffer_disabled_.load(std::memory_order_relaxed)) {
        // Legacy behaviour: deliver the instant the frame completes.
        if (!deferred_playout_.empty()) {
          DeliverPlayoutFrame(std::move(completed_frame));
        } else if (on_receive_complete_frame_) {
          DispatchCompleteFrame(std::move(completed_frame));
        }
      } else {
        // Assembly and decoder admission can be separated by a repair or a
        // decode slot. Only the assembly time is a network arrival sample.
        const auto completed_ms = webrtc::Timestamp::Micros(
            completed_frame->ReceivedTimestamp()).ms();
        playout_buffer_.Insert(recovery_timestamp, completed_keyframe, completed_ms,
                               std::move(completed_frame), now_ms);
        playout_buffer_.Pump(now_ms, [this](std::unique_ptr<ReceivedFrame> f) {
          DeliverPlayoutFrame(std::move(f));
        });
      }
    }
  }
  // Loss handling stops assembly for this pass, not the playout of frames
  // that completed earlier and are already waiting for their deadlines.
  // Playout upkeep, once per pass rather than per extracted frame:
  //   1. Feed the latest smoothed network-jitter estimate into the buffer so
  //      its target delay tracks current conditions, and publish the target
  //      for the network-stats reader.
  //   2. Release any buffered frame whose playout deadline passed this tick.
  //      This is the path that drains the buffer when frames are held but no
  //      new frame completes in a given pass — without it a held frame could
  //      only ever be released by the arrival of a later frame.
  if (!video_jitter_buffer_disabled_.load(std::memory_order_relaxed)) {
    const int64_t tick_ms = clock_->CurrentTime().ms();
    playout_buffer_.SetSmoothedJitterMs(SmoothedJitterMs());
    playout_target_delay_ms_.store(playout_buffer_.TargetDelayMs(),
                                   std::memory_order_relaxed);
    playout_buffer_.Pump(tick_ms, [this](std::unique_ptr<ReceivedFrame> f) {
      DeliverPlayoutFrame(std::move(f));
    });
  }
  return true;
}

void RtpVideoReceiver::ReviseFrequencyAndJitter(int payload_type_frequency) {
  if (payload_type_frequency == last_payload_type_frequency_) {
    return;
  }

  if (payload_type_frequency != 0) {
    if (last_payload_type_frequency_ != 0) {
      // Value in "jitter_q4_" variable is a number of samples.
      // I.e. jitter = timestamp (s) * frequency (Hz).
      // Since the frequency has changed we have to update the number of
      // samples accordingly. The new value should rely on a new frequency.

      // If we don't do such procedure we end up with the number of samples
      // that cannot be converted into TimeDelta correctly (i.e. jitter =
      // jitter_q4_ >> 4 / payload_type_frequency). In such case, the number
      // of samples has a "mix".

      // Doing so we pretend that everything prior and including the current
      // packet were computed on packet's frequency.
      jitter_q4_ = static_cast<int>(static_cast<uint64_t>(jitter_q4_) *
                                    payload_type_frequency /
                                    last_payload_type_frequency_);
    }
    // If last_payload_type_frequency_ is not present, the jitter_q4_
    // variable has its initial value.

    // Keep last_payload_type_frequency_ up to date and non-zero (set).
    last_payload_type_frequency_ = payload_type_frequency;
  }
}

double RtpVideoReceiver::SmoothedJitterMs() {
  // jitter_ is the RFC 3550 smoothed interarrival jitter in 90 kHz RTP
  // timestamp units (jitter_q4_ >> 4). Convert to milliseconds. Reading under
  // receiver_stats_mtx_ matches the writer (InsertMediaPacket) and the other
  // reader (SendRR).
  std::lock_guard<std::mutex> stats_lock(receiver_stats_mtx_);
  return static_cast<double>(jitter_) * 1000.0 / 90000.0;
}

int64_t RtpVideoReceiver::ProcessDelayHintMs() const {
  if (video_jitter_buffer_disabled_.load(std::memory_order_relaxed)) {
    return -1;
  }
  // Milliseconds until the next buffered frame's playout deadline, or -1 when
  // nothing is held. Read of the buffer is safe here: the hint is only ever
  // consulted on this same process thread, which is also the only writer.
  const int64_t now_ms = clock_->CurrentTime().ms();
  return playout_buffer_.MsUntilNextPlayout(now_ms);
}

void RtpVideoReceiver::SendRR() {
  const uint32_t now =
      SystemClock::CompactNtp(system_clock_->CurrentNtpTime());
  ReceiverReport rtcp_rr;
  RtcpReportBlock report;

  {
    std::lock_guard<std::mutex> stats_lock(receiver_stats_mtx_);

    // Calculate fraction lost.
    int64_t exp_since_last =
        extended_high_seq_num_ - last_extended_high_seq_num_;
    int32_t lost_since_last = cumulative_loss_ - last_report_cumulative_loss_;
    if (exp_since_last > 0 && lost_since_last > 0) {
      // Scale 0 to 255, where 255 is 100% loss.
      fraction_lost_ = 255 * lost_since_last / exp_since_last;
    } else {
      fraction_lost_ = 0;
    }

    cumulative_lost_ = cumulative_loss_ + cumulative_loss_rtcp_offset_;
    if (cumulative_lost_ < 0) {
      // Clamp to zero. Work around to accommodate for senders that misbehave
      // with negative cumulative loss.
      cumulative_lost_ = 0;
      cumulative_loss_rtcp_offset_ = -cumulative_loss_;
    }
    if (cumulative_lost_ > 0x7fffff) {
      // Packets lost is a 24 bit signed field, and thus should be clamped, as
      // described in RFC 3550 appendix A.3.
      cumulative_lost_ = 0x7fffff;
    }

    const uint32_t delay_since_last_sr =
        last_remote_ntp_timestamp != 0
            ? now - last_arrival_ntp_timestamp
            : 0;

    report.SetMediaSsrc(remote_ssrc_.load());
    report.SetFractionLost(fraction_lost_);
    report.SetCumulativeLost(cumulative_lost_);
    report.SetExtHighestSeqNum(extended_high_seq_num_);
    report.SetJitter(jitter_);
    report.SetLastSr(last_remote_ntp_timestamp);
    report.SetDelayLastSr(delay_since_last_sr);
    rtcp_rr.SetSenderSsrc(ssrc_);
    rtcp_rr.SetReportBlock(report);

    last_extended_high_seq_num_ = extended_high_seq_num_;
    last_report_cumulative_loss_ = cumulative_loss_;
  }

  rtcp_rr.Build();
  SendRtcpRR(rtcp_rr);
}

void RtpVideoReceiver::StopRtcp() {
  is_running_.store(false);
  if (rtcp_stop_.load()) {
    return;
  }

  rtcp_stop_.store(true);
  rtcp_cv_.notify_all();
  if (rtcp_thread_.joinable()) {
    rtcp_thread_.join();
  }
}

void RtpVideoReceiver::RtcpThread() {
  auto feedback_delay = std::chrono::milliseconds(25);
  while (!rtcp_stop_.load()) {
    std::unique_lock<std::mutex> lock(rtcp_mtx_);
    if (rtcp_cv_.wait_for(lock, feedback_delay,
                          [&]() { return rtcp_stop_.load(); })) {
      break;
    }
    lock.unlock();

    // Flush the last packets of a short probe even if no more RTP arrives.
    // Keep receiver reports on their existing cadence while honoring the
    // congestion feedback generator's earlier deadline.
    const auto next_feedback =
        receive_side_congestion_controller_.MaybeProcess();
    feedback_delay = std::chrono::milliseconds(std::clamp<int64_t>(
        next_feedback.ms(), 5, rtcp_scheduler_interval_ms_));
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                       now - last_send_rtcp_rr_ts_)
                       .count();
    if (elapsed >= rtcp_rr_interval_ms_ &&
        has_received_media_packet_.load()) {
      SendRR();
      last_send_rtcp_rr_ts_ = now;
    }
  }
}

/******************************************************************************/

bool RtpVideoReceiver::SendNack(const std::vector<uint16_t>& nack_list) {
  if (!RtxEnabled() || nack_list.empty() || rtcp_stop_.load()) {
    return false;
  }

  webrtc::rtcp::Nack nack;
  nack.SetSenderSsrc(ssrc_);
  nack.SetMediaSsrc(remote_ssrc_.load());
  nack.SetPacketIds(nack_list);

  std::lock_guard<std::mutex> lock(rtcp_sender_mtx_);
  rtcp_sender_->AppendPacket(nack);
  return rtcp_sender_->Send();
}

void RtpVideoReceiver::SendPreparedNackBatch(
    std::vector<uint16_t> nack_batch) {
  if (nack_batch.empty()) {
    return;
  }

  for (size_t offset = 0; offset < nack_batch.size();
       offset += kMaxNackIdsPerRtcpPacket) {
    const size_t end =
        std::min(nack_batch.size(), offset + kMaxNackIdsPerRtcpPacket);
    std::vector<uint16_t> datagram_batch(nack_batch.begin() + offset,
                                         nack_batch.begin() + end);
    const bool send_successful = SendNack(datagram_batch);
    {
      std::lock_guard<std::mutex> lock(nack_mtx_);
      if (nack_) {
        nack_->OnNackBatchSent(datagram_batch, send_successful);
      }
    }
    if (!send_successful && !rtcp_stop_.load()) {
      LOG_WARN("Failed sending NACK datagram containing {} packets",
               datagram_batch.size());
    }
  }
}

bool RtpVideoReceiver::SendKeyFrameRequest(
    bool enter_awaiting_state,
    std::optional<FailedKeyFrame> failed_keyframe,
    std::optional<uint32_t> soft_frame_timestamp) {
  if (enter_awaiting_state) {
    std::lock_guard<std::mutex> lock(pending_frames_mtx_);
    awaiting_keyframe_ = true;
  }

  std::lock_guard<std::mutex> lock(rtcp_sender_mtx_);
  // Apply the same guard to soft/hard timeouts and periodic retries. A
  // superseded partial delta must not replace a keyframe still arriving.
  if (IsReceivingKeyFrame()) {
    recovery_fir_suppressed_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  const int64_t now_ms = clock_->CurrentTime().ms();
  // A fixed 1.5 s retry meant a viewer could wait a full second and a half for
  // a second synchronization point when the first FIR or key frame was lost.
  // Scale the retry with the path instead. A key frame that is actually making
  // progress still suppresses the retry below (IsReceivingKeyFrame), so slow
  // TURN paths keep their single large frame without extra requests.
  const int64_t measured_rtt_ms =
      recovery_rtt_ms_.load(std::memory_order_relaxed);
  const int64_t fir_retry_interval_ms =
      measured_rtt_ms > 0 ? std::max<int64_t>(300, 3 * measured_rtt_ms) : 600;
  constexpr int64_t kFailedFirRetryIntervalMs = 500;
  // Hard floor on the keyframe-request cadence, independent of the RTT-scaled
  // interval and of which trigger path asked; the pure decision lives in
  // video_recovery_timing.h so it is unit-testable without a receiver.
  // A keyframe received after the latest FIR has now been explicitly
  // abandoned. Retry it without waiting for the normal in-flight allowance.
  // Recheck under the send lock: an older failure must not bypass a newer
  // request's cooldown or a completed request. IsReceivingKeyFrame above
  // still protects any newer keyframe making forward progress. The bypass
  // itself is bounded at half the hard floor: it exists to recover quickly
  // from a corrupted keyframe, not to exempt the stream from the storm
  // throttle that every other trigger path obeys.
  const bool retry_failed_keyframe =
      failed_keyframe &&
      keyframe_request_in_flight_.load(std::memory_order_relaxed) &&
      failed_keyframe->request_generation ==
          keyframe_request_generation_.load(std::memory_order_relaxed) &&
      failed_keyframe->arrival_ms >= last_keyframe_request_ms_ &&
      video_recovery::FailedKeyFrameBypassTimingOpen(now_ms,
                                                     last_keyframe_request_ms_) &&
      (!keyframe_request_timestamp_floor_ ||
       !webrtc::AheadOf(*keyframe_request_timestamp_floor_,
                       failed_keyframe->timestamp));
  if (!video_recovery::MaySendKeyFrameRequest(
          now_ms, last_keyframe_request_ms_,
          next_keyframe_request_ms_.load(std::memory_order_relaxed),
          retry_failed_keyframe)) {
    recovery_fir_suppressed_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  const bool request_already_pending =
      keyframe_request_pending_.load(std::memory_order_acquire);

  ++sequence_number_fir_;
  webrtc::rtcp::Fir fir;
  fir.SetSenderSsrc(ssrc_);
  fir.AddRequestTo(remote_ssrc_.load(), sequence_number_fir_);

  {
    std::lock_guard<std::mutex> pending_lock(pending_frames_mtx_);
    keyframe_request_timestamp_floor_ = last_complete_frame_ts_;
    for (const auto timestamp : {last_discarded_frame_ts_,
                                 soft_frame_timestamp}) {
      if (timestamp && (!keyframe_request_timestamp_floor_ ||
                        webrtc::AheadOf(*timestamp,
                                       *keyframe_request_timestamp_floor_))) {
        keyframe_request_timestamp_floor_ = timestamp;
      }
    }
    keyframe_request_generation_.fetch_add(1, std::memory_order_relaxed);
  }
  // Consume the old attempt even if the transport rejects this retry. A
  // duplicate failure must respect the normal send-failure backoff below.
  keyframe_request_in_flight_.store(false, std::memory_order_release);
  rtcp_sender_->AppendPacket(fir);
  if (!rtcp_sender_->Send()) {
    next_keyframe_request_ms_.store(now_ms + kFailedFirRetryIntervalMs,
                                    std::memory_order_relaxed);
    recovery_fir_failed_.fetch_add(1, std::memory_order_relaxed);
    LOG_WARN("Failed sending FIR for media SSRC {}", remote_ssrc_.load());
    return false;
  }

  if (!request_already_pending) {
    keyframe_request_started_ms_.store(now_ms, std::memory_order_relaxed);
    soft_keyframe_request_timestamp_ = soft_frame_timestamp;
    keyframe_request_pending_.store(true, std::memory_order_release);
  }
  next_keyframe_request_ms_.store(now_ms + fir_retry_interval_ms,
                                  std::memory_order_relaxed);
  last_keyframe_request_ms_ = now_ms;
  keyframe_request_in_flight_.store(true, std::memory_order_release);
  if (retry_failed_keyframe) {
    LOG_DEBUG("Retry FIR after failed keyframe: channel={} frame_age_ms={}",
              log_context_, now_ms - failed_keyframe->arrival_ms);
  }
  recovery_fir_sent_.fetch_add(1, std::memory_order_relaxed);
  return true;
}

void RtpVideoReceiver::RequestKeyFrame() { SendKeyFrameRequest(true); }

void RtpVideoReceiver::OnSenderReport(const SenderReport& sender_report) {
  if (!system_clock_ || sender_report.SenderSsrc() != remote_ssrc_.load() ||
      sender_report.NtpTimestamp() == 0) {
    return;
  }

  const uint64_t ntp_timestamp = sender_report.NtpTimestamp();
  rtp_timestamp_mapper_.UpdateSenderReport(
      sender_report.Timestamp(), system_clock_->NtpToUtcTimeUs(ntp_timestamp),
      system_clock_->CurrentTimeUs());

  std::lock_guard<std::mutex> stats_lock(receiver_stats_mtx_);
  remote_ssrc = sender_report.SenderSsrc();
  last_remote_ntp_timestamp = sender_report.CompactNtpTimestamp();
  last_remote_rtp_timestamp = sender_report.Timestamp();
  last_arrival_timestamp = clock_->CurrentTime().ms();
  last_arrival_ntp_timestamp =
      SystemClock::CompactNtp(system_clock_->CurrentNtpTime());
  packets_sent = sender_report.SenderPacketCount();
  bytes_sent = sender_report.SenderOctetCount();
  reports_count++;
}
}  // namespace minirtc
