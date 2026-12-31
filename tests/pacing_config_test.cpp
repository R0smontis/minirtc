#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <memory>

#include "api/clock/clock.h"
#include "api/ntp/ntp_time.h"
#include "media/video/hevc/desktop_hevc_rate_control.h"
#include "transport/video_send_diagnostics.h"
#include "transport/paced_sender/paced_sender.h"
#include "rtp_packet_to_send.h"

namespace {
using namespace minirtc;
using namespace minirtc::webrtc;

class FakeClock final : public Clock {
 public:
  Timestamp CurrentTime() override { return now_; }
  NtpTime ConvertTimestampToNtpTime(Timestamp timestamp) override {
    return NtpTime(static_cast<uint64_t>(timestamp.ms() + 1));
  }
  void AdvanceMs(int64_t delta) { now_ += TimeDelta::Millis(delta); }
  void AdvanceUs(int64_t delta) { now_ += TimeDelta::Micros(delta); }

 private:
  Timestamp now_ = Timestamp::Millis(1'000);
};

class Sender final : public PacingController::PacketSender {
 public:
  void SendPacket(std::unique_ptr<RtpPacketToSend> packet,
                  const PacedPacketInfo&) override {
    ++sent;
    last_size = packet->payload_size();
    observed_rate = controller->pacing_rate();
    observed_max_burst = controller->max_burst_size();
  }
  std::vector<std::unique_ptr<RtpPacketToSend>> FetchFec() override {
    return {};
  }
  std::vector<std::unique_ptr<RtpPacketToSend>> GeneratePadding(
      DataSize) override {
    return {};
  }
  int sent = 0;
  size_t last_size = 0;
  PacingController* controller = nullptr;
  DataRate observed_rate = DataRate::Zero();
  DataSize observed_max_burst = DataSize::Zero();
};

std::unique_ptr<RtpPacketToSend> Packet() {
  auto packet = std::make_unique<RtpPacketToSend>(1200);
  packet->set_packet_type(RtpPacketMediaType::kVideo);
  packet->SetSize(1200);
  return packet;
}

bool PublicFramePacing(int wake_delay_us) {
  FakeClock clock;
  Sender sender;
  auto config = PacingController::DefaultConfiguration();
  config.drain_large_queues = false;
  PacingController pacer(&clock, &sender, config);
  sender.controller = &pacer;
  // A 50 kB frame at 120 Hz, with 35% pacing headroom. Use real payload
  // bytes: SetSize() alone would leave the pacer charging zero debt.
  pacer.SetPacingConfig(PacingController::kPublicDirectBurst,
                        DataRate::BitsPerSec(64'800'000), DataRate::Zero());
  constexpr int kPackets = 42;
  for (int i = 0; i < kPackets; ++i) {
    uint8_t bytes[1212] = {0x80, 96, 0, static_cast<uint8_t>(i)};
    auto packet = std::make_unique<RtpPacketToSend>(sizeof(bytes));
    if (!packet->Build(bytes, sizeof(bytes))) return false;
    packet->set_packet_type(RtpPacketMediaType::kVideo);
    pacer.EnqueuePacket(std::move(packet));
  }
  clock.AdvanceUs(wake_delay_us);
  int largest = 0;
  int us = 0;
  for (; us < 8333; us += 50) {
    const int before = sender.sent;
    if (pacer.NextSendTime() <= clock.CurrentTime()) pacer.ProcessPackets();
    largest = std::max(largest, sender.sent - before);
    if (sender.sent == kPackets) break;
    clock.AdvanceUs(50);
  }
  std::printf("public direct: largest batch %d packets, frame drained in %d us\n",
              largest, us);
  return sender.sent == kPackets && sender.last_size == 1200 &&
         largest <= 11 && us >= 4000 && us < 8333;
}

void Check(bool condition, const char* message) {
  if (condition) return;
  std::fprintf(stderr, "FAIL: %s\n", message);
  std::exit(1);
}

void CheckDesktopHevcVbv() {
  static_assert(DesktopHevcVbvBits(60'000'000, 120, true) == 1'440'000);
  static_assert(DesktopHevcVbvBits(60'000'000, 60, true) == 2'000'000);
  static_assert(DesktopHevcVbvBits(30'000'000, 24, true) == 2'500'000);
  static_assert(DesktopHevcVbvBits(60'000'000, 120, false) == 30'000'000);
  static_assert(DesktopHevcVbvBits(0, 0, true) == 1);
  static_assert(DesktopHevcVbvBits(INT32_MAX, 0, true) == 1'073'741'824);
}

class FrameSink final : public PacingController::PacketSender {
 public:
  explicit FrameSink(FakeClock& clock) : clock_(clock) {}
  void SendPacket(std::unique_ptr<RtpPacketToSend> packet,
                  const PacedPacketInfo&) override {
    bytes += packet->payload_size();
    if (!packet->Marker()) return;
    const auto now_us = clock_.CurrentTime().us();
    if (frames) max_completion_gap_us = std::max(max_completion_gap_us,
                                                 now_us - last_completion_us_);
    last_completion_us_ = now_us;
    ++frames;
  }
  std::vector<std::unique_ptr<RtpPacketToSend>> FetchFec() override { return {}; }
  std::vector<std::unique_ptr<RtpPacketToSend>> GeneratePadding(DataSize) override { return {}; }

  int frames = 0;
  int64_t bytes = 0;
  int64_t max_completion_gap_us = 0;

 private:
  FakeClock& clock_;
  int64_t last_completion_us_ = 0;
};

struct MotionResult {
  int refused = 0;
  int max_consecutive_refusals = 0;
  int64_t max_completion_gap_us = 0;
};

MotionResult SimulateMotion(int larger_frame_bytes, int larger_frames, int pacing_bps) {
  FakeClock clock;
  FrameSink sink(clock);
  auto config = PacingController::DefaultConfiguration();
  config.drain_large_queues = false;
  config.keyframe_flushing = true;
  PacingController pacer(&clock, &sink, config);
  pacer.SetPacingConfig(PacingController::kPublicDirectBurst,
                        DataRate::BitsPerSec(pacing_bps), DataRate::Zero());
  // Match the desktop admission and queue age limits. Keep the same bytes
  // per group, even when the offered frame sizes differ.
  constexpr auto kAdmissionLimit = TimeDelta::Millis(30);
  constexpr auto kQueueLimit = TimeDelta::Millis(40);
  pacer.SetQueueTimeLimit(kQueueLimit);
  constexpr int kGroupFrames = 24;
  constexpr int kGroupBytes = 1'200'000;
  constexpr int kFrames = 5 * kGroupFrames;
  constexpr int kStepUs = 100;
  const int other_bytes = kGroupBytes - larger_frames * larger_frame_bytes;
  const int other_frames = kGroupFrames - larger_frames;
  int64_t admitted_bytes = 0;
  MotionResult result;
  int offered = 0;
  int consecutive_refusals = 0;
  uint16_t sequence = 0;
  for (int tick_us = 0; tick_us <= 1'200'000; tick_us += kStepUs, clock.AdvanceUs(kStepUs)) {
    const auto now = clock.CurrentTime();
    if (pacer.NextSendTime() <= now) pacer.ProcessPackets();
    if (offered == kFrames || tick_us * 120 < offered * 1'000'000) continue;
    const int index = offered++ % kGroupFrames;
    int size = index < larger_frames
                   ? larger_frame_bytes
                   : other_bytes / other_frames +
                         (index - larger_frames < other_bytes % other_frames);
    const auto oldest = pacer.OldestPacketEnqueueTime();
    if (pacer.ExpectedQueueTime() >= kAdmissionLimit ||
        (oldest.IsFinite() && now - oldest >= kQueueLimit)) {
      ++result.refused;
      result.max_consecutive_refusals = std::max(result.max_consecutive_refusals,
                                                ++consecutive_refusals);
      continue;
    }
    consecutive_refusals = 0;
    admitted_bytes += size;
    while (size > 0) {
      const int payload = std::min(1200, size);
      size -= payload;
      uint8_t bytes[1212] = {0x80, static_cast<uint8_t>(size ? 96 : 224),
                             static_cast<uint8_t>(sequence >> 8),
                             static_cast<uint8_t>(sequence++)};
      auto packet = std::make_unique<RtpPacketToSend>(payload + 12);
      Check(packet->Build(bytes, payload + 12), "construct a video RTP packet");
      packet->set_packet_type(RtpPacketMediaType::kVideo);
      packet->set_capture_time(now);
      pacer.EnqueuePacket(std::move(packet));
    }
    if (pacer.NextSendTime() <= now) pacer.ProcessPackets();
  }
  Check(offered == kFrames && sink.frames + result.refused == kFrames &&
            sink.bytes == admitted_bytes,
        "all admitted media reaches the local sender");
  if (!result.refused) Check(sink.bytes == 5 * kGroupBytes, "equal offered byte budgets");
  result.max_completion_gap_us = sink.max_completion_gap_us;
  std::printf("motion: pace=%d bps large=%d B x %d, refused=%d run=%d gap=%lld us\n",
              pacing_bps, larger_frame_bytes, larger_frames, result.refused,
              result.max_consecutive_refusals, static_cast<long long>(result.max_completion_gap_us));
  return result;
}

void CheckMotionPacing() {
  const auto uniform = SimulateMotion(50'000, 1, 81'000'000);
  const auto burst = SimulateMotion(800'000, 1, 81'000'000);
  const auto spread = SimulateMotion(100'000, 6, 81'000'000);
  const auto restricted = SimulateMotion(100'000, 6, 32'000'000);
  Check(!uniform.refused && uniform.max_completion_gap_us < 10'000,
        "uniform 120 Hz traffic remains smooth");
  Check(burst.max_consecutive_refusals >= 6 && burst.max_completion_gap_us > 70'000,
        "isolated oversized frames can block several pictures at the same mean bitrate");
  Check(!spread.refused && spread.max_completion_gap_us < 20'000,
        "spreading the same bytes can preserve the animation frames");
  Check(restricted.refused > 0 && restricted.max_consecutive_refusals < burst.max_consecutive_refusals,
        "an overloaded link still rejects input without a long run of missing pictures");
}

void CheckVideoSendDiagnostics() {
  VideoSendDiagnostics diagnostics;
  diagnostics.OnAdmission(1000, false, 0, 0);
  diagnostics.OnEncoded(990'000, 1000, true, 140'000);
  diagnostics.OnPacketSent(990'000, 1002, true, false);
  diagnostics.OnEncoded(1'000'000, 1005, false, 80'000);
  diagnostics.OnAdmission(1007, true, 31, 5);
  diagnostics.OnAdmission(1015, true, 48, 13);
  diagnostics.OnPacketSent(990'000, 1020, false, true);
  auto sampled = diagnostics.Take(1021);
  Check(sampled.frames[1].encoded_bytes == 140'000 &&
            sampled.frames[1].max_frame_bytes == 140'000 &&
            sampled.frames[1].serialization.max_ms == 18 &&
            sampled.frames[0].encoded_bytes == 80'000 && sampled.pending == 1 &&
            sampled.admitted == 1 && sampled.rejected == 2 &&
            sampled.reject_run_max_ms == 8 && sampled.expected_queue_max_ms == 48,
        "separate frame bytes, local packet timing and admission counters");

  diagnostics.OnAdmission(1022, false, 0, 0);
  diagnostics.OnPacketSent(1'000'000, 1022, true, false);
  diagnostics.OnPacketSent(1'000'000, 1034, false, true);
  diagnostics.OnEncoded(1'100'000, 1110, false, 24'000);
  diagnostics.OnPacketSent(1'100'000, 1111, true, true);
  diagnostics.OnEncoded(1'180'000, 1200, false, 10'000);
  diagnostics.OnPacketSent(1'180'000, 1201, true, false);
  diagnostics.OnPacketDiscarded(1'180'000);
  diagnostics.OnPacketSent(1'180'000, 1202, false, true);
  sampled = diagnostics.Take(1300);
  Check(sampled.queued_completion_gaps.count == 1 &&
            sampled.queued_completion_gaps.max_ms == 14 &&
            sampled.frames[0].encoded_bytes == 34'000 &&
            sampled.frames[0].max_frame_bytes == 24'000 &&
            sampled.frames[0].last_packet.count == 2 &&
            sampled.discarded == 1 && sampled.pending == 0,
        "completion crosses sample windows but does not include idle or discarded frames");
  diagnostics.OnEncoded(1'320'000, 1330, false, 12'000);
  Check(diagnostics.Take(6330).expired == 1, "expire an unfinished frame association");
  diagnostics.Reset();
  Check(!diagnostics.Take(7500).HasActivity(), "reset diagnostics on stream replacement");
}
}  // namespace

int main() {
  FakeClock clock;
  Sender sender;
  PacingController pacer(&clock, &sender);
  sender.controller = &pacer;
  pacer.SetPacingRates(DataRate::BitsPerSec(100'000), DataRate::Zero());
  pacer.SetSendBurstInterval(TimeDelta::Millis(40));
  pacer.SetMaxBurstSize(DataSize::Bytes(63'000));
  pacer.EnqueuePacket(Packet());

  webrtc::TimeDelta max_hold_back_window = TimeDelta::Micros(500);
  ApplyPacingConfigValues(
      pacer, max_hold_back_window,
      {DataSize::Bytes(256'000), TimeDelta::Millis(8), TimeDelta::Zero()},
      DataRate::BitsPerSec(8'000'000),
      DataRate::Zero());
  if (sender.sent != 0 || max_hold_back_window != TimeDelta::Zero()) {
    std::fprintf(stderr, "FAIL: config apply scheduled before completion\n");
    return 1;
  }
  if (pacer.max_burst_size() != DataSize::Bytes(256'000) ||
      pacer.pacing_rate() != DataRate::BitsPerSec(8'000'000)) {
    std::fprintf(stderr, "FAIL: pacing config was not applied atomically\n");
    return 1;
  }

  pacer.ProcessPackets();
  if (sender.sent != 1 || sender.last_size != 0 ||
      sender.observed_rate != DataRate::BitsPerSec(8'000'000) ||
      sender.observed_max_burst != DataSize::Bytes(256'000)) {
    std::fprintf(stderr, "FAIL: queued packet observed a partial config\n");
    return 1;
  }
  if (!PublicFramePacing(0) || !PublicFramePacing(8000)) return 1;
  CheckDesktopHevcVbv();
  CheckMotionPacing();
  CheckVideoSendDiagnostics();
  std::printf("pacing_config_test: PASS\n");
  return 0;
}
