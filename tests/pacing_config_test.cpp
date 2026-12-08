#include <cstdio>
#include <memory>

#include "api/clock/clock.h"
#include "api/ntp/ntp_time.h"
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
      pacer, max_hold_back_window, DataSize::Bytes(256'000),
      TimeDelta::Zero(), TimeDelta::Millis(8), DataRate::BitsPerSec(8'000'000),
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
  std::printf("pacing_config_test: PASS\n");
  return 0;
}
