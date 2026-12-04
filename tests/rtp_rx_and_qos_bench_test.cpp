#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <vector>

#include "api/clock/clock.h"
#include "api/ntp/ntp_time_util.h"
#include "api/units/timestamp.h"
#include "common/copy_on_write_buffer.h"
#include "qos/congestion_control_feedback_tracker.h"
#include "qos/nack_requester.h"
#include "qos/transport_feedback_adapter.h"
#include "rtcp/congestion_control_feedback.h"
#include "rtp/rtp_packet/rtp_packet.h"
#include "rtp/rtp_packet/rtp_packet_h264.h"
#include "rtp/rtp_packet/rtp_packet_received.h"
#include "rtp/rtp_packet/rtp_packet_to_send.h"

namespace {

thread_local bool g_count_allocs = false;
thread_local uint64_t g_alloc_count = 0;

}  // namespace

void* operator new(std::size_t size) {
  if (g_count_allocs) {
    ++g_alloc_count;
  }
  void* p = std::malloc(size ? size : 1);
  if (!p) throw std::bad_alloc();
  return p;
}

void* operator new(std::size_t size, std::align_val_t align) {
  if (g_count_allocs) {
    ++g_alloc_count;
  }
  const std::size_t a = static_cast<std::size_t>(align);
  const std::size_t sz = ((size ? size : 1) + a - 1) & ~(a - 1);
  void* p = _aligned_malloc(sz, a);
  if (!p) throw std::bad_alloc();
  return p;
}

void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept {
  _aligned_free(ptr);
}
void operator delete(void* ptr, std::size_t, std::align_val_t) noexcept {
  _aligned_free(ptr);
}

namespace {

using namespace minirtc;

class FakeClock final : public webrtc::Clock {
 public:
  webrtc::Timestamp CurrentTime() override { return now_; }
  webrtc::NtpTime ConvertTimestampToNtpTime(
      webrtc::Timestamp timestamp) override {
    const int64_t ms = timestamp.ms();
    return webrtc::NtpTime(static_cast<uint32_t>(ms / 1000 + 2208988800ULL),
                           static_cast<uint32_t>((ms % 1000) * 4294967ULL));
  }
  void AdvanceMs(int64_t delta_ms) {
    now_ += webrtc::TimeDelta::Millis(delta_ms);
  }
  webrtc::Timestamp now_ = webrtc::Timestamp::Millis(10000);
};

std::vector<uint8_t> MakeH264ExtRtpPacket(uint16_t seq, uint32_t ts,
                                           uint32_t ssrc, uint8_t ext_id,
                                           uint32_t abs_send_time) {
  // 12B fixed RTP + 4B one-byte ext hdr + 4B ext (id,len=2,3B value,1B pad) +
  // 2B FU-A header + 100B payload = 122B.
  std::vector<uint8_t> pkt(122, 0);
  pkt[0] = 0x90;  // V=2, X=1
  pkt[1] = 0x60;  // PT=96 (H264)
  pkt[2] = static_cast<uint8_t>(seq >> 8);
  pkt[3] = static_cast<uint8_t>(seq);
  pkt[4] = static_cast<uint8_t>(ts >> 24);
  pkt[5] = static_cast<uint8_t>(ts >> 16);
  pkt[6] = static_cast<uint8_t>(ts >> 8);
  pkt[7] = static_cast<uint8_t>(ts);
  pkt[8] = static_cast<uint8_t>(ssrc >> 24);
  pkt[9] = static_cast<uint8_t>(ssrc >> 16);
  pkt[10] = static_cast<uint8_t>(ssrc >> 8);
  pkt[11] = static_cast<uint8_t>(ssrc);
  // 0xBEDE, len=1 word (4 bytes)
  pkt[12] = 0xBE;
  pkt[13] = 0xDE;
  pkt[14] = 0x00;
  pkt[15] = 0x01;
  pkt[16] = static_cast<uint8_t>((ext_id << 4) | 2);
  pkt[17] = static_cast<uint8_t>((abs_send_time >> 16) & 0xFF);
  pkt[18] = static_cast<uint8_t>((abs_send_time >> 8) & 0xFF);
  pkt[19] = static_cast<uint8_t>(abs_send_time & 0xFF);
  pkt[20] = 0x7C;  // FU-A indicator (type 28)
  pkt[21] = 0x85;  // FU-A start IDR
  return pkt;
}

void TestRtpPacketZeroAllocAndBench() {
  constexpr uint8_t kExtId = 3;
  const std::vector<uint8_t> wire =
      MakeH264ExtRtpPacket(42, 90000, 0x12345678u, kExtId, 0x00ABCDEFu);
  CopyOnWriteBuffer cow(wire.data(), wire.size());

  // Warmup once to avoid static init allocations.
  RtpPacket pkt;
  if (!pkt.Build(cow)) {
    std::fprintf(stderr, "FAIL: RtpPacket::Build(cow) warmup failed\n");
    std::exit(1);
  }

  g_alloc_count = 0;
  g_count_allocs = true;
  if (!pkt.Build(cow)) {
    std::fprintf(stderr, "FAIL: RtpPacket::Build(cow) failed\n");
    std::exit(1);
  }
  uint32_t parsed_abs = 0;
  if (!pkt.GetAbsoluteSendTimestamp(kExtId, &parsed_abs) ||
      parsed_abs != 0x00ABCDEFu) {
    std::fprintf(stderr, "FAIL: abs_send_time mismatch got=0x%x\n", parsed_abs);
    std::exit(1);
  }
  webrtc::RtpPacketReceived recv(pkt);
  recv.SetAbsoluteSendTimeExtensionId(kExtId);
  uint32_t recv_abs = 0;
  if (!recv.GetAbsoluteSendTimestamp(&recv_abs) || recv_abs != 0x00ABCDEFu) {
    std::fprintf(stderr, "FAIL: RtpPacketReceived abs_send_time mismatch\n");
    std::exit(1);
  }
  RtpPacketH264 h264(pkt);
  if (!h264.GetFrameHeaderInfo() || !h264.FuAStart() ||
      h264.FuNalUnitType() != 5 || h264.PayloadSize() != 100) {
    std::fprintf(stderr, "FAIL: RtpPacketH264 move/construct header failed\n");
    std::exit(1);
  }
  g_count_allocs = false;
  if (g_alloc_count != 0) {
    std::fprintf(stderr,
                 "FAIL: expected 0 heap allocations for RtpPacket TX/RX path, "
                 "got %llu\n",
                 static_cast<unsigned long long>(g_alloc_count));
    std::exit(1);
  }

  // Test UpdateAbsoluteSendTimestamp preserves value and updates bytes.
  RtpPacket tx_pkt;
  tx_pkt.Build(wire.data(), static_cast<uint32_t>(wire.size()));
  if (!tx_pkt.UpdateAbsoluteSendTimestamp(kExtId, 0x0055AA33u) ||
      !tx_pkt.GetAbsoluteSendTimestamp(kExtId, &parsed_abs) ||
      parsed_abs != 0x0055AA33u) {
    std::fprintf(stderr, "FAIL: UpdateAbsoluteSendTimestamp failed\n");
    std::exit(1);
  }

  // Also verify Extensions() API compatibility.
  const auto exts = tx_pkt.Extensions();
  if (exts.size() != 1 || exts[0].id != kExtId || exts[0].len != 3 ||
      exts[0].data.size() != 3 || exts[0].data[0] != 0x55 ||
      exts[0].data[1] != 0xAA || exts[0].data[2] != 0x33) {
    std::fprintf(stderr, "FAIL: Extensions() accessor mismatch\n");
    std::exit(1);
  }

  constexpr int kIters = 200000;
  const auto t0 = std::chrono::steady_clock::now();
  uint64_t sink = 0;
  RtpPacket bench_pkt;
  for (int i = 0; i < kIters; ++i) {
    bench_pkt.Build(wire.data(), static_cast<uint32_t>(wire.size()));
    uint32_t v = 0;
    bench_pkt.GetAbsoluteSendTimestamp(kExtId, &v);
    webrtc::RtpPacketReceived r(bench_pkt);
    RtpPacketH264 h(std::move(bench_pkt));
    h.GetFrameHeaderInfo();
    sink += v + r.SequenceNumber() + h.PayloadSize();
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ns =
      std::chrono::duration<double, std::nano>(t1 - t0).count() / kIters;
  std::printf(
      "RtpPacket Build+Ext+Recv+H264 (0 heap allocs on Parse): %.1f ns/pkt "
      "(sink=%llu)\n",
      ns, static_cast<unsigned long long>(sink));
}

void TestNackRequesterBenchAndLoss() {
  auto clock = std::make_shared<FakeClock>();
  NackRequester nack(clock);
  nack.SetFecActive(true);
  nack.UpdateRtt(16);

  // Verify burst gap vs isolated loss hold-off still matches contract.
  nack.OnReceivedPacket(100, NackRequester::PacketSource::kOriginal);
  // 4-packet burst (101..104 missing) -> no FEC hold-off beyond RTT/4=4ms.
  auto batch =
      nack.OnReceivedPacket(105, NackRequester::PacketSource::kOriginal);
  if (!batch.empty()) {
    std::fprintf(stderr, "FAIL: burst fired before delay\n");
    std::exit(1);
  }
  clock->AdvanceMs(5);
  batch = nack.ProcessNacks();
  if (batch.size() != 4) {
    std::fprintf(stderr, "FAIL: expected 4 burst nacks, got %zu\n",
                 batch.size());
    std::exit(1);
  }
  nack.OnNackBatchSent(batch, true);
  // Arrive via RTX and clear.
  for (uint16_t s = 101; s <= 104; ++s) {
    nack.OnReceivedPacket(s, NackRequester::PacketSource::kRtx);
  }
  nack.ClearUpTo(106);

  constexpr int kPkts = 200000;
  uint16_t seq = 200;
  const auto t0 = std::chrono::steady_clock::now();
  size_t emitted = 0;
  for (int i = 0; i < kPkts; ++i) {
    emitted += nack.OnReceivedPacket(seq++, NackRequester::PacketSource::kOriginal).size();
    if ((i & 63) == 63) {
      emitted += nack.ProcessNacks().size();
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double ns =
      std::chrono::duration<double, std::nano>(t1 - t0).count() / kPkts;
  if (emitted != 0) {
    std::fprintf(stderr, "FAIL: expected 0 in-order nacks, got %zu\n", emitted);
    std::exit(1);
  }
  std::printf("NackRequester steady-state OnReceivedPacket+ProcessNacks: %.1f ns/pkt\n",
              ns);
}

void TestTransportFeedbackAdapterBench() {
  webrtc::TransportFeedbackAdapter adapter;
  constexpr uint32_t kSsrc = 0x11223344u;
  constexpr uint16_t kBatchSize = 64;
  constexpr int kBatches = 400;  // 25,600 packets total
  constexpr uint16_t kStartSeq = 1000;

  uint16_t rtp_seq = kStartSeq;
  int64_t tseq = 1;
  int64_t now_ms = 50000;
  const uint32_t start_compact_ntp =
      webrtc::CompactNtp(webrtc::NtpTime(3900000000ULL, 0));

  const auto t0 = std::chrono::steady_clock::now();
  uint64_t total_feedback_pkts = 0;
  for (int b = 0; b < kBatches; ++b) {
    std::vector<webrtc::rtcp::CongestionControlFeedback::PacketInfo> infos;
    infos.reserve(kBatchSize);
    for (int i = 0; i < kBatchSize; ++i) {
      webrtc::RtpPacketToSend pkt(1200);
      pkt.SetSsrc(kSsrc);
      pkt.SetSequenceNumber(rtp_seq);
      pkt.set_packet_type(webrtc::RtpPacketMediaType::kVideo);
      pkt.set_transport_sequence_number(tseq);

      const webrtc::Timestamp ts = webrtc::Timestamp::Millis(now_ms);
      const int64_t unwrapped =
          adapter.AddPacket(pkt, webrtc::PacedPacketInfo(), 16, ts);
      rtc::SentPacket sent;
      sent.packet_id = static_cast<int>(tseq & 0xFFFF);
      sent.send_time_ms = now_ms;
      sent.info.included_in_feedback = true;
      sent.info.included_in_allocation = true;
      sent.info.packet_size_bytes = 1216;
      adapter.ProcessSentPacket(sent);
      adapter.CommitFecSend(unwrapped);

      webrtc::rtcp::CongestionControlFeedback::PacketInfo info;
      info.ssrc = kSsrc;
      info.sequence_number = rtp_seq;
      info.arrival_time_offset = webrtc::TimeDelta::Millis(5);
      info.ecn = webrtc::EcnMarking::kEct0;
      infos.push_back(info);

      ++rtp_seq;
      ++tseq;
      ++now_ms;
    }

    const uint32_t report_ntp =
        start_compact_ntp + static_cast<uint32_t>(b * 64 * 65);
    webrtc::rtcp::CongestionControlFeedback fb(std::move(infos), report_ntp);
    auto parsed = adapter.ProcessCongestionControlFeedback(
        fb, webrtc::Timestamp::Millis(now_ms + 5));
    if (!parsed || parsed->packet_feedbacks.size() != kBatchSize) {
      std::fprintf(stderr, "FAIL: ProcessCongestionControlFeedback size mismatch\n");
      std::exit(1);
    }
    total_feedback_pkts += parsed->packet_feedbacks.size();
  }
  const auto t1 = std::chrono::steady_clock::now();
  if (adapter.GetOutstandingData() != webrtc::DataSize::Zero()) {
    std::fprintf(stderr, "FAIL: expected 0 in-flight bytes at end, got %lld\n",
                 static_cast<long long>(adapter.GetOutstandingData().bytes()));
    std::exit(1);
  }
  const double us_per_pkt =
      std::chrono::duration<double, std::micro>(t1 - t0).count() /
      static_cast<double>(total_feedback_pkts);
  std::printf(
      "TransportFeedbackAdapter (%llu pkts send+RFC8888 feedback): %.3f us/pkt\n",
      static_cast<unsigned long long>(total_feedback_pkts), us_per_pkt);
}

void TestCongestionControlFeedbackTrackerBench() {
  webrtc::CongestionControlFeedbackTracker tracker;
  constexpr uint32_t kSsrc = 0xCAFEBABEu;
  constexpr int kTotal = 200000;
  constexpr int kBatch = 64;

  // First test out-of-order + duplicate + ECN CE promotion correctness.
  {
    webrtc::CongestionControlFeedbackTracker t;
    webrtc::RtpPacketReceived p1;
    p1.SetSsrc(kSsrc);
    p1.SetSequenceNumber(10);
    p1.set_arrival_time(webrtc::Timestamp::Millis(100));
    p1.set_ecn(webrtc::EcnMarking::kEct0);

    webrtc::RtpPacketReceived p2;
    p2.SetSsrc(kSsrc);
    p2.SetSequenceNumber(12);
    p2.set_arrival_time(webrtc::Timestamp::Millis(102));
    p2.set_ecn(webrtc::EcnMarking::kEct0);

    webrtc::RtpPacketReceived p2_dup = p2;
    p2_dup.set_arrival_time(webrtc::Timestamp::Millis(105));
    p2_dup.set_ecn(webrtc::EcnMarking::kCe);

    t.ReceivedPacket(p2);
    t.ReceivedPacket(p1);
    t.ReceivedPacket(p2_dup);

    std::vector<webrtc::rtcp::CongestionControlFeedback::PacketInfo> fb;
    t.AddPacketsToFeedback(webrtc::Timestamp::Millis(110), fb);
    // Expect seq 10, 11(lost), 12(offset=5ms per tracker's min-offset rule, ECN-CE).
    if (fb.size() != 3 || fb[0].sequence_number != 10 ||
        fb[1].sequence_number != 11 ||
        fb[1].arrival_time_offset.IsFinite() ||
        fb[2].sequence_number != 12 ||
        fb[2].arrival_time_offset != webrtc::TimeDelta::Millis(5) ||
        fb[2].ecn != webrtc::EcnMarking::kCe) {
      std::fprintf(stderr,
                   "FAIL: CongestionControlFeedbackTracker duplicate/CE/loss "
                   "mismatch (size=%zu seq=%u,%u,%u offset_ms=%lld ecn=%d)\n",
                   fb.size(), fb.size() > 0 ? fb[0].sequence_number : 0,
                   fb.size() > 1 ? fb[1].sequence_number : 0,
                   fb.size() > 2 ? fb[2].sequence_number : 0,
                   fb.size() > 2 && fb[2].arrival_time_offset.IsFinite()
                       ? static_cast<long long>(fb[2].arrival_time_offset.ms())
                       : -1LL,
                   fb.size() > 2 ? static_cast<int>(fb[2].ecn) : -1);
      std::exit(1);
    }
  }

  std::vector<webrtc::rtcp::CongestionControlFeedback::PacketInfo> fb;
  uint16_t seq = 0;
  int64_t time_ms = 1000;
  const auto t0 = std::chrono::steady_clock::now();
  uint64_t generated = 0;
  for (int i = 0; i < kTotal; i += kBatch) {
    for (int j = 0; j < kBatch; ++j) {
      webrtc::RtpPacketReceived pkt;
      pkt.SetSsrc(kSsrc);
      pkt.SetSequenceNumber(seq++);
      pkt.set_arrival_time(webrtc::Timestamp::Millis(time_ms++));
      pkt.set_ecn(webrtc::EcnMarking::kEct0);
      tracker.ReceivedPacket(pkt);
    }
    fb.clear();
    tracker.AddPacketsToFeedback(webrtc::Timestamp::Millis(time_ms), fb);
    generated += fb.size();
  }
  const auto t1 = std::chrono::steady_clock::now();
  if (generated != kTotal) {
    std::fprintf(stderr, "FAIL: generated %llu != %d\n",
                 static_cast<unsigned long long>(generated), kTotal);
    std::exit(1);
  }
  const double ns =
      std::chrono::duration<double, std::nano>(t1 - t0).count() / kTotal;
  std::printf(
      "CongestionControlFeedbackTracker (%d pkts RX+FB): %.1f ns/pkt\n",
      kTotal, ns);
}

}  // namespace

int main() {
  TestRtpPacketZeroAllocAndBench();
  TestNackRequesterBenchAndLoss();
  TestTransportFeedbackAdapterBench();
  TestCongestionControlFeedbackTrackerBench();
  std::printf("rtp_rx_and_qos_bench_test: PASS\n");
  return 0;
}
