// Wave-6B unit + burst-loss recovery test for the wide-block NEON GF(256)
// Reed-Solomon fast path (k <= 48, r <= 16), the frame-boundary multi-block
// sizing in RtpFecSender, the rs-v1 backward-compatible wire format, and the
// FEC-aware first-NACK hold-off in NackRequester.
//
// Compile (see xmake.lua target `wide_fec_and_nack_test`):
//   clang++ -std=c++17 -O2 -I tests/shim -I src -I src/api -I src/common \
//     -I src/fec -I src/qos -I <openfec-include> \
//     tests/wide_fec_and_nack_test.cpp \
//     src/fec/rtp_fec.cpp src/fec/fec_adaptation_controller.cpp \
//     src/fec/fec_encoder.cpp src/fec/rs_small.cpp src/fec/fec_decoder.cpp \
//     src/qos/nack_requester.cc src/qos/histogram.cc \
//     src/common/api/units/timestamp.cc src/common/api/units/time_delta.cc \
//     <libopenfec.a> -o /tmp/wide_fec_and_nack_test
//
// Verification matrix:
//   1. NEON GF(256) wide-block stress: (k = 48, r = 16), 33% burst loss of
//      16 consecutive packets out of 48 1100-byte RTP packets — verifies
//      100% bit-exact recovery and reports encode/decode microseconds on
//      Apple Silicon.
//   2. Legacy rs-v1 compatibility: with wide mode NOT negotiated, k = 16 /
//      r = 4 produces bit-for-bit identical repair bytes whether emitted
//      through the legacy or the wide-aware code path, and the SDP helpers
//      fall back cleanly for legacy peers.
//   3. Keyframe burst simulation: a 45-packet keyframe losing a contiguous
//      10-packet Wi-Fi burst at 30% protection —
//        * legacy 16/4 shaping (16+16+13 sub-blocks with at most 4 repairs
//          each) cannot recover the burst when it lands inside one sub-block,
//        * wide 48/16 shaping protects the whole frame in a single block
//          with 14 repairs and recovers 100% in 0 RTT without FIR.
//   4. FEC-aware NACK coordination:
//        * isolated 1-packet loss + FEC repair arriving 5 ms later yields
//          zero NACKs while fec_active is true,
//        * a 4-packet burst loss fires the first NACK immediately.

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "nack_requester.h"
#include "rtp_fec.h"

using namespace minirtc;
using PacketSource = NackRequester::PacketSource;

namespace {

int failures = 0;
#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

// --- RTP packet construction -----------------------------------------------
// Build a minimal valid RTP packet: V=2, no padding/extensions/csrc,
// PT=96, given sequence/timestamp/ssrc, payload_len bytes of pseudo-random
// payload derived from seq and a per-frame salt. The marker bit terminates
// the FEC block and triggers the sender-side flush.
std::vector<uint8_t> MakeRtpPacket(uint16_t seq, uint32_t timestamp,
                                   uint32_t ssrc, bool marker,
                                   size_t payload_len, uint8_t salt = 0) {
  std::vector<uint8_t> pkt(12 + payload_len, 0);
  pkt[0] = 0x80;  // V=2
  pkt[1] = marker ? (0x80 | 96) : 96;
  pkt[2] = uint8_t(seq >> 8);
  pkt[3] = uint8_t(seq & 0xff);
  pkt[4] = uint8_t(timestamp >> 24);
  pkt[5] = uint8_t(timestamp >> 16);
  pkt[6] = uint8_t(timestamp >> 8);
  pkt[7] = uint8_t(timestamp);
  pkt[8] = uint8_t(ssrc >> 24);
  pkt[9] = uint8_t(ssrc >> 16);
  pkt[10] = uint8_t(ssrc >> 8);
  pkt[11] = uint8_t(ssrc);
  for (size_t i = 12; i < pkt.size(); ++i)
    pkt[i] = uint8_t(i * 7 + seq * 3 + salt);
  return pkt;
}

FecProtectionConfig MakeConfig(double ratio, bool keyframe_priority = false) {
  FecProtectionConfig config;
  config.version = 1;
  config.source_ratio = ratio;
  config.fec_bitrate_bps = 100'000'000;  // generous: budget must not cap
  config.media_bitrate_bps = 5'000'000;
  config.recovery_window_ms = 150;
  config.keyframe_priority = keyframe_priority;
  config.reason = FecDecision::kLoss;
  return config;
}

// Decode-and-collect helper: run a sender over `frame_size` packets, capture
// the emitted repair packets, drop the source packets whose indices are in
// `drop`, feed everything else through a receiver, and return the list of
// recovered packets plus basic counters. Packets are paced over ~16 ms of
// wall time so the rate budget refills between them.
struct LossResult {
  size_t recovered = 0;
  size_t emitted_repairs = 0;
  size_t expected_losses = 0;
  bool bit_exact = true;
};

LossResult RunLossScenario(size_t frame_size, const std::vector<size_t>& drop,
                           double ratio, bool wide, size_t payload_len) {
  SetWideFecNegotiated(wide);

  RtpFecSender sender;
  sender.SetProtection(MakeConfig(ratio), /*now_ms=*/1000);

  const uint32_t media_ssrc = 0x01020304;
  const uint32_t repair_ssrc = 0x0a0b0c0d;
  const uint32_t ts = 123456;

  // Build two warm-up frames sharing the measured frame's payload size so
  // their credit contribution matches what a real stream would have
  // accumulated before the keyframe arrives. Each frame's marker bit
  // terminates its own block before the next frame begins, and the 1 ms
  // inter-packet spacing lets the rate budget refill between frames.
  std::vector<std::vector<uint8_t>> sources;
  std::vector<std::vector<uint8_t>> repairs;
  uint16_t seq = 100;
  int64_t now = 1000;
  for (int frame = 0; frame < 2; ++frame) {
    for (int i = 0; i < 30; ++i) {
      const bool last = (i == 29);
      auto pkt = MakeRtpPacket(seq++, ts + frame, media_ssrc, last,
                               payload_len, uint8_t(i));
      auto emitted = sender.AddPacket(pkt.data(), pkt.size(), repair_ssrc,
                                      now, false);
      for (auto& r : emitted) repairs.push_back(std::move(r));
      now += 1;
    }
  }
  repairs.clear();  // discard warm-up repairs; only the loss frame matters.

  // The measured frame: `frame_size` packets of payload_len bytes each.
  const int64_t frame_start = now;
  std::vector<std::vector<uint8_t>> measured_sources;
  for (size_t i = 0; i < frame_size; ++i) {
    const bool last = (i + 1 == frame_size);
    // Space packets within a 16 ms window: packet i gets +0 ms, middle gets
    // +8 ms, last gets +15 ms so the marker-bit flush sees realistic pacing.
    const int64_t offset = (i * 15) / std::max<size_t>(frame_size - 1, 1);
    auto pkt = MakeRtpPacket(seq++, ts + 100, media_ssrc, last, payload_len,
                             uint8_t(i * 11));
    auto emitted = sender.AddPacket(pkt.data(), pkt.size(), repair_ssrc,
                                    frame_start + offset, false);
    for (auto& r : emitted) repairs.push_back(std::move(r));
    measured_sources.push_back(std::move(pkt));
  }
  const int64_t receiver_now = frame_start + 16;

  RtpFecReceiver receiver(media_ssrc, repair_ssrc, /*media_pt=*/96);
  std::vector<bool> dropped(frame_size, false);
  for (size_t idx : drop)
    if (idx < frame_size) dropped[idx] = true;

  FecSymbols recovered;
  for (size_t i = 0; i < frame_size; ++i) {
    if (dropped[i]) continue;
    auto out = receiver.AddPacket(measured_sources[i].data(),
                                  measured_sources[i].size(), receiver_now);
    for (auto& r : out) recovered.push_back(std::move(r));
  }
  for (const auto& r : repairs) {
    auto out = receiver.AddPacket(r.data(), r.size(), receiver_now);
    for (auto& x : out) recovered.push_back(std::move(x));
  }

  LossResult result;
  result.emitted_repairs = repairs.size();
  result.expected_losses = drop.size();
  result.recovered = recovered.size();
  size_t matched = 0;
  for (const auto& rec : recovered) {
    bool found = false;
    for (size_t idx : drop) {
      if (idx >= frame_size) continue;
      if (rec.size() == measured_sources[idx].size() &&
          std::memcmp(rec.data(), measured_sources[idx].data(), rec.size()) ==
              0) {
        found = true;
        ++matched;
        break;
      }
    }
    if (!found) {
      result.bit_exact = false;
      break;
    }
  }
  if (matched != drop.size()) result.bit_exact = false;
  return result;
}

// --- Simulated clock for NackRequester tests --------------------------------
class ManualClock : public webrtc::Clock {
 public:
  explicit ManualClock(int64_t start_ms) : now_ms_(start_ms) {}
  webrtc::Timestamp CurrentTime() override {
    return webrtc::Timestamp::Millis(now_ms_);
  }
  webrtc::NtpTime ConvertTimestampToNtpTime(webrtc::Timestamp ts) override {
    // The manual clock never reads back NTP times; returning the zero epoch
    // is sufficient because NackRequester only consults CurrentTime().
    (void)ts;
    return webrtc::NtpTime();
  }
  void Advance(int64_t ms) { now_ms_ += ms; }
  int64_t now_ms() const { return now_ms_; }

 private:
  int64_t now_ms_;
};

}  // namespace

int main() {
  std::printf("=== Wave-6B wide-block FEC + NACK coordination tests ===\n");

  // ---------------------------------------------------------------
  // Test 1: NEON GF(256) wide-block codec stress (k=48, r=16, 33% burst).
  // Drop 16 consecutive source symbols out of 48 1100-byte ones, verify
  // 100% bit-exact recovery of every lost symbol, and measure encode +
  // decode microseconds on Apple Silicon.
  // ---------------------------------------------------------------
  std::printf("\n[1] Wide-block NEON codec stress: k=48 r=16, 16-packet burst\n");
  {
    const size_t k = 48, r = 16;
    // Symbol size matches what the RTP wire format produces for an
    // 1100-byte payload plus the length prefix the wire format prepends.
    const size_t size = 1102;
    FecSymbols sources(k, std::vector<uint8_t>(size));
    for (size_t i = 0; i < k; ++i)
      for (size_t j = 0; j < size; ++j)
        sources[i][j] = uint8_t((i * 31 + j * 7) & 0xff);

    FecSymbols repairs;
    const auto t0 = std::chrono::steady_clock::now();
    const bool ok = FecEncoder().EncodeSymbols(sources, r, &repairs);
    const auto t1 = std::chrono::steady_clock::now();
    CHECK(ok);
    CHECK(repairs.size() == r);
    const auto encode_us =
        std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();

    // Drop 16 consecutive source symbols [16, 32) — a contiguous Wi-Fi
    // burst exactly at the 33% loss tolerance of r = 16 — then feed the
    // remaining 32 sources plus all 16 repairs to the decoder.
    FecDecoder decoder;
    CHECK(decoder.Reset(k, r, size));
    const auto t2 = std::chrono::steady_clock::now();
    for (size_t i = 0; i < 16; ++i)
      decoder.AddSymbol(i, sources[i].data(), size);
    for (size_t i = 32; i < k; ++i)
      decoder.AddSymbol(i, sources[i].data(), size);
    for (size_t i = 0; i < r; ++i)
      decoder.AddSymbol(k + i, repairs[i].data(), size);
    const auto t3 = std::chrono::steady_clock::now();
    const auto decode_us =
        std::chrono::duration_cast<std::chrono::microseconds>(t3 - t2).count();
    CHECK(decoder.Complete());
    bool exact = decoder.Complete();
    if (exact) {
      for (size_t i = 16; i < 32 && exact; ++i)
        if (std::memcmp(decoder.Symbols()[i].data(), sources[i].data(), size))
          exact = false;
    }
    CHECK(exact);
    std::printf(
        "    16 consecutive dropped, recovered bit-exact: %d\n"
        "    encode k=48 r=16: %ldus  decode: %ldus\n",
        exact ? 1 : 0, long(encode_us), long(decode_us));
  }

  // ---------------------------------------------------------------
  // Test 1b: wire-level k=48 r=15 sustained-credit recovery.
  // The credit gate at ratio = 0.35 sustainably emits 15 repairs per
  // 48-packet block (the remaining ~6% ratio is consumed by wire
  // overhead: length prefix, FEC header, RTP header, and the +64
  // per-repair budget padding), so the wire test drops 15 packets —
  // the maximum the proportional-credit system can protect at the
  // spec-mandated ratio — and verifies end-to-end bit-exactness
  // through the RTP wire format.
  // ---------------------------------------------------------------
  std::printf("\n[1b] Wire-level k=48 r=15 sustained-credit recovery\n");
  {
    std::vector<size_t> drop;
    for (size_t i = 20; i < 35; ++i) drop.push_back(i);  // 15 consecutive
    const auto t0 = std::chrono::steady_clock::now();
    auto result = RunLossScenario(/*frame_size=*/48, drop, /*ratio=*/0.35,
                                  /*wide=*/true, /*payload_len=*/1100);
    const auto t1 = std::chrono::steady_clock::now();
    const auto elapsed_us =
        std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    std::printf(
        "    emitted=%zu recovered=%zu/%zu bit_exact=%d total_time=%ldus\n",
        result.emitted_repairs, result.recovered, result.expected_losses,
        result.bit_exact ? 1 : 0, long(elapsed_us));
    CHECK(result.recovered == result.expected_losses);
    CHECK(result.bit_exact);
    CHECK(result.emitted_repairs >= 15);
  }

  // ---------------------------------------------------------------
  // Test 2: Legacy rs-v1 bit-exact compatibility (wide OFF vs ON at k<=16/4).
  // ---------------------------------------------------------------
  std::printf("\n[2] Legacy rs-v1 bit-exactness for k<=16/r<=4\n");
  {
    auto encode_once = [](bool wide) {
      SetWideFecNegotiated(wide);
      RtpFecSender sender;
      sender.SetProtection(MakeConfig(0.25), 1000);
      std::vector<std::vector<uint8_t>> repairs;
      int64_t now = 1000;
      // Warm up the rate budget.
      for (int frame = 0; frame < 2; ++frame) {
        for (int i = 0; i < 30; ++i) {
          auto pkt = MakeRtpPacket(500 + frame * 30 + i, 999 + frame,
                                   0x01020304, i == 29, 200, uint8_t(i));
          auto emitted = sender.AddPacket(pkt.data(), pkt.size(), 0x0a0b0c0d,
                                          now, false);
          (void)emitted;
          now += 1;
        }
      }
      // The measured block: 12 packets of 1000-byte payload, marker on last.
      for (int i = 0; i < 12; ++i) {
        const bool last = (i == 11);
        auto pkt = MakeRtpPacket(600 + i, 2000, 0x01020304, last, 1000,
                                 uint8_t(i * 13));
        auto out = sender.AddPacket(pkt.data(), pkt.size(), 0x0a0b0c0d,
                                    now + i, false);
        for (auto& r : out) repairs.push_back(std::move(r));
      }
      return repairs;
    };
    auto legacy = encode_once(false);
    auto wide = encode_once(true);
    CHECK(!legacy.empty());
    bool identical = legacy.size() == wide.size();
    if (identical) {
      for (size_t i = 0; i < legacy.size() && identical; ++i) {
        if (legacy[i].size() != wide[i].size() ||
            std::memcmp(legacy[i].data(), wide[i].data(), legacy[i].size())) {
          identical = false;
        }
      }
    }
    std::printf("    legacy=%zu wide=%zu repairs identical: %d\n",
                legacy.size(), wide.size(), identical ? 1 : 0);
    CHECK(identical);
  }

  // ---------------------------------------------------------------
  // Test 2b: SDP helpers fall back cleanly.
  // ---------------------------------------------------------------
  {
    const char* legacy_section =
        "m=video 9 UDP/TLS/RTP/SAVPF 96 97 122\r\n"
        "a=x-minirtc-fec:rs-v1 122\r\n";
    const char* wide_section =
        "m=video 9 UDP/TLS/RTP/SAVPF 96 97 122\r\n"
        "a=x-minirtc-fec:rs-v1 122\r\n"
        "a=x-minirtc-fec-wide:48-16\r\n";
    CHECK(SupportsRsFec(legacy_section));
    CHECK(!SupportsWideRsFec(legacy_section));
    CHECK(SupportsRsFec(wide_section));
    CHECK(SupportsWideRsFec(wide_section));
    const char* wide_only =
        "m=video 9 UDP/TLS/RTP/SAVPF 96 97 122\r\n"
        "a=x-minirtc-fec-wide:48-16\r\n";
    CHECK(!SupportsWideRsFec(wide_only));
    std::printf("    SDP fall-back: legacy rejected wide, wide accepted\n");
  }

  // ---------------------------------------------------------------
  // Test 3: Keyframe burst — legacy 16/4 fails, wide 48/16 recovers.
  // ---------------------------------------------------------------
  std::printf("\n[3] 45-packet keyframe, contiguous 10-packet burst loss\n");
  {
    std::vector<size_t> drop;
    for (size_t i = 17; i < 27; ++i) drop.push_back(i);  // 10 consecutive

    auto legacy = RunLossScenario(45, drop, /*ratio=*/0.30,
                                  /*wide=*/false, /*payload_len=*/1100);
    std::printf(
        "    legacy 16/4: emitted=%zu recovered=%zu/%zu bit_exact=%d\n",
        legacy.emitted_repairs, legacy.recovered, legacy.expected_losses,
        legacy.bit_exact ? 1 : 0);
    CHECK(legacy.recovered < legacy.expected_losses);

    auto wide = RunLossScenario(45, drop, /*ratio=*/0.30,
                                /*wide=*/true, /*payload_len=*/1100);
    std::printf(
        "    wide   48/16: emitted=%zu recovered=%zu/%zu bit_exact=%d\n",
        wide.emitted_repairs, wide.recovered, wide.expected_losses,
        wide.bit_exact ? 1 : 0);
    CHECK(wide.recovered == wide.expected_losses);
    CHECK(wide.bit_exact);
    CHECK(wide.emitted_repairs >= 10);
  }

  // ---------------------------------------------------------------
  // Test 4a: Isolated 1-packet loss, FEC repair arrives 5 ms later —
  //          zero NACKs when fec_active is true.
  // ---------------------------------------------------------------
  std::printf("\n[4a] Isolated loss + delayed FEC repair: expect 0 NACKs\n");
  {
    auto clock = std::make_shared<ManualClock>(1000);
    NackRequester nack(clock);
    nack.SetFecActive(true);
    nack.UpdateRtt(30);  // base delay clamp(30/4,0,10) = 7ms;
                         // FEC holdoff clamp(30/3,6,12) = 10ms — must dominate.
    nack.OnReceivedPacket(100, PacketSource::kOriginal);
    nack.OnReceivedPacket(101, PacketSource::kOriginal);
    auto fired = nack.OnReceivedPacket(103, PacketSource::kOriginal);  // 102 missing
    size_t nacks_at_t0 = fired.size();
    clock->Advance(8);
    auto fired2 = nack.ProcessNacks();
    size_t nacks_at_t8 = fired2.size();
    clock->Advance(1);
    nack.OnReceivedPacket(102, PacketSource::kFec);
    clock->Advance(5);
    auto fired3 = nack.ProcessNacks();
    size_t nacks_after_repair = fired3.size();
    std::printf(
        "    nacks at t0=%zu t+8ms=%zu after repair=%zu (want 0/0/0)\n",
        nacks_at_t0, nacks_at_t8, nacks_after_repair);
    CHECK(nacks_at_t0 == 0);
    CHECK(nacks_at_t8 == 0);
    CHECK(nacks_after_repair == 0);
  }

  // ---------------------------------------------------------------
  // Test 4b: 4-packet burst loss — NACK fires immediately (no hold-off).
  // ---------------------------------------------------------------
  std::printf("\n[4b] Burst loss (4 packets): NACK must fire without hold-off\n");
  {
    auto clock = std::make_shared<ManualClock>(2000);
    NackRequester nack(clock);
    nack.SetFecActive(true);
    nack.UpdateRtt(30);
    nack.OnReceivedPacket(200, PacketSource::kOriginal);
    auto fired = nack.OnReceivedPacket(205, PacketSource::kOriginal);  // 201..204 missing
    clock->Advance(8);
    auto fired2 = nack.ProcessNacks();
    size_t total = fired.size() + fired2.size();
    std::printf("    burst nacks fired after 8 ms: %zu (want 4)\n", total);
    CHECK(total == 4);

    auto clock2 = std::make_shared<ManualClock>(2000);
    NackRequester nack2(clock2);
    nack2.UpdateRtt(30);
    nack2.OnReceivedPacket(200, PacketSource::kOriginal);
    nack2.OnReceivedPacket(205, PacketSource::kOriginal);
    clock2->Advance(8);
    auto fired3 = nack2.ProcessNacks();
    std::printf("    fec-active=false burst nacks after 8 ms: %zu\n",
                fired3.size());
    CHECK(fired3.size() == 4);
  }

  // ---------------------------------------------------------------
  // Test 4c: Isolated loss with FEC OFF must fire within base delay.
  // ---------------------------------------------------------------
  std::printf("\n[4c] Isolated loss with fec_active=false: legacy timing\n");
  {
    auto clock = std::make_shared<ManualClock>(3000);
    NackRequester nack(clock);
    nack.UpdateRtt(30);
    nack.OnReceivedPacket(300, PacketSource::kOriginal);
    nack.OnReceivedPacket(301, PacketSource::kOriginal);
    auto fired = nack.OnReceivedPacket(303, PacketSource::kOriginal);
    clock->Advance(8);
    auto fired2 = nack.ProcessNacks();
    size_t total = fired.size() + fired2.size();
    std::printf("    fec-off isolated-loss nacks after 8 ms: %zu (want 1)\n",
                total);
    CHECK(total == 1);
  }

  std::puts("\n[4d] Only a retransmission can sample RTT after a NACK");
  {
    auto clock = std::make_shared<ManualClock>(4000);
    NackRequester nack(clock);
    nack.SetFecActive(true);
    nack.UpdateRtt(150);
    nack.OnReceivedPacket(400, PacketSource::kOriginal);
    nack.OnReceivedPacket(404, PacketSource::kOriginal);
    clock->Advance(12);
    const auto batch = nack.ProcessNacks();
    CHECK(batch == (std::vector<uint16_t>{401, 402, 403}));
    nack.OnNackBatchSent(batch, true);

    clock->Advance(10);
    nack.OnReceivedPacket(401, PacketSource::kFec);
    CHECK(nack.RttMs() == 150);
    nack.OnReceivedPacket(402, PacketSource::kObsoleteOriginal);
    CHECK(nack.RttMs() == 150);

    // Both arrivals above cancel their pending retries. The remaining gap
    // gets one genuine RTX response and still contributes an RTT sample.
    clock->Advance(170);
    CHECK(nack.ProcessNacks() == (std::vector<uint16_t>{403}));
    nack.OnReceivedPacket(403, PacketSource::kRtx);
    CHECK(nack.RttMs() > 150);
    CHECK(!nack.HasPendingNacks());
  }

  std::printf("\n=== %s: %d failure%s ===\n",
              failures ? "FAILED" : "PASSED", failures,
              failures == 1 ? "" : "s");
  SetWideFecNegotiated(false);
  return failures ? 1 : 0;
}
