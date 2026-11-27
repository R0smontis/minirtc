// Unit test for the minimum parity floor in RtpFecSender::Flush.
//
// Sunshine (src/stream.cpp:882-888) raises parity shards to a minimum when
// FEC is enabled so small frames are not left effectively unprotected by the
// ceil(k * ratio) rounding. Wave-5A ports that floor into the RS-v1 sender:
// whenever ratio > 0 a flushed block must yield at least 1 repair, and at
// least 2 once the ratio implies loss >= ~3% (ratio >= 0.075 at the continuous
// curve's 2.5x multiplier) for blocks of k >= 2 sources — without ever
// exceeding the credit/rate budget caps, so loss storms cannot overspend.
//
// Compile:
//   clang++ -std=c++17 -O2 -I /tmp/fec_test_shim -I src -I src/api \
//     -I src/common -I src/fec -I <openfec-include-dirs> \
//     tests/fec_parity_floor_test.cpp src/fec/rtp_fec.cpp \
//     src/fec/fec_adaptation_controller.cpp src/fec/fec_encoder.cpp \
//     src/fec/rs_small.cpp src/fec/fec_decoder.cpp <libopenfec.a> \
//     -o /tmp/fec_floor_test
// (/tmp/fec_test_shim/log.h is the spdlog-free log shim shared with
// rtx_suppression_test; the xmake target `fec_parity_floor_test` wires the
// real include paths.)

#include <cstdio>
#include <cstring>
#include <vector>

#include "rtp_fec.h"

using namespace minirtc;

namespace {

int failures = 0;
#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

// Build a minimal valid RTP packet: V=2, no padding/extensions/csrc,
// PT=96, running sequence number, fixed timestamp, media ssrc 0x01020304.
// The marker bit terminates the FEC block and triggers the flush.
std::vector<uint8_t> MakeRtpPacket(uint16_t seq, bool marker,
                                   size_t payload_len) {
  std::vector<uint8_t> pkt(12 + payload_len, 0);
  pkt[0] = 0x80;  // V=2
  pkt[1] = marker ? (0x80 | 96) : 96;
  pkt[2] = uint8_t(seq >> 8);
  pkt[3] = uint8_t(seq & 0xff);
  pkt[4] = 0; pkt[5] = 0; pkt[6] = 0; pkt[7] = 1;  // timestamp
  pkt[8] = 0x01; pkt[9] = 0x02; pkt[10] = 0x03; pkt[11] = 0x04;  // ssrc
  for (size_t i = 12; i < pkt.size(); ++i) pkt[i] = uint8_t(i * 7 + seq);
  return pkt;
}

FecProtectionConfig MakeConfig(double ratio) {
  FecProtectionConfig config;
  config.version = 1;
  config.source_ratio = ratio;
  config.fec_bitrate_bps = 50'000'000;  // generous: budget must not cap
  config.media_bitrate_bps = 5'000'000;
  config.recovery_window_ms = 150;
  config.keyframe_priority = false;
  config.reason = FecDecision::kLoss;
  return config;
}

// Drives one sender through a realistic frame sequence: one keyframe (large,
// credit-building) followed by small delta frames, recording how many repairs
// each delta frame's flush emits.
struct Harness {
  RtpFecSender sender;
  uint16_t seq = 100;
  int64_t now = 1000;

  explicit Harness(double ratio) { sender.SetProtection(MakeConfig(ratio), now); }

  // Feed one frame of k packets. Returns repairs emitted at the frame end.
  size_t FeedFrame(int k, size_t payload, bool keyframe = false) {
    size_t repairs = 0;
    for (int i = 0; i < k; ++i) {
      const bool last = (i == k - 1);
      auto pkt = MakeRtpPacket(seq++, last, payload);
      auto out = sender.AddPacket(pkt.data(), pkt.size(),
                                  /*repair_ssrc=*/0x0a0b0c0d, now, keyframe);
      if (last) repairs += out.size();
    }
    now += 16;  // ~60fps frame cadence
    return repairs;
  }
};

}  // namespace

int main() {
  // 1. The core floor scenario: ratio 0.25 implies loss well above 3%, so a
  //    k=2 delta block must emit 2 repairs while credit lasts, where the
  //    pre-floor ceil(2*0.25)=1 arithmetic emitted exactly 1.
  {
    Harness h(0.25);
    h.FeedFrame(16, 1100, /*keyframe=*/true);  // primes credit
    size_t first = h.FeedFrame(2, 400);
    size_t second = h.FeedFrame(2, 400);
    size_t third = h.FeedFrame(2, 400);
    std::printf("floor: k=2 ratio=0.25 after keyframe -> repairs %zu %zu %zu\n",
                first, second, third);
    CHECK(first == 2);
    CHECK(second == 2);
  }

  // 2. The floor never exceeds 2 for small blocks at this ratio, and credit
  //    exhaustion must gracefully degrade (never negative, never crash).
  {
    Harness h(0.25);
    h.FeedFrame(16, 1100, true);
    size_t total = 0;
    for (int f = 0; f < 12; ++f) {
      size_t r = h.FeedFrame(2, 400);
      CHECK(r <= 2);
      total += r;
    }
    std::printf("floor: 12 delta frames total repairs=%zu (bounded)\n", total);
    CHECK(total > 0);
  }

  // 3. Low ratio (below the ~3%-loss threshold at 0.075) keeps the floor at
  //    1 even for larger blocks: ratio 0.05, k=4 -> ceil(4*0.05)=1, floor 1.
  {
    Harness h(0.05);
    h.FeedFrame(16, 1100, true);
    size_t r1 = h.FeedFrame(4, 900);
    size_t r2 = h.FeedFrame(4, 900);
    std::printf("floor: k=4 ratio=0.05 -> repairs %zu %zu\n", r1, r2);
    CHECK(r1 <= 1 && r2 <= 1);
  }

  // 4. FEC disabled entirely (ratio 0): the floor must not manufacture
  //    repairs from nothing.
  {
    Harness h(0.0);
    h.FeedFrame(16, 1100, true);
    size_t r = h.FeedFrame(4, 900);
    std::printf("floor: k=4 ratio=0 -> repairs %zu\n", r);
    CHECK(r == 0);
  }

  // 5. Single-packet blocks never get 2 repairs even at high ratio: the
  //    k>=2 condition mirrors Sunshine's data-shard minimum.
  {
    Harness h(0.25);
    h.FeedFrame(16, 1100, true);
    size_t r1 = h.FeedFrame(1, 900);
    size_t r2 = h.FeedFrame(1, 900);
    std::printf("floor: k=1 ratio=0.25 -> repairs %zu %zu\n", r1, r2);
    CHECK(r1 <= 1 && r2 <= 1);
  }

  // 6. High-loss ratio on a large block: the plain ceil arithmetic already
  //    exceeds the floor, so the floor must not inflate it further.
  //    k=8, ratio 0.25 -> ceil(8*0.25)=2, floor 2: still exactly 2.
  //    k=8, ratio 0.35 -> ceil(8*0.35)=3 (cap 0.35 continuous): still 3.
  {
    Harness h(0.35);
    h.FeedFrame(16, 1100, true);
    size_t r = h.FeedFrame(8, 900);
    std::printf("floor: k=8 ratio=0.35 -> repairs %zu\n", r);
    CHECK(r <= 3);
  }

  if (failures == 0) {
    std::printf("ALL FEC PARITY FLOOR TESTS PASSED\n");
    return 0;
  }
  std::printf("%d CHECK(s) FAILED\n", failures);
  return 1;
}
