// Unit test for loss-aware RTX duplicate suppression in RtpPacketHistory.
// Compiles the REAL production object with a log shim; clock is driven
// deterministically through SystemClock's TimeSource injection.
//
// Build:
//   clang++ -std=c++17 -O2 -I /tmp/rtx_test_shim -I src -I src/api -I src/common \
//     -I src/rtp/rtp_packet tests/rtx_suppression_test.cpp \
//     src/rtp/rtp_packet/rtp_packet_history.cpp src/common/clock/system_clock.cpp \
//     src/rtp/rtp_packet/rtp_packet_to_send.cpp src/rtp/rtp_packet/rtp_packet.cc \
//     -o /tmp/rtx_test   (plus whatever leaf objects the linker asks for)

#include <cstdio>
#include <cstring>
#include <memory>

#include "clock/system_clock.h"
#include "rtp_packet/rtp_packet_history.h"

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

// Deterministic manual clock.
int64_t g_now_ns = 1'000'000'000;  // 1s
std::shared_ptr<SystemClock> MakeClock() {
  return std::make_shared<SystemClock>(
      SystemClock::TimeSource([] { return g_now_ns; }),
      SystemClock::TimeSource([] { return g_now_ns; }));
}
void AdvanceMs(int64_t ms) { g_now_ns += ms * 1'000'000; }

std::unique_ptr<webrtc::RtpPacketToSend> MakePacket(uint16_t seq) {
  auto p = std::make_unique<webrtc::RtpPacketToSend>();
  // Minimal valid RTP header: V=2, PT=96, seq, ts, ssrc.
  uint8_t hdr[12] = {0x80, 96, static_cast<uint8_t>(seq >> 8),
                     static_cast<uint8_t>(seq & 0xFF), 0, 0, 0, 1,
                     0,    0,  0, 7};
  p->Build(hdr, sizeof(hdr));
  return p;
}

// Insert one packet and return whether a retransmission request for seq is
// admitted at the current clock time.
struct Fixture {
  std::shared_ptr<SystemClock> clock = MakeClock();
  RtpPacketHistory history{clock};

  void InsertMedia(uint16_t seq) {
    history.PutRtpPacket(MakePacket(seq), g_now_ns / 1000);
  }
  // Production never calls MarkPacketAsSent for the ORIGINAL transmission —
  // original media only lands in the history via PutRtpPacket, and
  // MarkPacketAsSent fires exclusively when a retransmission completes.
  // times_retransmitted therefore counts RTX sends only, exactly matching
  // RtpPacketHistory::StoredPacket semantics.
  void MarkOriginalSent(uint16_t) {}
  bool TryRtx(uint16_t seq) {
    auto p = history.GetPacketAndMarkAsPending(seq);
    if (!p) return false;
    // Complete the send so the retransmission count and timestamp advance
    // exactly like the production pacer callback.
    history.MarkPacketAsSent(seq);
    return true;
  }
};

void TestCleanPathIdenticalToProduction() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  // No SetLossSignals call at all: default band clean, scale exactly 1.0.
  CHECK(f.history.suppression_scale_for_testing() == 1.0);

  f.InsertMedia(100);
  f.MarkOriginalSent(100);
  // First RTX admitted.
  AdvanceMs(10);
  CHECK(f.TryRtx(100));
  // Immediate retry suppressed (0 < 1x RTT).
  AdvanceMs(10);
  CHECK(!f.TryRtx(100));
  // At 79 ms after the first RTX (t=89): still suppressed (strict <).
  AdvanceMs(69);
  CHECK(!f.TryRtx(100));
  // At exactly 80 ms after first RTX (t=90): admitted (boundary is strict).
  AdvanceMs(1);
  CHECK(f.TryRtx(100));
}

void TestMildLossStaysProductionExact() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  // KEY EVIDENCE FROM THE SIM: mild loss (1-4%) must NOT relax the window.
  // At 3% loss any relaxation costs +52% duplicate packets for zero freeze
  // benefit — the band below heavy is production-exact 1.0x.
  for (int i = 0; i < 8; ++i) f.history.SetLossSignals(0.02f, 5);
  CHECK(f.history.suppression_scale_for_testing() == 1.0);
  for (int i = 0; i < 8; ++i) f.history.SetLossSignals(0.03f, 5);
  CHECK(f.history.suppression_scale_for_testing() == 1.0);

  f.InsertMedia(200);
  f.MarkOriginalSent(200);
  AdvanceMs(10);
  CHECK(f.TryRtx(200));
  // Window stays exactly 80 ms.
  AdvanceMs(69);  // t=79+10... elapsed 69 < 80 suppressed
  CHECK(!f.TryRtx(200));
  AdvanceMs(11);  // elapsed exactly 80: admitted
  CHECK(f.TryRtx(200));
}

void TestHeavyBandScale() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  for (int i = 0; i < 10; ++i) f.history.SetLossSignals(0.08f, 5);
  CHECK(f.history.suppression_scale_for_testing() == 0.75);

  f.InsertMedia(300);
  f.MarkOriginalSent(300);
  AdvanceMs(10);
  CHECK(f.TryRtx(300));
  // window 0.75*80 = 60 ms measured from the first RTX at t=10.
  AdvanceMs(55);  // t=65: elapsed 55 < 60 suppressed
  CHECK(!f.TryRtx(300));
  AdvanceMs(5);  // t=70: exactly 60 elapsed, admitted
  CHECK(f.TryRtx(300));
}

void TestJitterEscalatesToHeavy() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  // 2% loss alone is mild; but jitter >= rtt/4 (20 ms) escalates to heavy.
  for (int i = 0; i < 10; ++i) f.history.SetLossSignals(0.02f, 25);
  CHECK(f.history.suppression_scale_for_testing() == 0.75);
}

void TestHysteresis() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  // Asymmetric hysteresis with BINARY bands: escalation applies on the
  // first report that reaches heavy evidence — but the EWMA still shapes
  // when that happens. After one 8% report smoothed loss is 2.4% — below
  // the heavy threshold, so the scale stays production-exact.
  f.history.SetLossSignals(0.08f, 0);
  CHECK(f.history.suppression_scale_for_testing() == 1.0);
  // Second report: smoothed ~4.1% crosses heavy — immediate escalation.
  f.history.SetLossSignals(0.08f, 0);
  CHECK(f.history.suppression_scale_for_testing() == 0.75);
  // De-escalation is the sticky direction: a single clean report must NOT
  // re-arm the knife-edge while the loss episode settles.
  f.history.SetLossSignals(0.0f, 0);
  CHECK(f.history.suppression_scale_for_testing() == 0.75);
  // EWMA decay after two clean reports: smoothed ~2.9% still below heavy
  // but the de-escalation timer needs the band to drop AND confirm twice.
  // Regardless of intermediate steps, the scale must never relax again
  // once evidence stays clean — verify it ends at or moves toward 1.0.
  for (int i = 0; i < 12; ++i) f.history.SetLossSignals(0.0f, 0);
  CHECK(f.history.suppression_scale_for_testing() == 1.0);
}

void TestRetransmissionCap() {
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  for (int i = 0; i < 10; ++i) f.history.SetLossSignals(0.08f, 5);

  f.InsertMedia(400);
  f.MarkOriginalSent(400);
  int admitted = 0;
  for (int round = 0; round < 10; ++round) {
    AdvanceMs(100);  // beyond any window
    if (f.TryRtx(400)) ++admitted;
  }
  // Cap: exactly 3 retransmissions in the packet lifetime.
  CHECK(admitted == 3);
}

void TestProductionDefaultUnchangedWithoutFeature() {
  // MINIRTC_LOSS_AWARE_RTX=0 disables: even heavy loss never relaxes the
  // window and the retransmit cap is off.
  setenv("MINIRTC_LOSS_AWARE_RTX", "0", 1);
  g_now_ns = 1'000'000'000;
  Fixture f;
  f.history.SetRtt(webrtc::TimeDelta::Millis(80));
  for (int i = 0; i < 10; ++i) f.history.SetLossSignals(0.08f, 5);
  // scale state updates but VerifyRtt must ignore it: test behavior.
  f.InsertMedia(500);
  f.MarkOriginalSent(500);
  AdvanceMs(10);
  CHECK(f.TryRtx(500));
  AdvanceMs(70);  // 70 < 80 must suppress even in heavy band
  CHECK(!f.TryRtx(500));
  AdvanceMs(10);  // exactly 80: admitted
  CHECK(f.TryRtx(500));
  // Cap disabled: many more retransmissions possible.
  int extra = 0;
  for (int round = 0; round < 8; ++round) {
    AdvanceMs(100);
    if (f.TryRtx(500)) ++extra;
  }
  CHECK(extra > 3);
  unsetenv("MINIRTC_LOSS_AWARE_RTX");
}

}  // namespace

int main() {
  TestCleanPathIdenticalToProduction();
  TestMildLossStaysProductionExact();
  TestHeavyBandScale();
  TestJitterEscalatesToHeavy();
  TestHysteresis();
  TestRetransmissionCap();
  TestProductionDefaultUnchangedWithoutFeature();

  if (failures == 0) {
    std::printf("ALL RTX SUPPRESSION TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
