// Unit test for the keyframe-request (FIR) min-interval throttle.
// The decision logic is pure in video_recovery_timing.h; this test drives it
// through the exact call pattern of RtpVideoReceiver::SendKeyFrameRequest —
// RTT-scaled cooldown updates, send-failure backoff, and the failed-keyframe
// bypass — and verifies every trigger path obeys the hard floor.
//
// Compile: clang++ -std=c++17 -O2 -I src -I src/common tests/fir_throttle_test.cpp -o /tmp/fir_test

#include <cstdio>
#include <cstdlib>

#include "qos/video_recovery_timing.h"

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

// Mirrors the receiver's state machine: a successful send stamps
// last_success and schedules the RTT-scaled cooldown; a failed send
// schedules only the short failure backoff (and does NOT count as injection,
// since no IDR is produced).
struct ReceiverModel {
  int64_t last_success_ms = 0;
  int64_t next_scheduled_ms = 0;
  int64_t rtt_ms = 30;  // low-RTT path: RTT-scaled interval is only 300 ms

  int64_t RetryIntervalMs() const {
    return rtt_ms > 0 ? std::max<int64_t>(300, 3 * rtt_ms) : 600;
  }

  // Returns true when the throttle admits the request right now.
  bool TrySend(int64_t now_ms, bool bypass, bool send_succeeds = true) {
    const bool open =
        bypass && video_recovery::FailedKeyFrameBypassTimingOpen(now_ms,
                                                                 last_success_ms);
    if (!video_recovery::MaySendKeyFrameRequest(now_ms, last_success_ms,
                                                next_scheduled_ms, open)) {
      return false;
    }
    if (send_succeeds) {
      last_success_ms = now_ms;
      next_scheduled_ms = now_ms + RetryIntervalMs();
    } else {
      next_scheduled_ms = now_ms + 500;  // kFailedFirRetryIntervalMs
    }
    return true;
  }
};

void TestFirstRequestAlwaysPasses() {
  ReceiverModel r;
  CHECK(r.TrySend(1000, false));
}

void TestFloorDominatesShortRttInterval() {
  ReceiverModel r;
  // Low RTT: RTT-scaled cooldown is 300 ms, but the hard floor is 550.
  CHECK(r.TrySend(1000, false));   // first success at t=1000
  CHECK(!r.TrySend(1100, false));  // 100 ms later: blocked
  CHECK(!r.TrySend(1299, false));  // 299 ms: blocked (RTT cooldown)
  CHECK(!r.TrySend(1300, false));  // 300 ms: RTT cooldown passed but floor!
  CHECK(!r.TrySend(1549, false));  // 549 ms: floor still active
  CHECK(r.TrySend(1550, false));   // exactly 550 ms: admitted
}

void TestHighRttIntervalExceedsFloor() {
  ReceiverModel r;
  r.rtt_ms = 250;  // RTT-scaled: 750 ms > 550 floor — the longer one wins.
  CHECK(r.TrySend(1000, false));
  CHECK(!r.TrySend(1550, false));  // floor passed but RTT cooldown active
  CHECK(!r.TrySend(1749, false));
  CHECK(r.TrySend(1750, false));   // 750 ms: admitted
}

void TestFailedKeyFrameBypass() {
  ReceiverModel r;
  CHECK(r.TrySend(1000, false));  // success at t=1000
  // Bypass requested early: before half the floor (275 ms) it must NOT open.
  CHECK(!r.TrySend(1100, true));
  CHECK(!r.TrySend(1274, true));
  // At exactly half the floor the bypass opens even though the RTT cooldown
  // (300 ms) and the hard floor (550 ms) both still block normal requests.
  CHECK(r.TrySend(1275, true));
}

void TestFailedKeyFrameBypassNeverBelowHalfFloor() {
  ReceiverModel r;
  r.rtt_ms = 250;  // long cooldown — bypass still bounded at half floor only
  CHECK(r.TrySend(1000, false));
  CHECK(!r.TrySend(1274, true));
  CHECK(r.TrySend(1275, true));
}

void TestSendFailureBackoff() {
  ReceiverModel r;
  // Admitted attempt at t=1000 but the transport fails: no IDR is produced,
  // so last_success stays 0 and only the 500 ms failure backoff applies.
  CHECK(r.TrySend(1000, false, /*send_succeeds=*/false));
  CHECK(!r.TrySend(1200, false));  // failure backoff active
  CHECK(r.TrySend(1500, false));   // backoff expired; floor irrelevant (no
                                   // successful FIR has ever been injected)
  // Once a success lands, the floor anchors on it even across later failures.
  ReceiverModel r2;
  CHECK(r2.TrySend(1000, false));  // success at 1000
  CHECK(r2.TrySend(1550, false, false));  // admitted at floor edge, fails
  // Failure backoff expires at 2050 but the floor from the t=1000 success
  // is already past; the failure backoff governs alone.
  CHECK(!r2.TrySend(2049, false));
  CHECK(r2.TrySend(2050, false));
}

void TestStormScenario() {
  // The exact storm the throttle exists for: sustained loss on a low-RTT
  // path generates soft-stall/hard-timeout/NACK-overflow triggers in rapid
  // succession. Without the floor the RTT-scaled interval allows a FIR every
  // 300 ms; with the floor the injection rate is capped at ~1.8/s.
  ReceiverModel r;
  int64_t now = 1000;
  int sent = 0;
  // Simulate 10 seconds of trigger pressure at 5 ms cadence (the receiver's
  // Process tick), every tick asking for a keyframe.
  for (int64_t end = now + 10000; now < end; now += 5) {
    if (r.TrySend(now, false)) ++sent;
  }
  // Floor 550 ms -> at most ceil(10000/550)+1 = 20 sends; without the floor
  // the 300 ms cooldown would allow ~34.
  CHECK(sent <= 20);
  CHECK(sent >= 17);  // and it does not over-throttle either
  std::printf("storm test: %d FIRs in 10 s (floor-bounded)\n", sent);
}

void TestFloorIsBypassIndependent() {
  // Even with bypass pressure on EVERY tick the half-floor bound holds:
  // bypass at 275, success restarts the clock, next bypass at +275, etc.
  ReceiverModel r;
  int64_t now = 1000;
  int sent = 0;
  for (int64_t end = now + 10000; now < end; now += 5) {
    if (r.TrySend(now, true)) ++sent;  // bypass requested every tick
  }
  // Worst case: one send per 275 ms -> ceil(10000/275)+1 = 38. The point of
  // the bypass bound: it cannot exceed that, and normal operation stays at
  // the full floor. The key invariant: never faster than half the floor.
  CHECK(sent <= 38);
  // Sanity: bypass pressure does produce faster recovery than normal floor.
  CHECK(sent >= 30);
  std::printf("bypass-pressure test: %d FIRs in 10 s (half-floor-bounded)\n",
              sent);
}

void TestEnvOverride() {
  // The env override is process-lifetime static; verify the default here.
  CHECK(video_recovery::MinKeyFrameRequestIntervalMs() == 550);
}

}  // namespace

int main() {
  TestFirstRequestAlwaysPasses();
  TestFloorDominatesShortRttInterval();
  TestHighRttIntervalExceedsFloor();
  TestFailedKeyFrameBypass();
  TestFailedKeyFrameBypassNeverBelowHalfFloor();
  TestSendFailureBackoff();
  TestStormScenario();
  TestFloorIsBypassIndependent();
  TestEnvOverride();

  if (failures == 0) {
    std::printf("ALL FIR THROTTLE TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
