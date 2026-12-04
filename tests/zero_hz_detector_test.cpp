// Standalone unit test + microbenchmark for ZeroHzFrameDetector.
// Compile: clang++ -std=c++17 -O2 -I src -I src/api tests/zero_hz_detector_test.cpp -o /tmp/zero_hz_test
//
// Verifies: all state transitions, 32x32 change detection at 4K, heartbeat
// cadence, keyframe override, geometry change reset, and measures the exact
// per-frame hashing cost in microseconds on a real 3840x2160 NV12 buffer.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#ifdef _MSC_VER
#include <intrin.h>
#endif

#include "transport/zero_hz_frame_detector.h"

// Prevent the compiler from eliminating benchmark loops whose results are
// technically observable but cheap to constant-fold away.
template <typename T>
inline void DoNotOptimize(T& value) {
#ifdef _MSC_VER
  volatile auto sink = reinterpret_cast<uintptr_t>(&value);
  (void)sink;
  _ReadWriteBarrier();
#else
  asm volatile("" : "+r,m"(value) : : "memory");
#endif
}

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

struct Nv12Buffer {
  std::vector<uint8_t> bytes;
  MiniRtcVideoFrame frame{};
  Nv12Buffer(uint32_t w, uint32_t h, uint8_t fill = 0)
      : bytes(static_cast<size_t>(w) * h * 3 / 2, fill) {
    frame.data = reinterpret_cast<const char*>(bytes.data());
    frame.size = bytes.size();
    frame.width = w;
    frame.height = h;
  }
  uint8_t* y() { return bytes.data(); }
  uint8_t* uv() { return bytes.data() + frame.width * frame.height; }
};

void TestArmedEncoding() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  // First frame always encodes.
  CHECK(d.Evaluate(&f.frame, nullptr, 0, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  // Identical frames while armed still encode (enter_ms not reached).
  for (int t = 16; t < 1000; t += 16) {
    CHECK(d.Evaluate(&f.frame, nullptr, t, false) ==
          ZeroHzFrameDetector::Verdict::kEncode);
  }
  CHECK(!d.idle());
}

void TestIdleEntryAndDrop() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  CHECK(d.Evaluate(&f.frame, nullptr, 0, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  // Cross the 1000 ms entry threshold with identical content.
  CHECK(d.Evaluate(&f.frame, nullptr, 1000, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.idle());
  // Subsequent identical frames drop...
  CHECK(d.Evaluate(&f.frame, nullptr, 1016, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.Evaluate(&f.frame, nullptr, 1032, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
}

void TestHeartbeatCadence() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  CHECK(d.Evaluate(&f.frame, nullptr, 1000, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);  // enters idle
  // heartbeat due at 1500 (last heartbeat stamped at idle entry, 1000).
  CHECK(d.Evaluate(&f.frame, nullptr, 1499, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.Evaluate(&f.frame, nullptr, 1500, false) ==
          ZeroHzFrameDetector::Verdict::kHeartbeat);
  CHECK(d.Evaluate(&f.frame, nullptr, 1999, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.Evaluate(&f.frame, nullptr, 2000, false) ==
          ZeroHzFrameDetector::Verdict::kHeartbeat);
  CHECK(d.idle());
}

void TestInstantWake() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  d.Evaluate(&f.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());
  // Flip ONE pixel exactly on the sample grid.
  f.y()[0] ^= 0x40;
  CHECK(d.Evaluate(&f.frame, nullptr, 1010, false) ==
          ZeroHzFrameDetector::Verdict::kEncode);  // zero added latency
  CHECK(!d.idle());
}

void TestKeyframeOverride() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  d.Evaluate(&f.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());
  // A pending keyframe must never be suppressed while idle.
  CHECK(d.Evaluate(&f.frame, nullptr, 1010, true) ==
          ZeroHzFrameDetector::Verdict::kEncode);
  // Idle cadence state persists: the keyframe counted as this interval's
  // heartbeat, so the next unchanged frame drops again.
  CHECK(d.Evaluate(&f.frame, nullptr, 1030, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.idle());
}

void TestGeometryChange() {
  ZeroHzFrameDetector d;
  Nv12Buffer small(640, 480, 7), big(1280, 720, 7);
  d.Evaluate(&small.frame, nullptr, 0, false);
  d.Evaluate(&small.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());
  // Geometry change resets cleanly and encodes immediately even though
  // content fill bytes are identical.
  CHECK(d.Evaluate(&big.frame, nullptr, 1010, false) ==
          ZeroHzFrameDetector::Verdict::kEncode);
  CHECK(!d.idle());
  // And the idle clock restarts from the geometry change.
  CHECK(d.Evaluate(&big.frame, nullptr, 1100, false) ==
          ZeroHzFrameDetector::Verdict::kEncode);
}

void Test32x32CursorDetectionAt4K() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(3840, 2160, 100);
  d.Evaluate(&f.frame, nullptr, 0, false);
  d.Evaluate(&f.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());

  // Simulate a 32x32 cursor appearing at several adversarial positions,
  // including offsets that straddle sample grid lines.
  const int positions[][2] = {
      {0, 0}, {17, 23}, {1000, 500}, {3840 - 32, 2160 - 32}, {1919, 1079}};
  for (auto& pos : positions) {
    // Write a 32x32 block of inverted pixels into the Y plane.
    for (int dy = 0; dy < 32; ++dy) {
      for (int dx = 0; dx < 32; ++dx) {
        const size_t idx =
            static_cast<size_t>(pos[1] + dy) * 3840 + (pos[0] + dx);
        f.y()[idx] ^= 0xFF;
      }
    }
    const auto verdict = d.Evaluate(&f.frame, nullptr, 1010, false);
    if (verdict != ZeroHzFrameDetector::Verdict::kEncode) {
      std::printf("FAIL 32x32 at (%d,%d) not detected\n", pos[0], pos[1]);
      ++failures;
    }
    // restore + re-idle for the next position
    for (int dy = 0; dy < 32; ++dy) {
      for (int dx = 0; dx < 32; ++dx) {
        const size_t idx =
            static_cast<size_t>(pos[1] + dy) * 3840 + (pos[0] + dx);
        f.y()[idx] ^= 0xFF;
      }
    }
    // fast-forward content static again past enter_ms
    d.Evaluate(&f.frame, nullptr, 1010 + 16, false);
    d.Evaluate(&f.frame, nullptr, 1010 + 16 + 1000, false);
    CHECK(d.idle());
  }
}

void TestSubStrideSpeckBoundedStaleness() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(3840, 2160, 100);
  d.Evaluate(&f.frame, nullptr, 0, false);
  d.Evaluate(&f.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());
  // A 1x1 pixel change at a non-grid position can be missed by the sample
  // scan (documented behavior), but the heartbeat bounds the staleness:
  // at the next heartbeat the changed signature is adopted and transmitted.
  f.y()[16 * 3840 + 16 + 1] ^= 0xFF;  // (17,16): x=17 is off the 32-grid
  const auto verdict = d.Evaluate(&f.frame, nullptr, 1010, false);
  // Either detected (if it happens to hit a grid point after position
  // folding) or dropped — but NEVER crash, and heartbeat at 1500 must fire.
  (void)verdict;
  CHECK(d.Evaluate(&f.frame, nullptr, 1500, false) ==
          ZeroHzFrameDetector::Verdict::kHeartbeat);
}

void TestChromaOnlyChange() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  d.Evaluate(&f.frame, nullptr, 1000, false);  // idle
  CHECK(d.idle());
  // Pure U (Cb) change must wake.
  f.uv()[0] ^= 0x80;
  CHECK(d.Evaluate(&f.frame, nullptr, 1010, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  // Re-enter idle, then verify pure V (Cr, odd byte) change also wakes.
  d.Evaluate(&f.frame, nullptr, 1026, false);
  CHECK(d.Evaluate(&f.frame, nullptr, 2026, false) ==
        ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.idle());
  f.uv()[1] ^= 0x80;
  CHECK(d.Evaluate(&f.frame, nullptr, 2036, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
}

void Benchmark4K() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(3840, 2160, 100);

  const int iterations = 200;
  // Warm the cache the way capture does: write once.
  f.y()[0] = 42;

  const auto start = std::chrono::steady_clock::now();
  uint64_t accum = 0;
  for (int i = 0; i < iterations; ++i) {
    accum += ZeroHzFrameDetector::HashPlaneStrided(
        f.y(), 3840, 2160, 3840, 32, 32);
    DoNotOptimize(accum);
    accum += ZeroHzFrameDetector::HashPlaneStrided(
        f.uv(), 3840, 1080, 3840, 32, 32);
    DoNotOptimize(accum);
  }
  const auto end = std::chrono::steady_clock::now();
  const double us_per_frame =
      std::chrono::duration_cast<std::chrono::nanoseconds>(end - start)
          .count() /
      1000.0 / iterations;

  // Cold-ish measurement: flush by touching a large dummy buffer between
  // iterations is impractical here; report the warm figure as the realistic
  // post-capture cost, and also measure strides 32/16 for comparison.
  const size_t samples = d.SampleCount(3840, 2160) + d.SampleCount(3840, 1080);
  std::printf("BENCH 4K NV12 strided hash (32/32, Y+UV): %.2f us/frame "
              "(%zu samples, accum=%llx)\n",
              us_per_frame, samples, (unsigned long long)accum);

  const auto start2 = std::chrono::steady_clock::now();
  for (int i = 0; i < iterations; ++i) {
    accum += ZeroHzFrameDetector::HashPlaneStrided(
        f.y(), 3840, 2160, 3840, 32, 16);
    DoNotOptimize(accum);
  }
  const auto end2 = std::chrono::steady_clock::now();
  const double us2 =
      std::chrono::duration_cast<std::chrono::nanoseconds>(end2 - start2)
          .count() /
      1000.0 / iterations;
  std::printf("BENCH 4K Y-only stride 32/16: %.2f us/frame\n", us2);

  // Full-plane comparison for context (what we are avoiding).
  const auto start3 = std::chrono::steady_clock::now();
  for (int i = 0; i < iterations; ++i) {
    accum += ZeroHzFrameDetector::HashPlaneStrided(
        f.y(), 3840, 2160, 3840, 1, 1);
    DoNotOptimize(accum);
  }
  const auto end3 = std::chrono::steady_clock::now();
  const double us3 =
      std::chrono::duration_cast<std::chrono::nanoseconds>(end3 - start3)
          .count() /
      1000.0 / iterations;
  std::printf("BENCH 4K full Y-plane hash (stride 1/1, REJECTED design): "
              "%.2f us/frame\n",
              us3);

  // Hard requirement: strided hashing must fit the capture-thread budget.
  CHECK(us_per_frame < 150.0);
}

void TestPackedCpuFrameRequiredSize() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  // Truncated frame must not crash and must not suppress.
  MiniRtcVideoFrame truncated = f.frame;
  truncated.size = 10;
  CHECK(d.Evaluate(&truncated, nullptr, 0, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
}

void TestCpuNv12Native() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  // Build a cpu_nv12 native descriptor over the same storage.
  MiniRtcNativeVideoFrame native{};
  native.struct_size = sizeof(native);
  native.type = MiniRtcNativeVideoFrameCpuNv12;
  native.width = 640;
  native.height = 480;
  native.payload.cpu_nv12.y_plane = f.y();
  native.payload.cpu_nv12.uv_plane = f.uv();
  native.payload.cpu_nv12.y_stride = 640;
  native.payload.cpu_nv12.uv_stride = 640;
  CHECK(d.Evaluate(&f.frame, &native, 0, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  CHECK(d.Evaluate(&f.frame, &native, 1000, false) ==
          ZeroHzFrameDetector::Verdict::kDrop);
  CHECK(d.idle());
  f.y()[32 * 3] ^= 0xFF;  // on-grid change
  CHECK(d.Evaluate(&f.frame, &native, 1010, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
}

// Crisp-refresh state machine: the one-shot quality refresh must fire
// exactly once after motion settles, never loop while static, and re-arm
// only after fresh motion. Frame cadence in these tests is 16 ms (~60fps).
void TestCrispRefreshFiresOnceAfterSettle() {
  ZeroHzFrameDetector d;  // default config: refresh_frames=10, crisp on
  Nv12Buffer f(640, 480, 7);
  // First frame: geometry/first frame, never a refresh.
  CHECK(d.Evaluate(&f.frame, nullptr, 0, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  // Motion: flip an on-grid pixel so the hash changes.
  f.y()[0] ^= 0xFF;
  CHECK(d.Evaluate(&f.frame, nullptr, 16, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);  // arms refresh
  // Identical frames 1..9: still plain kEncode.
  for (int i = 1; i <= 9; ++i) {
    CHECK(d.Evaluate(&f.frame, nullptr, 16 + i * 16, false) ==
          ZeroHzFrameDetector::Verdict::kEncode);
  }
  // The 10th consecutive identical frame is the refresh.
  CHECK(d.Evaluate(&f.frame, nullptr, 16 + 10 * 16, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh);
  // Frame 11+: consumed — never again while static.
  for (int i = 11; i <= 30; ++i) {
    const auto v = d.Evaluate(&f.frame, nullptr, 16 + i * 16, false);
    CHECK(v == ZeroHzFrameDetector::Verdict::kEncode ||
          v == ZeroHzFrameDetector::Verdict::kDrop);
    CHECK(v != ZeroHzFrameDetector::Verdict::kQualityRefresh);
  }
}

void TestCrispRefreshNoLoopWhileStatic() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  f.y()[0] ^= 0xFF;
  d.Evaluate(&f.frame, nullptr, 16, false);  // motion, arms
  for (int i = 1; i <= 10; ++i)
    d.Evaluate(&f.frame, nullptr, 16 + i * 16, false);  // fires at i=10
  // Drive all the way into idle and through several heartbeats.
  int refreshes = 0;
  for (int t = 200; t < 5000; t += 16) {
    if (d.Evaluate(&f.frame, nullptr, t, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh) {
      ++refreshes;
    }
  }
  CHECK(refreshes == 0);
  CHECK(d.idle());
}

void TestCrispRefreshRearmAfterNewMotion() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  f.y()[0] ^= 0xFF;
  d.Evaluate(&f.frame, nullptr, 16, false);
  for (int i = 1; i <= 10; ++i)
    d.Evaluate(&f.frame, nullptr, 16 + i * 16, false);
  // First refresh consumed. New motion re-arms.
  f.y()[32] ^= 0xFF;
  CHECK(d.Evaluate(&f.frame, nullptr, 500, false) ==
        ZeroHzFrameDetector::Verdict::kEncode);
  int64_t t = 500;
  bool fired = false;
  for (int i = 1; i <= 12; ++i) {
    if (d.Evaluate(&f.frame, nullptr, t + i * 16, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh) {
      fired = true;
      CHECK(i == 10);  // exactly the threshold again
    }
  }
  CHECK(fired);
}

void TestCrispRefreshNeverOnStaticStartup() {
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  // No motion ever happens: the first frame is a repaint (geometry), and
  // refresh must NEVER arm — a static screen must not loop-refresh.
  int refreshes = 0;
  for (int t = 0; t < 3000; t += 16) {
    if (d.Evaluate(&f.frame, nullptr, t, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh) {
      ++refreshes;
    }
  }
  CHECK(refreshes == 0);
}

void TestCrispRefreshDisabledByConfig() {
  ZeroHzFrameDetector::Config config;
  config.crisp_refresh = false;
  ZeroHzFrameDetector d(config);
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  f.y()[0] ^= 0xFF;
  d.Evaluate(&f.frame, nullptr, 16, false);
  int refreshes = 0;
  for (int i = 1; i <= 30; ++i) {
    if (d.Evaluate(&f.frame, nullptr, 16 + i * 16, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh) {
      ++refreshes;
    }
  }
  CHECK(refreshes == 0);
}

void TestCrispRefreshBeforeIdleEntry() {
  // The refresh must land BEFORE the 1000 ms idle entry: at 60 fps the
  // 10-frame threshold is ~167 ms, so the refined frame is already encoded
  // long before the detector drops into heartbeat cadence.
  ZeroHzFrameDetector d;
  Nv12Buffer f(640, 480, 7);
  d.Evaluate(&f.frame, nullptr, 0, false);
  f.y()[0] ^= 0xFF;
  d.Evaluate(&f.frame, nullptr, 16, false);
  int64_t refresh_ms = -1;
  for (int i = 1; i <= 60; ++i) {
    if (d.Evaluate(&f.frame, nullptr, 16 + i * 16, false) ==
        ZeroHzFrameDetector::Verdict::kQualityRefresh) {
      refresh_ms = 16 + i * 16;
      break;
    }
  }
  CHECK(refresh_ms > 0 && refresh_ms < 1000);
  CHECK(!d.idle());
}

}  // namespace

int main() {
  TestArmedEncoding();
  TestIdleEntryAndDrop();
  TestHeartbeatCadence();
  TestInstantWake();
  TestKeyframeOverride();
  TestGeometryChange();
  Test32x32CursorDetectionAt4K();
  TestSubStrideSpeckBoundedStaleness();
  TestChromaOnlyChange();
  TestPackedCpuFrameRequiredSize();
  TestCpuNv12Native();
  TestCrispRefreshFiresOnceAfterSettle();
  TestCrispRefreshNoLoopWhileStatic();
  TestCrispRefreshRearmAfterNewMotion();
  TestCrispRefreshNeverOnStaticStartup();
  TestCrispRefreshDisabledByConfig();
  TestCrispRefreshBeforeIdleEntry();
  Benchmark4K();

  if (failures == 0) {
    std::printf("ALL TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
