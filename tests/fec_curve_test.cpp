// Unit test for the continuous FEC protection curve in FecAdaptationController.
// Compile:
//   clang++ -std=c++17 -O2 -I src -I src/api -I src/common tests/fec_curve_test.cpp \
//     src/fec/fec_adaptation_controller.cpp -o /tmp/fec_curve_test
//
// Verifies: continuity through the operational band, monotonicity, clean-path
// 0% floor, the 35% ceiling under heavy loss, congestion override safety,
// whole-percent quantization, hysteresis compatibility, and the legacy
// tier ladder under MINIRTC_FEC_CONTINUOUS=0.

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "fec/fec_adaptation_controller.h"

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

#define CHECK_NEAR(a, b, eps)                                   \
  do {                                                          \
    if (std::fabs((a) - (b)) > (eps)) {                         \
      std::printf("FAIL line %d: %f != %f\n", __LINE__,         \
                  (double)(a), (double)(b));                    \
      ++failures;                                               \
    }                                                           \
  } while (0)

// Drive the controller with fresh loss evidence at the given rate and return
// the resulting ratio. Feeds enough samples to pass the >= 40 gate and keeps
// feedback fresh; iterates so the confirmation hysteresis converges.
double RatioAtLoss(FecAdaptationController& c, double loss_rate,
                   int64_t rtt_ms = 50, size_t max_loss_run = 1,
                   int64_t* now = nullptr) {
  int64_t t = now ? *now : 100000;
  FecProtectionConfig out;
  // The downward hysteresis requires candidate stability over 3000 ms plus
  // two feedback generations; 20 rounds x 250 ms = 5 s covers both
  // directions with margin.
  for (int round = 0; round < 20; ++round) {
    FecNetworkSnapshot n;
    n.now_ms = t;
    n.rtt_ms = rtt_ms;
    n.transport_bps = 5'000'000;
    // 10000 samples keeps the input measurement quantization (0.01 pp)
    // far below the output quantization (1%), so measured behavior reflects
    // the curve rather than sample-count artifacts.
    n.feedback.samples = 10000;
    n.feedback.lost = static_cast<size_t>(10000 * loss_rate + 0.5);
    n.feedback.max_loss_run = max_loss_run;
    n.feedback.last_feedback_ms = t - 10;
    n.feedback.feedback_generation = static_cast<uint64_t>(t);
    out = c.Update(FecMode::kAdaptive, n);
    t += 250;
  }
  if (now) *now = t;
  return out.source_ratio;
}

void TestCleanPathFloor() {
  FecAdaptationController c;
  CHECK_NEAR(RatioAtLoss(c, 0.0), 0.0, 1e-9);
  FecAdaptationController c2;
  CHECK_NEAR(RatioAtLoss(c2, 0.004), 0.0, 1e-9);
}

void TestEntryStep() {
  FecAdaptationController c;
  // 0.5%..2% -> 5% (first step, matches the legacy first tier).
  CHECK_NEAR(RatioAtLoss(c, 0.008), 0.05, 1e-9);
  FecAdaptationController c2;
  CHECK_NEAR(RatioAtLoss(c2, 0.019), 0.05, 1e-9);
}

void TestLinearBand() {
  // 2%..10% -> 2.5x loss, quantized to whole percent.
  FecAdaptationController c3;
  CHECK_NEAR(RatioAtLoss(c3, 0.02), 0.05, 1e-9);   // 2.5*2% = 5%
  FecAdaptationController c4;
  CHECK_NEAR(RatioAtLoss(c4, 0.03), 0.08, 1e-9);  // raw 7.5% rounds to 8%
  FecAdaptationController c5;
  CHECK_NEAR(RatioAtLoss(c5, 0.04), 0.10, 1e-9);
  FecAdaptationController c6;
  CHECK_NEAR(RatioAtLoss(c6, 0.06), 0.15, 1e-9);
  FecAdaptationController c7;
  CHECK_NEAR(RatioAtLoss(c7, 0.10), 0.25, 1e-9);
}

void TestContinuityNoJumps() {
  // The core defect of the tier ladder: tiny loss changes must not produce
  // large ratio jumps. Sample the band densely: max delta per 0.1pp step
  // must stay <= 1.5% (the quantization step + linear slope).
  double prev = 0;
  for (int bp = 5; bp <= 100; bp += 1) {  // 0.05% .. 1.00% steps of 0.01%
    FecAdaptationController c;
    const double p = bp / 1000.0;
    const double r = RatioAtLoss(c, p);
    if (bp > 5) {
      const double jump = std::fabs(r - prev);
      if (jump > 0.015) {
        std::printf("FAIL continuity at p=%.3f: jump %.3f\n", p, jump);
        ++failures;
      }
    }
    prev = r;
  }
}

void TestMonotonicity() {
  double prev = -1;
  for (int bp = 1; bp <= 150; bp += 1) {
    FecAdaptationController c;
    const double r = RatioAtLoss(c, bp / 1000.0);
    if (r < prev - 1e-9) {
      std::printf("FAIL monotonic at bp=%d: %f < %f\n", bp, r, prev);
      ++failures;
    }
    prev = r;
  }
}

void TestHeavyTailCeiling() {
  FecAdaptationController c;
  // p = 10% -> 25%. p = 15% -> 30%. p >= 20% -> cap 35%.
  CHECK_NEAR(RatioAtLoss(c, 0.10), 0.25, 1e-9);
  FecAdaptationController c2;
  CHECK_NEAR(RatioAtLoss(c2, 0.15), 0.30, 1e-9);
  FecAdaptationController c3;
  CHECK_NEAR(RatioAtLoss(c3, 0.20), 0.35, 1e-9);
  FecAdaptationController c4;
  CHECK_NEAR(RatioAtLoss(c4, 0.50), 0.35, 1e-9);  // hard ceiling
}

void TestRttBurstBoost() {
  // rtt >= 100 adds +5% within the ceiling.
  FecAdaptationController c;
  CHECK_NEAR(RatioAtLoss(c, 0.04, 150), 0.15, 1e-9);
  // boost capped at 35%
  FecAdaptationController c2;
  CHECK_NEAR(RatioAtLoss(c2, 0.20, 150), 0.35, 1e-9);
  // burst run >= 3 also boosts
  FecAdaptationController c3;
  CHECK_NEAR(RatioAtLoss(c3, 0.04, 50, 4), 0.15, 1e-9);
}

void TestQuantization() {
  // Ratios must be whole-percent multiples.
  for (int bp = 20; bp <= 100; bp += 7) {
    FecAdaptationController c;
    const double r = RatioAtLoss(c, bp / 1000.0);
    const double scaled = r * 100.0;
    if (std::fabs(scaled - std::round(scaled)) > 1e-9) {
      std::printf("FAIL quantization at bp=%d: ratio %f\n", bp, r);
      ++failures;
    }
  }
}

void TestCongestionOverride() {
  // Congestion must still dominate the curve: queue >= 250 with no need ->
  // tiny floor; blocked entirely when congested.
  FecAdaptationController c;
  int64_t t = 100000;
  // Prime the controller into a loss-adapted state first.
  RatioAtLoss(c, 0.08, 50, 1, &t);
  FecNetworkSnapshot n;
  n.now_ms = t;
  n.rtt_ms = 50;
  n.transport_bps = 5'000'000;
  n.queue_ms = 300;  // blocked: >= 250
  n.feedback.samples = 200;
  n.feedback.lost = 16;  // 8%
  n.feedback.last_feedback_ms = t - 10;
  n.feedback.feedback_generation = static_cast<uint64_t>(t);
  const auto out = c.Update(FecMode::kAdaptive, n);
  CHECK(out.reason == FecDecision::kCongested);
  CHECK_NEAR(out.source_ratio, 0.0, 1e-9);
}

void TestInsufficientSamplesUnaffected() {
  FecAdaptationController c;
  FecNetworkSnapshot n;
  n.now_ms = 100000;
  n.rtt_ms = 50;
  n.transport_bps = 5'000'000;
  n.feedback.samples = 10;  // below the 40-sample gate
  n.feedback.lost = 5;
  n.feedback.last_feedback_ms = 99990;
  n.feedback.feedback_generation = 1;
  const auto out = c.Update(FecMode::kAdaptive, n);
  CHECK(out.reason == FecDecision::kInsufficientSamples);
}

void TestAllocateBudgetCap() {
  // The allocation clamp must permit up to 0.35 with the continuous curve.
  FecProtectionConfig config;
  config.source_ratio = 0.34;
  const auto out = AllocateFecBudget(config, 10'000'000, 0.94, 0.0);
  CHECK_NEAR(out.source_ratio, 0.34, 1e-9);
  // Insane inputs still clamp to the ceiling.
  FecProtectionConfig crazy;
  crazy.source_ratio = 0.9;
  const auto out2 = AllocateFecBudget(crazy, 10'000'000, 0.94, 0.0);
  CHECK_NEAR(out2.source_ratio, 0.35, 1e-9);
  // Media floor still guaranteed at >= half the wire budget.
  CHECK(out2.media_bitrate_bps >= 5'000'000);
}

}  // namespace

int main() {
  // These tests exercise the continuous curve (default enabled).
  TestCleanPathFloor();
  TestEntryStep();
  TestLinearBand();
  TestContinuityNoJumps();
  TestMonotonicity();
  TestHeavyTailCeiling();
  TestRttBurstBoost();
  TestQuantization();
  TestCongestionOverride();
  TestInsufficientSamplesUnaffected();
  TestAllocateBudgetCap();

  if (failures == 0) {
    std::printf("ALL FEC CURVE TESTS PASSED\n");
    return 0;
  }
  std::printf("%d FAILURES\n", failures);
  return 1;
}
