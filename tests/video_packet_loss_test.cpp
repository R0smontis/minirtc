#include "video_packet_loss.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
using minirtc::VideoPacketLoss;

void Check(float actual, float expected) {
  if (std::abs(actual - expected) <= 1e-6f) return;
  std::fprintf(stderr, "video loss: expected %.7f, got %.7f\n", expected,
               actual);
  std::abort();
}

void SwitchDisplays() {
  VideoPacketLoss rate;
  VideoPacketLoss::Stream a, b;
  rate.Observe(a, 1, 54999);
  rate.Observe(a, 1, 55000);
  rate.Observe(b, 2, 1234);
  rate.Observe(b, 2, 1235);
  rate.Observe(a, 1, 55001);
  Check(rate.Sample(), 0);
  Check(rate.Sample(), 0);
  rate.Observe(b, 2, 1236);
  rate.Observe(a, 1, 55002);
  Check(rate.Sample(), 0);
  // A new SSRC on the same receiver starts at a new random position.
  rate.Observe(a, 3, 16000);
  rate.Observe(a, 3, 16001);
  Check(rate.Sample(), 0);
}

void LatePackets() {
  VideoPacketLoss rate;
  VideoPacketLoss::Stream a, b;
  rate.Observe(a, 1, 120);
  rate.Observe(b, 2, 120);
  rate.Observe(a, 1, 123);  // Two missing.
  rate.Observe(b, 2, 121);
  rate.Observe(b, 2, 122);
  rate.Observe(a, 1, 121);
  rate.Observe(a, 1, 121);  // Duplicate cannot refund 122.
  rate.Observe(a, 1, 120);
  Check(rate.Sample(), 1.0f / 7);
  rate.Observe(b, 2, 124);  // One missing in this report.
  rate.Observe(a, 1, 122);  // Belongs to the previous report.
  Check(rate.Sample(), 0.5f);
  rate.Observe(a, 1, 125);
  rate.Observe(a, 1, 126);
  rate.Observe(a, 1, 124);
  Check(rate.Sample(), 0);
}

void WrapAndBurst() {
  VideoPacketLoss rate;
  VideoPacketLoss::Stream a;
  rate.Observe(a, 7, 65534);
  rate.Observe(a, 7, 0);
  rate.Observe(a, 7, 65535);
  rate.Observe(a, 7, 2);
  Check(rate.Sample(), 0.2f);
  for (unsigned n = 3; n < 200000; ++n)
    rate.Observe(a, 7, static_cast<uint16_t>(n));
  Check(rate.Sample(), 0);
  rate.Observe(a, 7, static_cast<uint16_t>(200999));
  rate.Observe(a, 7, static_cast<uint16_t>(200998));
  Check(rate.Sample(), 998.0f / 1000);
}
}  // namespace

int main() {
  SwitchDisplays();
  LatePackets();
  WrapAndBurst();
  std::puts("PASS: per-display RTP loss, stream changes, reordering and wrap");
}
