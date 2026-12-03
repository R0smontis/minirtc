#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "common/copy_on_write_buffer.h"
#include "fec/rtp_fec.h"
#include "rtp/rtp_packet/rtp_packet.h"
#include "rtp/rtp_packet/rtp_packet_h264.h"

using namespace minirtc;

int main() {
  // 1. CopyOnWriteBuffer 16-byte alignment, COW, and in-place reuse.
  {
    std::vector<uint8_t> raw(1200);
    for (size_t i = 0; i < raw.size(); ++i) raw[i] = static_cast<uint8_t>(i);
    CopyOnWriteBuffer a(raw.data(), raw.size());
    if (reinterpret_cast<uintptr_t>(a.data()) % 16 != 0) {
      std::fprintf(stderr, "FAIL: COW payload not 16-byte aligned\n");
      return 1;
    }
    const uint8_t* ptr_a = a.data();
    CopyOnWriteBuffer b = a;
    if (b.data() != ptr_a) {
      std::fprintf(stderr, "FAIL: COW copy did not share storage\n");
      return 1;
    }
    b[5] = 0xAA;
    if (b.data() == ptr_a || a[5] != raw[5] || b[5] != 0xAA) {
      std::fprintf(stderr, "FAIL: COW detach broken\n");
      return 1;
    }
    raw[0] = 0x55;
    b.SetData(raw.data(), 600);
    const uint8_t* reused_ptr = b.data();
    if (b.size() != 600 || b[0] != 0x55) {
      std::fprintf(stderr, "FAIL: SetData mismatch\n");
      return 1;
    }
    // Unique buffer with capacity >= new size reuses allocation in place.
    b.SetData(raw.data(), 500);
    if (b.data() != reused_ptr || b.size() != 500) {
      std::fprintf(stderr, "FAIL: unique SetData did not reuse allocation\n");
      return 1;
    }
  }

  // 2. Zero-copy RtpPacket::Build(CopyOnWriteBuffer).
  {
    uint8_t wire[64]{};
    wire[0] = 0x80;
    wire[1] = 96;
    wire[2] = 0x12;
    wire[3] = 0x34;
    wire[4] = 0x00;
    wire[5] = 0x01;
    wire[6] = 0x02;
    wire[7] = 0x03;
    wire[8] = 0x11;
    wire[9] = 0x22;
    wire[10] = 0x33;
    wire[11] = 0x44;
    wire[12] = (1 << 5) | 5;  // NALU IDR header
    CopyOnWriteBuffer buf(wire, sizeof(wire));
    const uint8_t* orig_ptr = buf.data();

    RtpPacket pkt;
    if (!pkt.Build(buf) || pkt.Buffer().data() != orig_ptr ||
        pkt.SequenceNumber() != 0x1234 || pkt.Ssrc() != 0x11223344) {
      std::fprintf(stderr, "FAIL: zero-copy RtpPacket::Build(COW) failed\n");
      return 1;
    }

    RtpPacketH264 h264;
    if (!h264.Build(pkt.Buffer()) || h264.Buffer().data() != orig_ptr ||
        !h264.GetFrameHeaderInfo()) {
      std::fprintf(stderr, "FAIL: zero-copy RtpPacketH264::Build(COW) failed\n");
      return 1;
    }
  }

  // 3. Benchmark RtpFecReceiver with 64 active blocks and full 512 source cache.
  {
    constexpr uint32_t kMediaSsrc = 0x1001;
    constexpr uint32_t kRepairSsrc = 0x2002;
    constexpr uint8_t kMediaPt = 96;
    RtpFecSender sender;
    RtpFecReceiver receiver(kMediaSsrc, kRepairSsrc, kMediaPt);
    FecProtectionConfig cfg{};
    cfg.source_ratio = 0.25;
    sender.SetProtection(cfg, 1000);

    std::vector<uint8_t> pkt(1100, 0x33);
    pkt[0] = 0x80;
    pkt[1] = kMediaPt;
    pkt[8] = (kMediaSsrc >> 24) & 0xff;
    pkt[9] = (kMediaSsrc >> 16) & 0xff;
    pkt[10] = (kMediaSsrc >> 8) & 0xff;
    pkt[11] = kMediaSsrc & 0xff;

    uint16_t seq = 1;
    uint32_t ts = 90000;
    int64_t now_ms = 1000;
    // Populate ~64 active blocks (only repair packets arrive so blocks stay incomplete).
    for (int blk = 0; blk < 64; ++blk) {
      ts += 3000;
      pkt[4] = (ts >> 24) & 0xff;
      pkt[5] = (ts >> 16) & 0xff;
      pkt[6] = (ts >> 8) & 0xff;
      pkt[7] = ts & 0xff;
      FecSymbols repairs;
      for (int p = 0; p < 8; ++p) {
        pkt[1] = (p == 7) ? (0x80 | kMediaPt) : kMediaPt;
        pkt[2] = (seq >> 8) & 0xff;
        pkt[3] = seq & 0xff;
        ++seq;
        auto out = sender.AddPacket(pkt.data(), pkt.size(), kRepairSsrc, now_ms);
        repairs.insert(repairs.end(), out.begin(), out.end());
      }
      if (!repairs.empty()) {
        receiver.AddPacket(repairs[0].data(), repairs[0].size(), now_ms);
      }
    }

    // Measure source AddPacket cost across 2000 packets with 64 open blocks.
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 2000; ++i) {
      if ((i & 7) == 0) ts += 3000;
      pkt[1] = kMediaPt;
      pkt[2] = (seq >> 8) & 0xff;
      pkt[3] = seq & 0xff;
      pkt[4] = (ts >> 24) & 0xff;
      pkt[5] = (ts >> 16) & 0xff;
      pkt[6] = (ts >> 8) & 0xff;
      pkt[7] = ts & 0xff;
      ++seq;
      if ((i & 63) == 63) ++now_ms;
      receiver.AddPacket(pkt.data(), pkt.size(), now_ms);
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double us_per_pkt =
        std::chrono::duration<double, std::micro>(t1 - t0).count() / 2000.0;
    std::printf(
        "RtpFecReceiver 64-block 512-cache AddPacket: %.2f us/packet "
        "(cached=%zu blocks=%zu)\n",
        us_per_pkt, receiver.CachedPackets(), receiver.PendingBlocks());
  }

  std::printf("rtp_cow_and_fec_bench_test: PASS\n");
  return 0;
}
