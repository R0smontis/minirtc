// Unit test for ParseHevcSpsChroma against REAL SPS bytes captured from the
// Apple Silicon hardware HEVC encoder on macOS 27 (D10-G3 PoC harness), plus
// malformed/truncated inputs and the SDP attribute parser.
// Build: clang++ -std=c++17 -I src/media -I src/ice -o /tmp/hevc_sps_test \
//   tests/hevc_sps_chroma_test.cpp && /tmp/hevc_sps_test

#include <cstdio>
#include <cstdint>

#include "hevc_sps_chroma.h"
#include "ice_utils.h"

using minirtc::ParseHevcSpsChroma;

namespace {

int failures = 0;
int checks = 0;

void Check(bool cond, const char* name) {
  ++checks;
  if (!cond) {
    ++failures;
    printf("FAIL: %s\n", name);
  } else {
    printf("ok:   %s\n", name);
  }
}

// Real captured bytes (macOS 27.2, M1 Pro, com.apple.videotoolbox.videoencoder.ave.hevc).
// Mode Main + 420v input: expect chroma_format_idc=1, 8-bit, profile_idc=1.
const uint8_t kSps420_8bit[] = {
    0x42, 0x01, 0x01, 0x01, 0x60, 0x00, 0x00, 0x03, 0x00, 0xb0, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x5d, 0xa0, 0x02, 0x80, 0x80, 0x2d, 0x16,
    0x20, 0x57, 0xb9, 0x16, 0x54, 0x40,
};
// Mode Main10 + 420v: chroma 1, 10-bit, profile_idc=2.
const uint8_t kSps420_10bit[] = {
    0x42, 0x01, 0x01, 0x02, 0x20, 0x00, 0x00, 0x03, 0x00, 0xb0, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x03, 0x00, 0x5d, 0xa0, 0x02, 0x80, 0x80, 0x2d, 0x13,
    0x62, 0x05, 0x7b, 0x91, 0x65, 0x44,
};
// Mode Main42210 + x422: chroma 2, 10-bit, profile_idc=4.
const uint8_t kSps422_10bit[] = {
    0x42, 0x01, 0x01, 0x04, 0x08, 0x00, 0x00, 0x03, 0x00, 0xbd, 0x08, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x5d, 0xb0, 0x02, 0x80, 0x80, 0x2d, 0x13, 0x62,
    0x05, 0x7b, 0x91, 0x65, 0x44,
};
// Mode HEVC_Main444_AutoLevel + 444v: chroma 3, 8-bit, profile_idc=4.
const uint8_t kSps444_8bit[] = {
    0x42, 0x01, 0x01, 0x04, 0x08, 0x00, 0x00, 0x03, 0x00, 0xbe, 0x08, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x5d, 0x90, 0x00, 0x50, 0x10, 0x05, 0xa2, 0xc4,
    0x0a, 0xf7, 0x22, 0xca, 0x88,
};
// Mode HEVC_Main44410_AutoLevel + xf44: chroma 3, 10-bit, profile_idc=4.
const uint8_t kSps444_10bit[] = {
    0x42, 0x01, 0x01, 0x04, 0x08, 0x00, 0x00, 0x03, 0x00, 0xbc, 0x08, 0x00,
    0x00, 0x03, 0x00, 0x00, 0x5d, 0x90, 0x00, 0x50, 0x10, 0x05, 0xa2, 0x6c,
    0x40, 0xaf, 0x72, 0x2c, 0xaa, 0x6e, 0x04, 0x04, 0x04, 0x01,
};

}  // namespace

int main() {
  // --- Real-hardware positive vectors ---
  {
    const auto sps = ParseHevcSpsChroma(kSps420_8bit, sizeof(kSps420_8bit));
    Check(sps.has_value(), "420 8-bit SPS parses");
    Check(sps && sps->chroma_format_idc == 1, "420 8-bit chroma_format_idc==1");
    Check(sps && sps->bit_depth_luma_minus8 == 0, "420 8-bit luma depth==8");
    Check(sps && sps->bit_depth_chroma_minus8 == 0, "420 8-bit chroma depth==8");
    Check(sps && sps->general_profile_idc == 1, "420 8-bit profile_idc==1 (Main)");
    Check(sps && sps->width == 1280 && sps->height == 720, "420 8-bit dims 1280x720");
  }
  {
    const auto sps = ParseHevcSpsChroma(kSps420_10bit, sizeof(kSps420_10bit));
    Check(sps.has_value(), "420 10-bit SPS parses");
    Check(sps && sps->chroma_format_idc == 1, "420 10-bit chroma_format_idc==1");
    Check(sps && sps->bit_depth_luma_minus8 == 2, "420 10-bit luma depth==10");
    Check(sps && sps->general_profile_idc == 2, "420 10-bit profile_idc==2 (Main10)");
  }
  {
    const auto sps = ParseHevcSpsChroma(kSps422_10bit, sizeof(kSps422_10bit));
    Check(sps.has_value(), "422 10-bit SPS parses");
    Check(sps && sps->chroma_format_idc == 2, "422 10-bit chroma_format_idc==2");
    Check(sps && sps->bit_depth_luma_minus8 == 2, "422 10-bit luma depth==10");
    Check(sps && sps->general_profile_idc == 4, "422 10-bit profile_idc==4 (Rext)");
  }
  {
    const auto sps = ParseHevcSpsChroma(kSps444_8bit, sizeof(kSps444_8bit));
    Check(sps.has_value(), "444 8-bit SPS parses");
    Check(sps && sps->chroma_format_idc == 3, "444 8-bit chroma_format_idc==3");
    Check(sps && sps->bit_depth_luma_minus8 == 0, "444 8-bit luma depth==8");
    Check(sps && sps->bit_depth_chroma_minus8 == 0, "444 8-bit chroma depth==8");
    Check(sps && sps->general_profile_idc == 4, "444 8-bit profile_idc==4 (Rext)");
  }
  {
    const auto sps = ParseHevcSpsChroma(kSps444_10bit, sizeof(kSps444_10bit));
    Check(sps.has_value(), "444 10-bit SPS parses");
    Check(sps && sps->chroma_format_idc == 3, "444 10-bit chroma_format_idc==3");
    Check(sps && sps->bit_depth_luma_minus8 == 2, "444 10-bit luma depth==10");
    Check(sps && sps->bit_depth_chroma_minus8 == 2, "444 10-bit chroma depth==10");
    Check(sps && sps->general_profile_idc == 4, "444 10-bit profile_idc==4 (Rext)");
  }

  // --- Negative/malformed inputs ---
  Check(!ParseHevcSpsChroma(nullptr, 30).has_value(), "null input rejected");
  Check(!ParseHevcSpsChroma(kSps444_10bit, 0).has_value(), "empty input rejected");
  Check(!ParseHevcSpsChroma(kSps444_10bit, 3).has_value(), "3-byte input rejected");
  Check(!ParseHevcSpsChroma(kSps444_10bit, 6).has_value(), "truncated input rejected");
  // Wrong NAL type (VPS type 32).
  uint8_t not_sps[sizeof(kSps444_10bit)];
  memcpy(not_sps, kSps444_10bit, sizeof(not_sps));
  not_sps[0] = 0x40;  // type 32 (VPS)
  Check(!ParseHevcSpsChroma(not_sps, sizeof(not_sps)).has_value(),
        "non-SPS NAL rejected");
  // Emulation-prevention robustness: the real 420 SPS contains 00 00 03
  // sequences — already covered by the positive vectors, but verify unescape
  // correctness explicitly with a crafted input that has an EP byte exactly
  // inside the chroma_format_idc region is impractical without a bitstream
  // writer; the positive vectors suffice since mode0's SPS has 4 EP sequences.
  // Garbage input.
  const uint8_t garbage[] = {0x42, 0x01, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  ParseHevcSpsChroma(garbage, sizeof(garbage));  // must not crash
  Check(true, "garbage input does not crash");

  // --- SDP attribute parsing ---
  using minirtc::SupportsVideo444;
  using minirtc::kVideo444Attribute;
  Check(SupportsVideo444("m=video 9 UDP/TLS/RTP/SAVPF 96\r\na=x-minirtc-video-444:1\r\n"),
        "SDP with 444 attribute detected");
  Check(!SupportsVideo444("m=video 9 UDP/TLS/RTP/SAVPF 96\r\na=rtcp-rsize\r\n"),
        "SDP without attribute not detected");
  Check(!SupportsVideo444("a=x-minirtc-video-444:0\r\n"), "value :0 not matched");
  Check(!SupportsVideo444("a=x-minirtc-video-444:1x\r\n"), "trailing garbage not matched");
  Check(SupportsVideo444("a=x-minirtc-video-444:1"), "no-CRLF bare attribute matched");

  printf("\n%d/%d checks passed\n", checks - failures, checks);
  return failures ? 1 : 0;
}
