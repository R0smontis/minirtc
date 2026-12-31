#ifndef MINIRTC_DESKTOP_HEVC_RATE_CONTROL_H_
#define MINIRTC_DESKTOP_HEVC_RATE_CONTROL_H_

#include <algorithm>
#include <cstdint>

namespace minirtc {

// FFmpeg NVENC's VBV is a rate-control budget, not a packet-size limit.
// Allow a few pictures' worth of bits for complex motion. At 120 Hz the
// previous 500 ms budget let a single picture hold up many later pictures.
// Two nominal frame budgets also leave room for complex pictures at low FPS.
constexpr int DesktopHevcVbvBits(int bitrate_bps, int fps, bool limit_bursts) {
  const int64_t bitrate = (std::max)(1, bitrate_bps);
  if (!limit_bursts) return static_cast<int>((std::max)(int64_t{1}, bitrate / 2));
  // Keep the two-picture budget within the old half-second window.
  const int64_t frame_rate = (std::max)(4, fps);
  return static_cast<int>((std::max)({int64_t{1}, (bitrate * 24 + 999) / 1000,
                                      (2 * bitrate + frame_rate - 1) / frame_rate}));
}

}  // namespace minirtc

#endif
