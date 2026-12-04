/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-24
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_FRAME_CADENCE_H_
#define _VIDEO_FRAME_CADENCE_H_

#include <algorithm>
#include <cstdint>

namespace minirtc {

// Per-stream capture admission. Preserve phase across non-integer-multiple
// refresh ratios and capture jitter (avoiding subharmonic beat drops such as
// 96 Hz quantized capture collapsing to 48 fps under a 60 fps cap), while
// re-anchoring after pauses so resume never emits a catch-up burst.
class VideoFrameCadence {
 public:
  bool Accept(int64_t now_us, int frame_rate) {
    if (frame_rate <= 0) return true;
    const int64_t interval_us = 1000000 / frame_rate;
    if (!initialized_ || now_us < last_accepted_us_) {
      initialized_ = true;
      last_accepted_us_ = now_us;
      last_frame_rate_ = frame_rate;
      next_frame_us_ = now_us + interval_us;
      return true;
    }
    if (frame_rate != last_frame_rate_) {
      last_frame_rate_ = frame_rate;
      next_frame_us_ = last_accepted_us_ + interval_us;
    }
    if (now_us - last_accepted_us_ < interval_us / 3) return false;
    if (now_us + interval_us / 4 < next_frame_us_) return false;
    if (now_us >= next_frame_us_ + interval_us) {
      // Capture paused for at least one full frame interval past the scheduled
      // slot: re-anchor cleanly so resume never emits a catch-up burst.
      next_frame_us_ = now_us + interval_us;
    } else {
      next_frame_us_ += interval_us;
    }
    last_accepted_us_ = now_us;
    return true;
  }

 private:
  int64_t next_frame_us_ = 0;
  int64_t last_accepted_us_ = 0;
  int last_frame_rate_ = 0;
  bool initialized_ = false;
};

}  // namespace minirtc

#endif