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
      replace_until_us_ = 0;
      initialized_ = true;
      last_accepted_us_ = now_us;
      last_frame_rate_ = frame_rate;
      next_frame_us_ = now_us + interval_us;
      return true;
    }
    if (frame_rate != last_frame_rate_) {
      replace_until_us_ = 0;
      last_frame_rate_ = frame_rate;
      next_frame_us_ = last_accepted_us_ + interval_us;
    }
    if (now_us - last_accepted_us_ < interval_us / 3) return false;
    if (now_us + interval_us / 4 < next_frame_us_) {
      // Replace at most one failed submission with a fresh scan that would
      // otherwise be capped. Keep the original phase and refuse short bursts.
      if (replace_until_us_ <= now_us ||
          now_us - last_accepted_us_ < interval_us * 2 / 3) return false;
      replace_until_us_ = 0;
      last_accepted_us_ = now_us;
      return true;
    }
    if (now_us - last_accepted_us_ >= 3 * interval_us) {
      replace_until_us_ = 0;
      next_frame_us_ = now_us + interval_us;
    } else {
      // A delayed desktop copy can be followed by a fresh frame in the
      // next scan. Preserve the scheduled phase until one entire slot is
      // late; at that point keep one credit, never a backlog.
      next_frame_us_ = (std::max)(next_frame_us_ + interval_us, now_us);
    }
    last_accepted_us_ = now_us;
    return true;
  }

  // A busy encoder never received the admitted frame. Return just that
  // slot, keeping the minimum inter-capture gap and no debt across a pause.
  // Bitrate and network pacing drops must still spend their slot.
  void EncoderBusy() {
    if (!initialized_ || last_frame_rate_ < 90) return;
    // At 125 Hz the next otherwise-capped scan can be 25 frames away.
    replace_until_us_ = last_accepted_us_ + 200000;
  }

 private:
  int64_t replace_until_us_ = 0;
  int64_t next_frame_us_ = 0;
  int64_t last_accepted_us_ = 0;
  int last_frame_rate_ = 0;
  bool initialized_ = false;
};

}  // namespace minirtc

#endif