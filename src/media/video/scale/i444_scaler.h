#pragma once

#include <libyuv/scale.h>
#include "raw_frame.h"
#if defined(__APPLE__) && !defined(MINIRTC_IOS)
#include "mac_i444_frame.h"
#endif

namespace minirtc {

// Called only after native scaling was unavailable. Leave an I444 frame in
// native storage so transport never routes it through the NV12 adapter.
inline bool ScaleI444(RawFrame& frame, int width, int height, I444FramePool& pool) {
  const auto* source = frame.NativeFrame();
#if defined(__APPLE__) && !defined(MINIRTC_IOS)
  NativeVideoFrameRef converted;
  if (source && source->type == MiniRtcNativeVideoFrameCVPixelBuffer) {
    auto pixel = static_cast<CVPixelBufferRef>(source->payload.cv_pixel_buffer);
    auto* input = pool.Acquire(static_cast<int>(source->width), static_cast<int>(source->height), Mac444IsPq(pixel));
    if (!input || !Mac444ToPlanar(pixel, *input))
      return false;
    converted = NativeVideoFrameRef(input->Descriptor());
    source = converted.Get();
  }
#endif
  if (!source || !ValidI444(*source) || source->payload.cpu_i444.video_range) return false;
  const auto& p = source->payload.cpu_i444;
  auto* output = pool.Acquire(width, height, p.hdr10 != 0);
  if (!output) return false;
  if (p.hdr10 && p.msb_aligned) {
    for (int i = 0; i < 3; ++i) {
      if (libyuv::ScalePlane_16(reinterpret_cast<const uint16_t*>(p.planes[i]), p.strides[i] / 2,
              source->width, source->height, reinterpret_cast<uint16_t*>(output->Plane(i)), width,
              width, height, libyuv::kFilterBilinear) != 0) return false;
    }
  } else if (p.bit_depth != 8 || libyuv::I444Scale(p.planes[0], p.strides[0], p.planes[1], p.strides[1],
      p.planes[2], p.strides[2], static_cast<int>(source->width), static_cast<int>(source->height),
      output->Plane(0), width, output->Plane(1), width, output->Plane(2), width,
      width, height, libyuv::kFilterBilinear) != 0) return false;
  const auto timestamp = frame.CapturedTimestamp();
  frame = RawFrame(*output->Descriptor());
  frame.SetCapturedTimestamp(timestamp);
  return true;
}

}  // namespace minirtc
