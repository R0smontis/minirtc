#pragma once

#include <CoreVideo/CoreVideo.h>
#include <cstring>
#include "i444_frame.h"

namespace minirtc {

inline bool Mac444IsPq(CVPixelBufferRef source) {
  if (CVPixelBufferGetPixelFormatType(source) != kCVPixelFormatType_444YpCbCr10BiPlanarFullRange)
    return false;
  const auto transfer = CVBufferCopyAttachment(source, kCVImageBufferTransferFunctionKey, nullptr);
  if (!transfer) return false;
  const bool pq = CFEqual(transfer, kCVImageBufferTransferFunction_SMPTE_ST_2084_PQ);
  CFRelease(transfer);
  return pq;
}

// ScreenCaptureKit stores xf44 as MSB-aligned 16-bit Y and interleaved UV.
// Deinterleave at full resolution for x265 and for CPU-side scaling when
// VTPixelTransfer cannot scale a particular source/destination pair.
inline bool Mac444ToPlanar(CVPixelBufferRef source, I444FramePool::Buffer& buffer) {
  const auto format = CVPixelBufferGetPixelFormatType(source);
  const bool ten = format == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
                   format == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange;
  const bool limited = format == kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange ||
                       format == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange;
  const auto w = buffer.Descriptor()->width, h = buffer.Descriptor()->height;
  const bool pq = buffer.Descriptor()->payload.cpu_i444.hdr10 != 0;
  if (pq && (!ten || limited)) return false;
  if ((!ten && !limited && format != kCVPixelFormatType_444YpCbCr8BiPlanarFullRange) ||
      CVPixelBufferGetPlaneCount(source) != 2 || CVPixelBufferGetWidth(source) != w ||
      CVPixelBufferGetHeight(source) != h ||
      CVPixelBufferLockBaseAddress(source, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess)
    return false;
  const auto* y = static_cast<const uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(source, 0));
  const auto* uv = static_cast<const uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(source, 1));
  const auto ys = CVPixelBufferGetBytesPerRowOfPlane(source, 0);
  const auto cs = CVPixelBufferGetBytesPerRowOfPlane(source, 1);
  const unsigned bytes = ten ? 2 : 1;
  const bool valid = y && uv && ys >= w * bytes && cs >= w * bytes * 2 &&
      CVPixelBufferGetHeightOfPlane(source, 0) >= h && CVPixelBufferGetHeightOfPlane(source, 1) >= h;
  if (valid) {
    auto* luma = buffer.Plane(0);
    auto* cb = buffer.Plane(1);
    auto* cr = buffer.Plane(2);
    const auto code = [limited](int sample, int range) {
      return limited ? static_cast<uint8_t>(std::clamp(((sample - 16) * 255 + range / 2) / range, 0, 255))
                     : static_cast<uint8_t>(sample);
    };
    for (uint32_t row = 0; row < h; ++row) {
      if (pq) {
        const size_t offset = size_t(row) * w;
        std::memcpy(luma + 2 * offset, y + row * ys, 2 * w);
        const auto* samples = reinterpret_cast<const uint16_t*>(uv + row * cs);
        auto* u = reinterpret_cast<uint16_t*>(cb) + offset;
        auto* v = reinterpret_cast<uint16_t*>(cr) + offset;
        for (uint32_t x = 0; x < w; ++x) {
          u[x] = samples[2 * x];
          v[x] = samples[2 * x + 1];
        }
        continue;
      }
      const auto* y_row = y + row * ys + bytes - 1;
      const auto* uv_row = uv + row * cs + bytes - 1;
      for (uint32_t x = 0; x < w; ++x) {
        *luma++ = code(y_row[x * bytes], 219);
        *cb++ = code(uv_row[2 * x * bytes], 224);
        *cr++ = code(uv_row[(2 * x + 1) * bytes], 224);
      }
    }
  }
  CVPixelBufferUnlockBaseAddress(source, kCVPixelBufferLock_ReadOnly);
  return valid;
}

}  // namespace minirtc
