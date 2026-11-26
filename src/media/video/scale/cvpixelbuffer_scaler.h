/*
 * Copyright (c) 2026 Farlink contributors
 * SPDX-License-Identifier: LGPL-3.0-only
 */

/*
 * GPU-native CVPixelBuffer scaling for the macOS send path.
 *
 * When a native capture frame must be downscaled before encode, the portable
 * path copies the whole frame to CPU memory, scales it there, and the encoder
 * uploads the scaled copy again. On macOS the input is already an
 * IOSurface-backed CVPixelBuffer, so this helper scales it directly on the
 * GPU into a pooled destination CVPixelBuffer, which the VideoToolbox encoder
 * then consumes without any CPU round trip.
 */

#ifndef _CVPIXELBUFFER_SCALER_H_
#define _CVPIXELBUFFER_SCALER_H_

#include <memory>

#include "raw_frame.h"

namespace minirtc {

class CVPixelBufferScaler {
 public:
  virtual ~CVPixelBufferScaler() = default;

  // Scale the frame's CVPixelBuffer payload into a new IOSurface-backed
  // CVPixelBuffer of exactly target_width x target_height, PRESERVING the
  // source pixel format (NV12 in, NV12 out; xf44 in, xf44 out — 4:4:4 chroma
  // must survive scaling for true color to mean anything). Returns false when
  // the frame has no CVPixelBuffer native payload or the transfer fails; the
  // caller then uses the CPU scaling fallback. The frame is unchanged on
  // failure. On success the frame keeps its captured timestamp.
  virtual bool TryScale(RawFrame& frame, uint32_t target_width,
                        uint32_t target_height) = 0;
};

// Null when VideoToolbox pixel transfer is unavailable. The scaler keeps one
// transfer session and one destination pool per target resolution and is safe
// for concurrent use from multiple encode-queue threads.
std::shared_ptr<CVPixelBufferScaler> CreateCVPixelBufferScaler();

}  // namespace minirtc

#endif
