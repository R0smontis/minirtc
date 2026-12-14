#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "minirtc.h"

namespace minirtc {

inline bool ValidI444(const MiniRtcNativeVideoFrame& frame) {
  if (frame.type != MiniRtcNativeVideoFrameCpuI444 || !frame.width || !frame.height ||
      frame.width > 16384 || frame.height > 16384 || ((frame.width | frame.height) & 1))
    return false;
  const auto& p = frame.payload.cpu_i444;
  if (p.bit_depth != 8 && p.bit_depth != 10) return false;
  for (int i = 0; i < 3; ++i)
    if (!p.planes[i] || p.strides[i] < frame.width * (p.bit_depth == 10 ? 2u : 1u))
      return false;
  return true;
}

inline size_t I444Size(const MiniRtcNativeVideoFrame& frame) {
  return static_cast<size_t>(frame.width) * frame.height *
         (frame.payload.cpu_i444.bit_depth == 10 ? 6 : 3);
}

// Convert only on explicit 4:2:0 output (a legacy peer or a screenshot).
// The input functor returns full-range BT.709 Y, Cb, Cr at one pixel. Convert
// to limited BT.601 before averaging the four chroma samples in each block.
template <typename Source>
inline void WriteNv12(int width, int height, uint8_t* dst, Source sample) {
  auto* uv = dst + static_cast<size_t>(width) * height;
  for (int y = 0; y < height; y += 2) {
    for (int x = 0; x < width; x += 2) {
      int us = 0, vs = 0;
      for (int j = y; j < y + 2; ++j) {
        for (int i = x; i < x + 2; ++i) {
          const auto p = sample(i, j);
          const int u = p[1] - 128, v = p[2] - 128;
          const int luma = (14071 * p[0] + 1429 * u + 2759 * v + 8192) >> 14;
          dst[static_cast<size_t>(j) * width + i] =
              static_cast<uint8_t>(std::clamp(luma + 16, 16, 235));
          us += u;
          vs += v;
        }
      }
      *uv++ = static_cast<uint8_t>(std::clamp(128 + ((14246 * us - 1593 * vs + 32768) >> 16), 16, 240));
      *uv++ = static_cast<uint8_t>(std::clamp(128 + ((14154 * vs - 1043 * us + 32768) >> 16), 16, 240));
    }
  }
}

inline bool I444ToNv12(const MiniRtcNativeVideoFrame& frame, uint8_t* dst, size_t size) {
  const auto& p = frame.payload.cpu_i444;
  if (!ValidI444(frame) || p.bit_depth != 8 || p.video_range || !dst ||
      size < static_cast<size_t>(frame.width) * frame.height * 3 / 2) return false;
  WriteNv12(static_cast<int>(frame.width), static_cast<int>(frame.height), dst,
      [&](int x, int y) {
        return std::array<uint8_t, 3>{p.planes[0][y * p.strides[0] + x],
                                      p.planes[1][y * p.strides[1] + x],
                                      p.planes[2][y * p.strides[2] + x]};
      });
  return true;
}

// Fixed-point BT.709 full range. libyuv's ARGBToI444 uses limited BT.601.
inline std::array<uint8_t, 3> RgbToI444(int r, int g, int b) {
  const int y = (3483 * r + 11718 * g + 1183 * b + 8192) >> 14;
  const int u = (8192 * b - 1877 * r - 6315 * g + (128 << 14) + 8192) >> 14;
  const int v = (8192 * r - 7441 * g - 751 * b + (128 << 14) + 8192) >> 14;
  return {static_cast<uint8_t>(y), static_cast<uint8_t>((std::min)(u, 255)),
          static_cast<uint8_t>((std::min)(v, 255))};
}

// Single producer. A slot is writable again only after the last asynchronous
// encoder has released it. Retained descriptors can outlive the capturer.
class I444FramePool {
 public:
  class Buffer {
   public:
    uint8_t* Plane(int index) {
      return pixels_.get() + static_cast<size_t>(index) * frame_.width * frame_.height;
    }
    const MiniRtcNativeVideoFrame* Descriptor() const { return &frame_; }

   private:
    friend class I444FramePool;
    static void Release(void* owner) {
      auto* self = static_cast<Buffer*>(owner);
      if (self->refs_.fetch_sub(1, std::memory_order_acq_rel) == 1) delete self;
    }
    std::atomic<unsigned> refs_{1};
    std::unique_ptr<uint8_t[]> pixels_;
    MiniRtcNativeVideoFrame frame_{};
  };

  I444FramePool() = default;
  I444FramePool(const I444FramePool&) = delete;
  I444FramePool& operator=(const I444FramePool&) = delete;
  ~I444FramePool() {
    for (auto* buffer : slots_) if (buffer) Buffer::Release(buffer);
  }

  Buffer* Acquire(int width, int height) {
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        ((width | height) & 1)) return nullptr;
    for (auto*& slot : slots_) {
      if (!slot) slot = new Buffer;
      if (slot->refs_.load(std::memory_order_acquire) != 1) continue;
      auto& f = slot->frame_;
      if (f.width != static_cast<uint32_t>(width) || f.height != static_cast<uint32_t>(height)) {
        slot->pixels_.reset(new uint8_t[static_cast<size_t>(width) * height * 3]);
        f.struct_size = sizeof(f);
        f.type = MiniRtcNativeVideoFrameCpuI444;
        f.width = static_cast<uint32_t>(width);
        f.height = static_cast<uint32_t>(height);
        const auto stride = static_cast<uint16_t>(width);
        f.payload.cpu_i444 = {{slot->Plane(0), slot->Plane(1), slot->Plane(2)},
                              {stride, stride, stride}, 8, 0};
        f.owner = slot;
        f.retain = [](void* p) { static_cast<Buffer*>(p)->refs_.fetch_add(1, std::memory_order_relaxed); };
        f.release = &Buffer::Release;
        f.copy_to_nv12 = [](void* p, uint8_t* dst, size_t bytes) {
          return I444ToNv12(static_cast<Buffer*>(p)->frame_, dst, bytes) ? 0 : -1;
        };
      }
      return slot;
    }
    return nullptr;
  }

  const MiniRtcNativeVideoFrame* Convert(const uint8_t* bgra, int pitch, int width,
                                         int height, bool rgba = false) {
    if (!bgra || width <= 0 || width > 16384 || pitch < width * 4) return nullptr;
    auto* buffer = Acquire(width, height);
    if (!buffer) return nullptr;
    auto* y = buffer->Plane(0);
    auto* u = buffer->Plane(1);
    auto* v = buffer->Plane(2);
    const int red = rgba ? 0 : 2, blue = rgba ? 2 : 0;
    for (int row = 0; row < height; ++row) {
      const auto* src = bgra + static_cast<size_t>(row) * pitch;
      for (int x = 0; x < width; ++x, src += 4) {
        const auto p = RgbToI444(src[red], src[1], src[blue]);
        y[x] = p[0];
        u[x] = p[1];
        v[x] = p[2];
      }
      y += width;
      u += width;
      v += width;
    }
    return buffer->Descriptor();
  }

 private:
  // Bound capture memory even if an encoder stalls with retained inputs.
  std::array<Buffer*, 6> slots_{};
};

}  // namespace minirtc
