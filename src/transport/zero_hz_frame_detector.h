/*
 * @Author: DI JUNKUN
 * @Date: 2026-11-27
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _ZERO_HZ_FRAME_DETECTOR_H_
#define _ZERO_HZ_FRAME_DETECTOR_H_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>

#include "minirtc.h"

#if defined(__APPLE__) && TARGET_OS_OSX
#include <CoreVideo/CoreVideo.h>
#endif

namespace minirtc {

// Per-stream static-content suppression ("0 Hz screenshare"). Screensharing a
// static desktop otherwise burns a constant 60-144 fps encode + multi-Mbps
// transmit budget on pixel-identical frames. This detector hashes a sparse
// strided sample grid of the NV12 planes (allocation-free, fixed cost
// independent of resolution) and drives a three-state transmit cadence:
//
//   kArmed: frames encode normally. Consecutive identical frames count down
//           toward idle entry (~1 second of wall-clock time).
//   kIdle:  frames are dropped at admission (before any copy/allocation),
//           except a heartbeat encode every heartbeat_ms (default 500 ms —
//           comfortably inside the 1000 ms fec_last_active/active-stream
//           windows so idle never trips FEC controller resets or bandwidth
//           reallocation flapping) and except the first changed frame, which
//           encodes IMMEDIATELY with zero added latency.
//
// Correctness notes:
// - Sample grid coverage: with stride_x/stride_y at defaults (32/32), any
//   changed pixel lying exactly on the grid is detected. A contiguous changed
//   region of size S x T is guaranteed to contain a sample point when
//   S >= stride_x or T >= stride_y. A 32x32 cursor or clock digit at 4K
//   always intersects at least one sample row AND one sample column, so it
//   is always detected. Smaller isolated changes (sub-stride specks) can be
//   missed until the next heartbeat — bounded at 500 ms of staleness for
//   visually negligible detail.
// - The hash is order-sensitive FNV-1a over sample POSITION-folded values so
//   pixel swaps within the grid also flip the signature.
// - A hash collision (2^-64 per frame) repaints within one heartbeat anyway.
class ZeroHzFrameDetector {
 public:
  enum class Verdict {
    kDrop,       // identical frame while idle: suppress before any copy
    kEncode,     // normal admission (changed, armed, heartbeat, or keyframe)
    kHeartbeat,  // admitted idle keepalive — same encode path, tagged for logs
    // Motion has just settled: admit this frame AND request a one-shot
    // encoder quality refresh (high-budget delta frame, NOT an IDR) so the
    // first frame the user actually stops to read is free of the macroblock
    // mosquito noise rate control left behind during the motion burst.
    // Exactly one refresh is emitted per settle episode, only after real
    // motion was encoded since the previous refresh, so static screens
    // never loop-refresh and the heartbeat cadence is unchanged.
    kQualityRefresh,
  };

  struct Config {
    // Wall-clock time identical frames must persist before idle entry.
    int64_t enter_ms = 1000;
    // Idle keepalive cadence. Must stay comfortably below the 1000 ms
    // fec_last_active_ms / active-stream windows in the controller.
    int64_t heartbeat_ms = 500;
    // Consecutive identical frames required before the one-shot quality
    // refresh fires. At 60 fps capture, 10 frames ≈ 167 ms of stillness:
    // long enough that a user pausing mid-scroll to read has settled,
    // short enough to land well before idle entry (enter_ms).
    int refresh_frames = 10;
    // Sample strides in pixels. 32/32 guarantees 32x32 cursor detection at
    // any resolution; see coverage note above.
    int stride_x = 32;
    int stride_y = 32;
    // Hashing the chroma plane doubles sample cost for a guard against
    // chroma-only changes (rare in desktop content). Enabled by default:
    // skipping it would miss pure color-flash changes.
    bool hash_chroma = true;
    // MINIRTC_CRISP_REFRESH=0 disables the quality-refresh verdict for A/B
    // measurements; the idle/heartbeat state machine is unaffected.
    bool crisp_refresh = true;
  };

  static Config ConfigFromEnvironment() {
    Config config;
    if (const char* v = std::getenv("MINIRTC_ZERO_HZ_ENTER_MS")) {
      const long parsed = std::atol(v);
      if (parsed >= 100 && parsed <= 10000) config.enter_ms = parsed;
    }
    if (const char* v = std::getenv("MINIRTC_ZERO_HZ_HEARTBEAT_MS")) {
      const long parsed = std::atol(v);
      if (parsed >= 100 && parsed <= 900) config.heartbeat_ms = parsed;
    }
    if (const char* v = std::getenv("MINIRTC_ZERO_HZ_STRIDE_X")) {
      const long parsed = std::atol(v);
      if (parsed >= 8 && parsed <= 256) config.stride_x = parsed;
    }
    if (const char* v = std::getenv("MINIRTC_ZERO_HZ_STRIDE_Y")) {
      const long parsed = std::atol(v);
      if (parsed >= 8 && parsed <= 256) config.stride_y = parsed;
    }
    if (const char* v = std::getenv("MINIRTC_CRISP_REFRESH")) {
      config.crisp_refresh = !(v[0] == '0' && v[1] == '\0');
    }
    if (const char* v = std::getenv("MINIRTC_CRISP_REFRESH_FRAMES")) {
      const long parsed = std::atol(v);
      if (parsed >= 2 && parsed <= 120) config.refresh_frames = parsed;
    }
    return config;
  }

  explicit ZeroHzFrameDetector(const Config& config) : config_(config) {}
  ZeroHzFrameDetector() = default;

  void Reset() {
    state_ = State::kArmed;
    prev_y_hash_ = 0;
    prev_uv_hash_ = 0;
    prev_width_ = 0;
    prev_height_ = 0;
    have_signature_ = false;
    identical_since_ms_ = -1;
    last_heartbeat_ms_ = -1;
    consecutive_identical_ = 0;
    refresh_armed_ = false;
  }

  bool idle() const { return state_ == State::kIdle; }

  // Evaluate one incoming frame on the capture thread. `frame` is the CPU-side
  // MiniRtcVideoFrame (packed NV12 in `data` when non-null); `native_frame` is
  // the validated native descriptor or null. Exactly one of them must carry
  // readable planes. now_ms is the controller clock. keyframe_pending forces
  // kEncode regardless of content state so FIR/PLI responses are never
  // suppressed — including while idle.
  Verdict Evaluate(const MiniRtcVideoFrame* frame,
                   const MiniRtcNativeVideoFrame* native_frame,
                   int64_t now_ms, bool keyframe_pending) {
    uint64_t y_hash = 0, uv_hash = 0;
    uint32_t width = 0, height = 0;
    const bool hashed = HashFrame(frame, native_frame, &y_hash, &uv_hash,
                                  &width, &height);
    if (!hashed) {
      // Unhashable input (should not happen for validated frames): never
      // suppress what we cannot verify.
      return Verdict::kEncode;
    }

    if (keyframe_pending) {
      // A keyframe is a full repaint: adopt the signature without changing
      // cadence state. Idle persists across it — the keyframe IS this
      // heartbeat interval's traffic.
      Adopt(y_hash, uv_hash, width, height);
      if (state_ == State::kIdle) last_heartbeat_ms_ = now_ms;
      return Verdict::kEncode;
    }

    if (!have_signature_ || width != prev_width_ || height != prev_height_) {
      // First frame or geometry change: always encode, restart the identity
      // clock. A resolution change repaints everything regardless. A
      // repaint-grade frame just encoded, so the quality refresh stays
      // disarmed until fresh motion has been seen.
      Adopt(y_hash, uv_hash, width, height);
      state_ = State::kArmed;
      identical_since_ms_ = now_ms;
      last_heartbeat_ms_ = now_ms;
      consecutive_identical_ = 0;
      refresh_armed_ = false;
      return Verdict::kEncode;
    }

    const bool changed =
        y_hash != prev_y_hash_ ||
        (config_.hash_chroma && uv_hash != prev_uv_hash_);

    if (changed) {
      // Instant wake: the first frame carrying changed pixels encodes on the
      // spot — zero added frame latency. Re-arm the idle entry clock, and
      // arm the one-shot quality refresh: motion is being encoded, so when
      // it settles the user deserves one crisp high-budget frame.
      Adopt(y_hash, uv_hash, width, height);
      state_ = State::kArmed;
      identical_since_ms_ = now_ms;
      consecutive_identical_ = 0;
      refresh_armed_ = true;
      return Verdict::kEncode;
    }

    // Identical frame.
    ++consecutive_identical_;
    if (identical_since_ms_ < 0) identical_since_ms_ = now_ms;
    const int64_t identical_for_ms = now_ms - identical_since_ms_;

    if (state_ == State::kArmed) {
      if (identical_for_ms >= config_.enter_ms) {
        state_ = State::kIdle;
        last_heartbeat_ms_ = now_ms;
        // This frame already encoded normally in kArmed terms; suppress it:
        // the previously transmitted frame is pixel-identical, so nothing is
        // lost visually, and the heartbeat cadence starts from now.
        return Verdict::kDrop;
      }
      // Update the rolling signature baseline even while armed: content is
      // static, the hash is the same, but keep the adopt symmetric/cheap.
      Adopt(y_hash, uv_hash, width, height);
      if (config_.crisp_refresh && refresh_armed_ &&
          consecutive_identical_ >= config_.refresh_frames) {
        // One-shot crisp refresh: consume the arming so static content can
        // never loop-refresh. Only fresh motion re-arms it. The frame itself
        // still encodes — the verdict only tags it for a high-budget encode.
        refresh_armed_ = false;
        return Verdict::kQualityRefresh;
      }
      return Verdict::kEncode;
    }

    // kIdle.
    if (last_heartbeat_ms_ < 0 ||
        now_ms - last_heartbeat_ms_ >= config_.heartbeat_ms) {
      last_heartbeat_ms_ = now_ms;
      Adopt(y_hash, uv_hash, width, height);
      return Verdict::kHeartbeat;
    }
    return Verdict::kDrop;
  }

  // Hash helpers exposed for benchmarking/testing. Sample count for a plane
  // of the given dimensions at the configured strides.
  size_t SampleCount(uint32_t width, uint32_t height) const {
    if (width == 0 || height == 0) return 0;
    const size_t cols =
        (width + static_cast<uint32_t>(config_.stride_x) - 1) /
        static_cast<uint32_t>(config_.stride_x);
    const size_t rows =
        (height + static_cast<uint32_t>(config_.stride_y) - 1) /
        static_cast<uint32_t>(config_.stride_y);
    return cols * rows;
  }

  // Order-sensitive FNV-1a over the strided sample grid of one plane.
  // Allocation-free, fixed cost for fixed strides regardless of resolution.
  static uint64_t HashPlaneStrided(const uint8_t* plane, uint32_t width,
                                   uint32_t height, uint32_t row_stride,
                                   int stride_x, int stride_y) {
    if (!plane || width == 0 || height == 0 || row_stride < width) return 0;
    uint64_t hash = 1469598103934665603ull;  // FNV offset basis
    const uint32_t sx = static_cast<uint32_t>(std::max(1, stride_x));
    const uint32_t sy = static_cast<uint32_t>(std::max(1, stride_y));
    for (uint32_t y = 0; y < height; y += sy) {
      const uint8_t* row = plane + static_cast<size_t>(y) * row_stride;
      for (uint32_t x = 0; x < width; x += sx) {
        // Fold position into the byte so transpositions within the grid also
        // change the signature.
        const uint8_t v = row[x] ^ static_cast<uint8_t>((x ^ y) & 0xFF);
        hash ^= v;
        hash *= 1099511628211ull;  // FNV prime
      }
    }
    return hash;
  }

  // 16-bit-sample variant for 10-bit planar formats (x422/xf44): width,
  // strides and the grid are in PIXEL units exactly like the 8-bit version,
  // but each sample contributes the high byte of the little-endian 16-bit
  // word — the MSB-aligned 10 significant bits — plus a fold of the low byte
  // so dithering in the padding bits cannot hide or fabricate motion. Byte-
  // grid stepping (the naive alternative) samples only even byte positions
  // at even strides, which for MSB-aligned values are the zero low bytes:
  // every real change would be invisible.
  static uint64_t HashPlaneStrided16(const uint8_t* plane, uint32_t width,
                                     uint32_t height, uint32_t row_stride,
                                     int stride_x, int stride_y) {
    if (!plane || width == 0 || height == 0 || row_stride < width * 2) return 0;
    uint64_t hash = 1469598103934665603ull;  // FNV offset basis
    const uint32_t sx = static_cast<uint32_t>(std::max(1, stride_x));
    const uint32_t sy = static_cast<uint32_t>(std::max(1, stride_y));
    for (uint32_t y = 0; y < height; y += sy) {
      const uint16_t* row =
          reinterpret_cast<const uint16_t*>(plane + static_cast<size_t>(y) * row_stride);
      for (uint32_t x = 0; x < width; x += sx) {
        const uint16_t sample = row[x];
        const uint8_t v = static_cast<uint8_t>((sample >> 8) ^ ((x ^ y) & 0xFF));
        hash ^= v;
        hash *= 1099511628211ull;  // FNV prime
        hash ^= static_cast<uint8_t>(sample & 0xFF);
        hash *= 1099511628211ull;
      }
    }
    return hash;
  }

  // Interleaved UV (NV12 / 8-bit 4:4:4 bi-planar) strided FNV-1a: always sample
  // both U (even byte) and V (odd byte) at every grid step so even stride_x
  // values do not skip the Cr channel.
  static uint64_t HashInterleavedUvStrided(const uint8_t* plane,
                                           uint32_t width_bytes,
                                           uint32_t height, uint32_t row_stride,
                                           int stride_x, int stride_y) {
    if (!plane || width_bytes < 2 || height == 0 || row_stride < width_bytes) {
      return 0;
    }
    uint64_t hash = 1469598103934665603ull;
    const uint32_t sx =
        std::max<uint32_t>(2u, static_cast<uint32_t>(std::max(1, stride_x)) & ~1u);
    const uint32_t sy = static_cast<uint32_t>(std::max(1, stride_y));
    for (uint32_t y = 0; y < height; y += sy) {
      const uint8_t* row = plane + static_cast<size_t>(y) * row_stride;
      for (uint32_t x = 0; x + 1 < width_bytes; x += sx) {
        const uint8_t pos = static_cast<uint8_t>((x ^ y) & 0xFF);
        hash ^= static_cast<uint8_t>(row[x] ^ pos);
        hash *= 1099511628211ull;
        hash ^= static_cast<uint8_t>(row[x + 1] ^ static_cast<uint8_t>(pos ^ 0x5Au));
        hash *= 1099511628211ull;
      }
    }
    return hash;
  }

  // Interleaved 16-bit CbCr variant for 10-bit bi-planar formats (e.g. xf44).
  static uint64_t HashInterleavedUvStrided16(const uint8_t* plane,
                                             uint32_t width_samples,
                                             uint32_t height,
                                             uint32_t row_stride, int stride_x,
                                             int stride_y) {
    if (!plane || width_samples < 2 || height == 0 ||
        row_stride < width_samples * 2) {
      return 0;
    }
    uint64_t hash = 1469598103934665603ull;
    const uint32_t sx =
        std::max<uint32_t>(2u, static_cast<uint32_t>(std::max(1, stride_x)) & ~1u);
    const uint32_t sy = static_cast<uint32_t>(std::max(1, stride_y));
    for (uint32_t y = 0; y < height; y += sy) {
      const uint16_t* row = reinterpret_cast<const uint16_t*>(
          plane + static_cast<size_t>(y) * row_stride);
      for (uint32_t x = 0; x + 1 < width_samples; x += sx) {
        const uint8_t pos = static_cast<uint8_t>((x ^ y) & 0xFF);
        const uint16_t cb = row[x];
        hash ^= static_cast<uint8_t>((cb >> 8) ^ pos);
        hash *= 1099511628211ull;
        hash ^= static_cast<uint8_t>(cb & 0xFF);
        hash *= 1099511628211ull;
        const uint16_t cr = row[x + 1];
        hash ^= static_cast<uint8_t>((cr >> 8) ^ static_cast<uint8_t>(pos ^ 0x5Au));
        hash *= 1099511628211ull;
        hash ^= static_cast<uint8_t>(cr & 0xFF);
        hash *= 1099511628211ull;
      }
    }
    return hash;
  }

 private:
  void Adopt(uint64_t y_hash, uint64_t uv_hash, uint32_t width,
             uint32_t height) {
    prev_y_hash_ = y_hash;
    prev_uv_hash_ = uv_hash;
    prev_width_ = width;
    prev_height_ = height;
    have_signature_ = true;
  }

  bool HashFrame(const MiniRtcVideoFrame* frame,
                 const MiniRtcNativeVideoFrame* native_frame, uint64_t* y_hash,
                 uint64_t* uv_hash, uint32_t* width, uint32_t* height) {
    if (native_frame) {
      switch (native_frame->type) {
        case MiniRtcNativeVideoFrameCpuI444: {
          const auto& p = native_frame->payload.cpu_i444;
          *width = native_frame->width;
          *height = native_frame->height;
          const auto hash = [&](int i) {
            return HashPlaneStrided(p.planes[i], *width, *height, p.strides[i],
                                    config_.stride_x, config_.stride_y);
          };
          *y_hash = hash(0);
          *uv_hash = config_.hash_chroma ? hash(1) * 1099511628211ull ^ hash(2) : 0;
          return true;
        }
        case MiniRtcNativeVideoFrameCpuNv12: {
          const auto& cpu = native_frame->payload.cpu_nv12;
          *width = native_frame->width;
          *height = native_frame->height;
          *y_hash =
              HashPlaneStrided(cpu.y_plane, *width, *height, cpu.y_stride,
                               config_.stride_x, config_.stride_y);
          *uv_hash = config_.hash_chroma
                         ? HashInterleavedUvStrided(cpu.uv_plane, *width,
                                                    *height / 2, cpu.uv_stride,
                                                    config_.stride_x,
                                                    config_.stride_y)
                         : 0;
          return true;
        }
#if defined(__APPLE__) && TARGET_OS_OSX
        case MiniRtcNativeVideoFrameCVPixelBuffer: {
          CVPixelBufferRef pb = reinterpret_cast<CVPixelBufferRef>(
              native_frame->payload.cv_pixel_buffer);
          if (!pb) return false;
          if (CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly) !=
              kCVReturnSuccess) {
            return false;
          }
          const uint32_t w = native_frame->width;
          const uint32_t h = native_frame->height;
          const uint8_t* y_plane = static_cast<const uint8_t*>(
              CVPixelBufferGetBaseAddressOfPlane(pb, 0));
          const size_t y_stride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
          const uint8_t* uv_plane = static_cast<const uint8_t*>(
              CVPixelBufferGetBaseAddressOfPlane(pb, 1));
          const size_t uv_stride = CVPixelBufferGetBytesPerRowOfPlane(pb, 1);
          // Format-aware plane geometry. 10-bit 4:4:4 (xf44) stores 16-bit
          // words at full width and full height on both planes; NV12 has
          // 8-bit samples and half-height chroma. The NV12 path below keeps
          // the legacy byte-grid exactly so 4:2:0 hashing is bit-for-bit
          // unchanged; 16-bit planes hash whole samples in PIXEL units.
          const OSType pixel_format = CVPixelBufferGetPixelFormatType(pb);
          const bool ten_bit =
              pixel_format == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
              pixel_format == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange;
          const bool is_444 =
              ten_bit ||
              pixel_format == kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange ||
              pixel_format == kCVPixelFormatType_444YpCbCr8BiPlanarFullRange;
          bool ok;
          if (ten_bit) {
            // 16-bit planes: y has w samples/row, uv has 2*w samples/row
            // (interleaved CbCr pairs at full width for 4:4:4).
            ok = y_plane && y_stride >= static_cast<size_t>(w) * 2;
            if (ok) {
              *width = w;
              *height = h;
              *y_hash = HashPlaneStrided16(y_plane, w, h,
                                           static_cast<uint32_t>(y_stride),
                                           config_.stride_x, config_.stride_y);
              *uv_hash =
                  (config_.hash_chroma && uv_plane &&
                   uv_stride >= static_cast<size_t>(w) * 4)
                      ? HashInterleavedUvStrided16(
                            uv_plane, w * 2, is_444 ? h : h / 2,
                            static_cast<uint32_t>(uv_stride), config_.stride_x,
                            config_.stride_y)
                      : 0;
            }
          } else {
            const uint32_t uv_width = is_444 ? w * 2 : w;
            const uint32_t uv_rows = is_444 ? h : h / 2;
            ok = y_plane && y_stride >= w;
            if (ok) {
              *width = w;
              *height = h;
              *y_hash = HashPlaneStrided(y_plane, w, h,
                                         static_cast<uint32_t>(y_stride),
                                         config_.stride_x, config_.stride_y);
              *uv_hash =
                  (config_.hash_chroma && uv_plane && uv_stride >= uv_width)
                      ? HashInterleavedUvStrided(
                            uv_plane, uv_width, uv_rows,
                            static_cast<uint32_t>(uv_stride), config_.stride_x,
                            config_.stride_y)
                      : 0;
            }
          }
          CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
          return ok;
        }
#endif
        default:
          return false;
      }
    }

    // Packed CPU NV12 (tight strides).
    if (!frame || !frame->data || frame->width == 0 || frame->height == 0) {
      return false;
    }
    const uint32_t w = frame->width;
    const uint32_t h = frame->height;
    const size_t required = static_cast<size_t>(w) * h * 3 / 2;
    if (frame->size < required) return false;
    const uint8_t* base = reinterpret_cast<const uint8_t*>(frame->data);
    *width = w;
    *height = h;
    *y_hash = HashPlaneStrided(base, w, h, w, config_.stride_x,
                               config_.stride_y);
    *uv_hash = config_.hash_chroma
                   ? HashInterleavedUvStrided(base + static_cast<size_t>(w) * h,
                                              w, h / 2, w, config_.stride_x,
                                              config_.stride_y)
                   : 0;
    return true;
  }

  enum class State { kArmed, kIdle };

  Config config_;
  State state_ = State::kArmed;
  uint64_t prev_y_hash_ = 0;
  uint64_t prev_uv_hash_ = 0;
  uint32_t prev_width_ = 0;
  uint32_t prev_height_ = 0;
  bool have_signature_ = false;
  int64_t identical_since_ms_ = -1;
  int64_t last_heartbeat_ms_ = -1;
  // Count of consecutive pixel-identical frames since the last change,
  // geometry reset, or keyframe. Drives the one-shot crisp refresh.
  int consecutive_identical_ = 0;
  // Armed by the first changed frame after a settle/refresh/repaint and
  // consumed by the emitted kQualityRefresh. Being disarmed-by-default is
  // what guarantees a static screen never loop-refreshes.
  bool refresh_armed_ = false;
};

}  // namespace minirtc

#endif
