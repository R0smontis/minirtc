/*
 * Copyright (c) 2026 Farlink contributors
 *
 * SPDX-License-Identifier: LGPL-3.0-only
 */

/*
 * GPU-native CVPixelBuffer scaling for the macOS send path.
 *
 * VTPixelTransferSession scales/converts CVPixelBuffer to CVPixelBuffer on
 * the GPU (the copy engine or a compute pass, never through CPU memory). The
 * destination comes from a small CVPixelBufferPool of IOSurface-backed NV12
 * buffers sized exactly to the encode target, so the scaled frame feeds
 * VideoToolbox exactly like a ScreenCaptureKit capture: zero CPU copies end
 * to end. Session and pool are recreated only when the target resolution
 * changes, which during adaptation happens at most once per second.
 */

#import <CoreVideo/CoreVideo.h>
#import <VideoToolbox/VideoToolbox.h>

#include <cstring>
#include <mutex>
#include <algorithm>
#include <vector>

#include "cvpixelbuffer_scaler.h"
#include "log.h"

namespace minirtc {
namespace {

// Owner callbacks mirror the proven capture-side pattern in the frame-rate
// harness and screen_capturer_sck_impl.mm: the owner is the CVPixelBuffer
// itself, reference counted with CVPixelBufferRetain/Release.
void RetainScaledPixelBuffer(void* owner) {
  if (owner) {
    CVPixelBufferRetain(static_cast<CVPixelBufferRef>(owner));
  }
}

void ReleaseScaledPixelBuffer(void* owner) {
  if (owner) {
    CVPixelBufferRelease(static_cast<CVPixelBufferRef>(owner));
  }
}

// Copy the IOSurface-backed planes into packed CPU NV12, row by row because
// the IOSurface stride is padded. Used only when a downstream consumer cannot
// take native input; the encode path never calls this.
int CopyScaledPixelBufferToNv12(void* owner, uint8_t* destination,
                                size_t destination_size) {
  auto pixel_buffer = static_cast<CVPixelBufferRef>(owner);
  if (!pixel_buffer || !destination ||
      !CVPixelBufferIsPlanar(pixel_buffer) ||
      CVPixelBufferGetPlaneCount(pixel_buffer) < 2) {
    return -1;
  }
  const OSType pixel_format = CVPixelBufferGetPixelFormatType(pixel_buffer);
  if (pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange &&
      pixel_format != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) {
    // 4:4:4 formats have no NV12 representation; native-only by design.
    return -1;
  }
  const size_t width = CVPixelBufferGetWidth(pixel_buffer);
  const size_t height = CVPixelBufferGetHeight(pixel_buffer);
  const size_t required_size = width * height * 3U / 2U;
  if (destination_size < required_size ||
      CVPixelBufferLockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly) !=
          kCVReturnSuccess) {
    return -1;
  }
  const auto* y_plane = static_cast<const uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 0));
  const auto* uv_plane = static_cast<const uint8_t*>(
      CVPixelBufferGetBaseAddressOfPlane(pixel_buffer, 1));
  const size_t y_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 0);
  const size_t uv_stride = CVPixelBufferGetBytesPerRowOfPlane(pixel_buffer, 1);
  int result = 0;
  if (!y_plane || !uv_plane || y_stride < width || uv_stride < width) {
    result = -1;
  } else {
    for (size_t row = 0; row < height; ++row) {
      std::memcpy(destination + row * width, y_plane + row * y_stride, width);
    }
    uint8_t* uv_destination = destination + width * height;
    for (size_t row = 0; row < height / 2U; ++row) {
      std::memcpy(uv_destination + row * width, uv_plane + row * uv_stride,
                  width);
    }
  }
  CVPixelBufferUnlockBaseAddress(pixel_buffer, kCVPixelBufferLock_ReadOnly);
  return result;
}

class CVPixelBufferScalerImpl : public CVPixelBufferScaler {
 public:
  CVPixelBufferScalerImpl() = default;
  ~CVPixelBufferScalerImpl() override {
    std::lock_guard<std::mutex> lock(mutex_);
    TeardownLocked();
  }

  bool TryScale(RawFrame& frame, uint32_t target_width,
                uint32_t target_height) override {
    const MiniRtcNativeVideoFrame* native_frame = frame.NativeFrame();
    if (!native_frame ||
        native_frame->type != MiniRtcNativeVideoFrameCVPixelBuffer ||
        !native_frame->payload.cv_pixel_buffer || target_width == 0 ||
        target_height == 0 || (target_width & 1U) != 0 ||
        (target_height & 1U) != 0) {
      return false;
    }
    auto source = static_cast<CVPixelBufferRef>(
        native_frame->payload.cv_pixel_buffer);
    // Preserve the source chroma end-to-end. 4:4:4 true-color capture must
    // scale in its own format: round-tripping through 4:2:0 here would erase
    // exactly the chroma detail the mode exists for.
    const OSType source_format = CVPixelBufferGetPixelFormatType(source);
    OSType output_format = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
    switch (source_format) {
      case kCVPixelFormatType_444YpCbCr10BiPlanarFullRange:
      case kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange:
      case kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange:
      case kCVPixelFormatType_444YpCbCr8BiPlanarFullRange:
      case kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange:
      case kCVPixelFormatType_420YpCbCr8BiPlanarFullRange:
        output_format = source_format;
        break;
      default:
        // Unknown formats keep the legacy 4:2:0 destination.
        break;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!EnsureTransferSessionLocked()) {
      return false;
    }
    CVPixelBufferPoolRef pool =
        GetOrCreatePoolLocked(target_width, target_height, output_format);
    if (!pool) {
      return false;
    }

    CVPixelBufferRef destination = nullptr;
    CVReturn status = CVPixelBufferPoolCreatePixelBuffer(
        kCFAllocatorDefault, pool, &destination);
    if (status != kCVReturnSuccess || !destination) {
      // The encoder holds pool members while they compress, so transient
      // exhaustion is normal backpressure. Allocate one IOSurface-backed
      // buffer outside the pool; the frame stays on the GPU path either way.
      status = CVPixelBufferCreate(
          kCFAllocatorDefault, target_width, target_height, output_format,
          (__bridge CFDictionaryRef) @{
            (id)kCVPixelBufferIOSurfacePropertiesKey : @{}
          },
          &destination);
    }
    if (status != kCVReturnSuccess || !destination) {
      LOG_WARN("CVPixelBuffer scaler: destination allocation failed ({})",
               static_cast<int>(status));
      return false;
    }

    status = VTPixelTransferSessionTransferImage(transfer_session_, source,
                                                 destination);
    if (status != noErr) {
      CVPixelBufferRelease(destination);
      LOG_WARN("CVPixelBuffer scaler: transfer failed ({})",
               static_cast<int>(status));
      return false;
    }

    // Reused pool surfaces must not carry the previous stream's color tags.
    for (auto key : {kCVImageBufferColorPrimariesKey, kCVImageBufferTransferFunctionKey,
                     kCVImageBufferYCbCrMatrixKey}) {
      if (auto value = CVBufferCopyAttachment(source, key, nullptr)) {
        CVBufferSetAttachment(destination, key, value, kCVAttachmentMode_ShouldPropagate);
        CFRelease(value);
      } else {
        CVBufferRemoveAttachment(destination, key);
      }
    }
    MiniRtcNativeVideoFrame scaled{};
    scaled.struct_size = sizeof(scaled);
    scaled.type = MiniRtcNativeVideoFrameCVPixelBuffer;
    scaled.width = target_width;
    scaled.height = target_height;
    scaled.payload.cv_pixel_buffer = destination;
    scaled.owner = destination;
    scaled.retain = &RetainScaledPixelBuffer;
    scaled.release = &ReleaseScaledPixelBuffer;
    scaled.copy_to_nv12 = &CopyScaledPixelBufferToNv12;

    // RawFrame copies the descriptor and retains the buffer, so this creation
    // reference must be released. Drop it before validating the replacement so
    // every exit path is covered.
    RawFrame scaled_frame(scaled);
    CVPixelBufferRelease(destination);
    if (!scaled_frame.NativeFrame() || scaled_frame.Width() != target_width ||
        scaled_frame.Height() != target_height) {
      return false;
    }
    scaled_frame.SetCapturedTimestamp(frame.CapturedTimestamp());
    frame = std::move(scaled_frame);
    return true;
  }

 private:
  static constexpr size_t kMaxCachedPools = 4;
  struct PoolEntry {
    uint32_t width = 0;
    uint32_t height = 0;
    OSType pixel_format = 0;
    CVPixelBufferPoolRef pool = nullptr;
  };

  bool EnsureTransferSessionLocked() {
    if (transfer_session_) return true;
    OSStatus status =
        VTPixelTransferSessionCreate(kCFAllocatorDefault, &transfer_session_);
    if (status != noErr || !transfer_session_) {
      LOG_ERROR("CVPixelBuffer scaler: failed to create transfer session ({})",
                static_cast<int>(status));
      transfer_session_ = nullptr;
      return false;
    }
    // Normal mode stretches the full source onto the full destination. The
    // adaptation target already preserves the aspect ratio, so this is an
    // exact-fit scale with no letterbox borders.
    VTSessionSetProperty(transfer_session_,
                         kVTPixelTransferPropertyKey_ScalingMode,
                         kVTScalingMode_Normal);
    VTSessionSetProperty(transfer_session_,
                         kVTPixelTransferPropertyKey_RealTime,
                         kCFBooleanTrue);
    if (!logged_resolution_change_) {
      logged_resolution_change_ = true;
      LOG_INFO("macOS GPU pixel-transfer scaling enabled");
    }
    return true;
  }

  CVPixelBufferPoolRef GetOrCreatePoolLocked(uint32_t width, uint32_t height,
                                             OSType pixel_format) {
    for (size_t i = 0; i < pools_.size(); ++i) {
      if (pools_[i].width == width && pools_[i].height == height &&
          pools_[i].pixel_format == pixel_format) {
        if (i != 0) {
          PoolEntry hit = pools_[i];
          pools_.erase(pools_.begin() + static_cast<ptrdiff_t>(i));
          pools_.insert(pools_.begin(), hit);
        }
        return pools_.front().pool;
      }
    }
    NSDictionary* pool_attributes = @{
      (id)kCVPixelBufferPoolMinimumBufferCountKey : @(6),
    };
    NSDictionary* pixel_attributes = @{
      (id)kCVPixelBufferPixelFormatTypeKey : @(pixel_format),
      (id)kCVPixelBufferWidthKey : @(width),
      (id)kCVPixelBufferHeightKey : @(height),
      (id)kCVPixelBufferIOSurfacePropertiesKey : @{},
      (id)kCVPixelBufferBytesPerRowAlignmentKey : @(64),
    };
    CVPixelBufferPoolRef pool = nullptr;
    const CVReturn status = CVPixelBufferPoolCreate(
        kCFAllocatorDefault, (__bridge CFDictionaryRef)pool_attributes,
        (__bridge CFDictionaryRef)pixel_attributes, &pool);
    if (status != kCVReturnSuccess || !pool) {
      LOG_ERROR("CVPixelBuffer scaler: failed to create {}x{} pool ({})",
                width, height, static_cast<int>(status));
      return nullptr;
    }
    if (pools_.size() >= kMaxCachedPools) {
      if (pools_.back().pool) CVPixelBufferPoolRelease(pools_.back().pool);
      pools_.pop_back();
    }
    pools_.insert(pools_.begin(), PoolEntry{width, height, pixel_format, pool});
    return pool;
  }

  void TeardownLocked() {
    if (transfer_session_) {
      VTPixelTransferSessionInvalidate(transfer_session_);
      CFRelease(transfer_session_);
      transfer_session_ = nullptr;
    }
    for (auto& entry : pools_) {
      if (entry.pool) CVPixelBufferPoolRelease(entry.pool);
    }
    pools_.clear();
  }

  std::mutex mutex_;
  VTPixelTransferSessionRef transfer_session_ = nullptr;
  std::vector<PoolEntry> pools_;
  bool logged_resolution_change_ = false;
};

}  // namespace

std::shared_ptr<CVPixelBufferScaler> CreateCVPixelBufferScaler() {
  return std::make_shared<CVPixelBufferScalerImpl>();
}

}  // namespace minirtc
