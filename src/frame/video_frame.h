/*
 * @Author: DI JUNKUN
 * @Date: 2023-11-24
 * Copyright (c) 2023 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _VIDEO_FRAME_H_
#define _VIDEO_FRAME_H_

#include <cstddef>
#include <cstdint>

#include "copy_on_write_buffer.h"

namespace minirtc {

enum VideoFrameType {
  kEmptyFrame = 0,
  kVideoFrameKey = 3,
  kVideoFrameDelta = 4,
};

class VideoFrame {
 public:
  VideoFrame();
  // Allocates uninitialized writable storage of `size` bytes once. The
  // logical Size() starts at zero; contiguous writes through MutableBuffer()
  // plus SetSize(actual) seal the frame without relocating or copying the
  // backing allocation.
  explicit VideoFrame(size_t size);
  VideoFrame(const uint8_t *buffer, size_t size);
  VideoFrame(size_t size, uint32_t width, uint32_t height);
  VideoFrame(const uint8_t *buffer, size_t size, uint32_t width,
             uint32_t height);
  VideoFrame(const VideoFrame &video_frame);
  VideoFrame(VideoFrame &&video_frame);
  VideoFrame &operator=(const VideoFrame &video_frame);
  VideoFrame &operator=(VideoFrame &&video_frame);

  ~VideoFrame();

 public:
  const uint8_t *Buffer() const { return buffer_.data(); }
  uint8_t *MutableBuffer() { return buffer_.MutableData(); }
  uint8_t *EnsureWritableBuffer(size_t size);
  size_t Size() const { return size_; }
  uint32_t Width() const { return width_; }
  uint32_t Height() const { return height_; }

  // SetSize never moves the backing allocation: it only republishes how many
  // of the already-allocated bytes are logically valid. Callers must keep
  // `size` within the allocated capacity.
  void SetSize(size_t size) { size_ = size; }
  size_t Capacity() const { return buffer_.capacity(); }
  void SetWidth(uint32_t width) { width_ = width; }
  void SetHeight(uint32_t height) { height_ = height; }

  void UpdateBuffer(const uint8_t *new_buffer, size_t new_size);

 private:
  CopyOnWriteBuffer buffer_;
  size_t size_ = 0;
  uint32_t width_ = 0;
  uint32_t height_ = 0;
};
}  // namespace minirtc

#endif
