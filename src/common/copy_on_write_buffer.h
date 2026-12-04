/*
 * @Author: DI JUNKUN
 * @Date: 2025-05-22
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _COPY_ON_WRITE_BUFFER_H_
#define _COPY_ON_WRITE_BUFFER_H_

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>
#include <utility>

namespace minirtc {

class CopyOnWriteBuffer {
 public:
  CopyOnWriteBuffer() = default;

  explicit CopyOnWriteBuffer(size_t size) {
    Allocate(size);
    if (header_) header_->size = size;
  }

  CopyOnWriteBuffer(size_t size, size_t capacity) {
    const size_t alloc_capacity = std::max(size, capacity);
    Allocate(alloc_capacity);
    if (header_) header_->size = size;
  }

  CopyOnWriteBuffer(const uint8_t* data, size_t size) {
    if (size == 0) return;
    Allocate(size);
    std::memcpy(header_->data(), data, size);
    header_->size = size;
  }

  CopyOnWriteBuffer(const CopyOnWriteBuffer& other) noexcept
      : header_(other.header_) {
    if (header_) header_->refs.fetch_add(1, std::memory_order_relaxed);
  }

  CopyOnWriteBuffer(CopyOnWriteBuffer&& other) noexcept
      : header_(std::exchange(other.header_, nullptr)) {}

  CopyOnWriteBuffer& operator=(const CopyOnWriteBuffer& other) noexcept {
    if (this == &other || header_ == other.header_) return *this;
    Release();
    header_ = other.header_;
    if (header_) header_->refs.fetch_add(1, std::memory_order_relaxed);
    return *this;
  }

  CopyOnWriteBuffer& operator=(CopyOnWriteBuffer&& other) noexcept {
    if (this == &other) return *this;
    Release();
    header_ = std::exchange(other.header_, nullptr);
    return *this;
  }

  ~CopyOnWriteBuffer() { Release(); }

  void SetData(const uint8_t* data, size_t size) {
    if (size == 0) {
      Release();
      return;
    }
    if (header_ && header_->refs.load(std::memory_order_acquire) == 1 &&
        header_->capacity >= size) {
      std::memcpy(header_->data(), data, size);
      header_->size = size;
      return;
    }
    Allocate(size);
    std::memcpy(header_->data(), data, size);
    header_->size = size;
  }

  // Ensures unique writable storage of `size` bytes without preserving
  // prior contents when reallocating or unsharing.
  uint8_t* EnsureWritableSize(size_t size) {
    if (size == 0) {
      Release();
      return nullptr;
    }
    if (header_ && header_->refs.load(std::memory_order_acquire) == 1 &&
        header_->capacity >= size) {
      header_->size = size;
      return header_->data();
    }
    Allocate(size);
    header_->size = size;
    return header_->data();
  }

  const uint8_t* data() const { return header_ ? header_->data() : nullptr; }

  uint8_t* MutableData() {
    EnsureUnique();
    return header_ ? header_->data() : nullptr;
  }

  size_t size() const { return header_ ? header_->size : 0; }

  size_t capacity() const { return header_ ? header_->capacity : 0; }

  bool IsUnique() const noexcept {
    return header_ && header_->refs.load(std::memory_order_acquire) == 1;
  }

  uint8_t& operator[](size_t index) {
    if (!header_ || index >= header_->size) {
      throw std::out_of_range("index out of range");
    }
    EnsureUnique();
    return header_->data()[index];
  }

  const uint8_t& operator[](size_t index) const {
    if (!header_ || index >= header_->size) {
      throw std::out_of_range("index out of range");
    }
    return header_->data()[index];
  }

 private:
  struct alignas(16) Header {
    std::atomic<uint32_t> refs{1};
    size_t size = 0;
    size_t capacity = 0;

    uint8_t* data() noexcept { return reinterpret_cast<uint8_t*>(this + 1); }
    const uint8_t* data() const noexcept {
      return reinterpret_cast<const uint8_t*>(this + 1);
    }
  };

  static Header* CreateHeader(size_t capacity) {
    void* raw = ::operator new(sizeof(Header) + capacity,
                               std::align_val_t{alignof(Header)});
    auto* hdr = new (raw) Header{};
    hdr->capacity = capacity;
    return hdr;
  }

  void Release() noexcept {
    if (!header_) return;
    if (header_->refs.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      Header* hdr = header_;
      hdr->~Header();
      ::operator delete(hdr, std::align_val_t{alignof(Header)});
    }
    header_ = nullptr;
  }

  void Allocate(size_t capacity) {
    Release();
    if (capacity == 0) return;
    header_ = CreateHeader(capacity);
  }

  void EnsureUnique() {
    if (!header_ || header_->refs.load(std::memory_order_acquire) == 1) return;
    Header* new_hdr = CreateHeader(header_->capacity);
    std::memcpy(new_hdr->data(), header_->data(), header_->size);
    new_hdr->size = header_->size;
    Release();
    header_ = new_hdr;
  }

  Header* header_ = nullptr;
};
}  // namespace minirtc

#endif
