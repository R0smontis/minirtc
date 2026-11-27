#ifndef _RINGBUFFER_H_
#define _RINGBUFFER_H_

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>

namespace minirtc {

int RingBufferDummy();

// Owning copy of a byte buffer. Historically the destructor used scalar
// `delete` on memory allocated with `new char[size]`, which is undefined
// behavior; the copy-assignment operator also leaked the previous allocation
// and mis-handled self-assignment. Both are fixed here, with a move
// constructor/assignment so the object is cheap to pass around.
class Data {
 public:
  Data() = default;

  Data(const char* data, uint32_t size) {
    data_ = new char[size];
    memcpy(data_, data, size);
    size_ = size;
  }

  Data(const Data& obj) {
    if (obj.data_ && obj.size_ > 0) {
      data_ = new char[obj.size_];
      memcpy(data_, obj.data_, obj.size_);
      size_ = obj.size_;
    }
  }

  Data(Data&& obj) noexcept : data_(obj.data_), size_(obj.size_) {
    obj.data_ = nullptr;
    obj.size_ = 0;
  }

  Data& operator=(const Data& obj) {
    if (this == &obj) {
      return *this;
    }
    // Copy-and-swap via a fresh allocation so failure leaves *this intact
    // and the previous allocation is always released exactly once.
    char* new_data = nullptr;
    if (obj.data_ && obj.size_ > 0) {
      new_data = new char[obj.size_];
      memcpy(new_data, obj.data_, obj.size_);
    }
    delete[] data_;
    data_ = new_data;
    size_ = obj.size_;
    return *this;
  }

  Data& operator=(Data&& obj) noexcept {
    if (this == &obj) {
      return *this;
    }
    delete[] data_;
    data_ = obj.data_;
    size_ = obj.size_;
    obj.data_ = nullptr;
    obj.size_ = 0;
    return *this;
  }

  ~Data() {
    delete[] data_;
    data_ = nullptr;
    size_ = 0;
  }

  uint32_t size() const { return size_; }
  char* data() const { return data_; }

 public:
  char* data_ = nullptr;
  uint32_t size_ = 0;
};

// Bounded MPMC ring buffer with blocking-free semantics.
//
// The previous implementation kept `m_front`/`m_rear` as plain unsigned ints
// with no synchronization at all while producers pushed from UI/KCP threads
// and the consumer popped on a sender thread — a genuine data race (torn
// indices, lost or double-consumed packets). All state is now guarded by a
// single mutex. The critical sections are a handful of instructions (no
// allocation, no copies beyond moving the element), so contention overhead is
// negligible compared to the surrounding network I/O, while correctness is
// unconditional: every API contract (isFull/isEmpty/push/pop/clear) now
// reflects a consistent snapshot.
//
// The public API is unchanged so existing callers in rtp_data_sender,
// rtp_audio_sender, rtp_video_sender and rtp_video_receiver keep compiling
// unmodified and all of them gain thread safety.
template <typename T>
class RingBuffer {
 public:
  RingBuffer(unsigned size = 1280) : m_size(size), m_front(0), m_rear(0) {
    m_data = new T[size];
  }

  ~RingBuffer() {
    delete[] m_data;
    m_data = nullptr;
  }

  RingBuffer(const RingBuffer&) = delete;
  RingBuffer& operator=(const RingBuffer&) = delete;

  bool isEmpty() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_front == m_rear;
  }

  bool isFull() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_front == (m_rear + 1) % m_size;
  }

  bool push(T value) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_front == (m_rear + 1) % m_size) {
      return false;
    }
    if (!m_data) {
      return false;
    }
    m_data[m_rear] = std::move(value);
    m_rear = (m_rear + 1) % m_size;
    return true;
  }

  std::optional<T> pop() {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_front == m_rear) {
      return std::nullopt;
    }
    std::optional<T> value = std::move(m_data[m_front]);
    m_front = (m_front + 1) % m_size;
    return value;
  }

  unsigned int front() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_front;
  }

  unsigned int rear() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_rear;
  }

  // Number of slots allocated, including the always-empty separator slot.
  unsigned int size() const { return m_size; }

  // Number of elements currently stored.
  unsigned int count() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return (m_rear + m_size - m_front) % m_size;
  }

  bool clear() {
    std::lock_guard<std::mutex> lock(m_mutex);
    // Actually reset the slots so held resources (e.g. unique_ptr payloads)
    // are released, instead of only rewinding the indices and leaking them
    // until overwritten.
    for (unsigned i = 0; i < m_size; ++i) {
      m_data[i] = T{};
    }
    m_front = 0;
    m_rear = 0;
    return true;
  }

 private:
  unsigned int m_size;
  unsigned int m_front;
  unsigned int m_rear;
  T* m_data;
  mutable std::mutex m_mutex;
};
}  // namespace minirtc

#endif
