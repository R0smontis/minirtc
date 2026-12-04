/*
 * @Author: DI JUNKUN
 * @Date: 2025-03-14
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _ANY_INVOCABLE_H_
#define _ANY_INVOCABLE_H_

#include <cstddef>
#include <functional>
#include <new>
#include <type_traits>
#include <utility>

namespace minirtc {

template <typename Signature>
class AnyInvocable;

template <typename R, typename... Args>
class AnyInvocable<R(Args...)> {
 public:
  AnyInvocable() noexcept = default;

  AnyInvocable(std::nullptr_t) noexcept {}

  template <
      typename Callable,
      typename DecayC = std::decay_t<Callable>,
      typename = std::enable_if_t<
          !std::is_same_v<DecayC, AnyInvocable> &&
          !std::is_same_v<DecayC, std::nullptr_t>>>
  AnyInvocable(Callable&& callable) {
    if constexpr (std::is_pointer_v<DecayC> &&
                  std::is_function_v<std::remove_pointer_t<DecayC>>) {
      if (callable == nullptr) return;
    }
    if constexpr (FitsInline<DecayC>()) {
      ::new (static_cast<void*>(storage_))
          DecayC(std::forward<Callable>(callable));
      ops_ = &kInlineOps<DecayC>;
    } else {
      DecayC* ptr = new DecayC(std::forward<Callable>(callable));
      ::new (static_cast<void*>(storage_)) DecayC*(ptr);
      ops_ = &kHeapOps<DecayC>;
    }
  }

  AnyInvocable(const AnyInvocable&) = delete;
  AnyInvocable& operator=(const AnyInvocable&) = delete;

  AnyInvocable(AnyInvocable&& other) noexcept : ops_(other.ops_) {
    if (ops_) {
      ops_->move_construct(storage_, other.storage_);
      other.ops_ = nullptr;
    }
  }

  AnyInvocable& operator=(AnyInvocable&& other) noexcept {
    if (this == &other) return *this;
    Reset();
    if (other.ops_) {
      ops_ = other.ops_;
      ops_->move_construct(storage_, other.storage_);
      other.ops_ = nullptr;
    }
    return *this;
  }

  AnyInvocable& operator=(std::nullptr_t) noexcept {
    Reset();
    return *this;
  }

  ~AnyInvocable() { Reset(); }

  R operator()(Args... args) {
    if (!ops_) {
      throw std::bad_function_call();
    }
    if constexpr (std::is_void_v<R>) {
      ops_->invoke(storage_, std::forward<Args>(args)...);
    } else {
      return ops_->invoke(storage_, std::forward<Args>(args)...);
    }
  }

  explicit operator bool() const noexcept { return ops_ != nullptr; }

 private:
  static constexpr size_t kInlineSize = 64;
  static constexpr size_t kInlineAlign = alignof(std::max_align_t);

  template <typename T>
  static constexpr bool FitsInline() noexcept {
    return sizeof(T) <= kInlineSize && alignof(T) <= kInlineAlign &&
           std::is_nothrow_move_constructible_v<T>;
  }

  struct Ops {
    R (*invoke)(void*, Args&&...);
    void (*move_construct)(void*, void*) noexcept;
    void (*destroy)(void*) noexcept;
  };

  template <typename T>
  static R InvokeInline(void* storage, Args&&... args) {
    T& fn = *std::launder(reinterpret_cast<T*>(storage));
    if constexpr (std::is_void_v<R>) {
      fn(std::forward<Args>(args)...);
    } else {
      return fn(std::forward<Args>(args)...);
    }
  }

  template <typename T>
  static void MoveInline(void* dst, void* src) noexcept {
    T* src_ptr = std::launder(reinterpret_cast<T*>(src));
    ::new (dst) T(std::move(*src_ptr));
    src_ptr->~T();
  }

  template <typename T>
  static void DestroyInline(void* storage) noexcept {
    std::launder(reinterpret_cast<T*>(storage))->~T();
  }

  template <typename T>
  static constexpr Ops kInlineOps = {&InvokeInline<T>, &MoveInline<T>,
                                     &DestroyInline<T>};

  template <typename T>
  static R InvokeHeap(void* storage, Args&&... args) {
    T* fn = *std::launder(reinterpret_cast<T**>(storage));
    if constexpr (std::is_void_v<R>) {
      (*fn)(std::forward<Args>(args)...);
    } else {
      return (*fn)(std::forward<Args>(args)...);
    }
  }

  template <typename T>
  static void MoveHeap(void* dst, void* src) noexcept {
    T** src_ptr = std::launder(reinterpret_cast<T**>(src));
    ::new (dst) T*(*src_ptr);
    *src_ptr = nullptr;
  }

  template <typename T>
  static void DestroyHeap(void* storage) noexcept {
    T** ptr = std::launder(reinterpret_cast<T**>(storage));
    delete *ptr;
    *ptr = nullptr;
  }

  template <typename T>
  static constexpr Ops kHeapOps = {&InvokeHeap<T>, &MoveHeap<T>,
                                   &DestroyHeap<T>};

  void Reset() noexcept {
    if (ops_) {
      ops_->destroy(storage_);
      ops_ = nullptr;
    }
  }

  alignas(kInlineAlign) std::byte storage_[kInlineSize];
  const Ops* ops_ = nullptr;
};

template <typename R, typename... Args>
AnyInvocable<R(Args...)> MakeMoveOnlyFunction(std::function<R(Args...)>&& f) {
  return AnyInvocable<R(Args...)>(std::move(f));
}
}  // namespace minirtc

#endif  // _ANY_INVOCABLE_H_