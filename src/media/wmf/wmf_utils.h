/*
 * @Author: DI JUNKUN
 * @Date: 2026-10-22
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _WMF_UTILS_H_
#define _WMF_UTILS_H_

#include <Windows.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mftransform.h>
#include <wrl/client.h>

#include <condition_variable>
#include <exception>
#include <future>
#include <mutex>
#include <optional>
#include <thread>
#include <type_traits>
#include <vector>

struct MiniRtcNativeVideoFrame;

namespace minirtc::wmf {
using Microsoft::WRL::ComPtr;

// All COM objects are created, used and released in the same MTA. Callbacks
// remain on the caller's thread, outside this worker and its internal locks.
class CodecThread {
 public:
  CodecThread();
  ~CodecThread();
  CodecThread(const CodecThread&) = delete;
  CodecThread& operator=(const CodecThread&) = delete;

  HRESULT Status() const { return status_; }

  template <typename F>
  auto Call(F&& function) -> std::invoke_result_t<F> {
    using Result = std::invoke_result_t<F>;
    struct State {
      F& fn;
      std::conditional_t<std::is_void_v<Result>, bool, std::optional<Result>>
          out{};
      std::exception_ptr err;
    } state{function};

    WorkItem item;
    item.context = &state;
    item.invoke = [](void* raw) {
      auto* s = static_cast<State*>(raw);
      try {
        if constexpr (std::is_void_v<Result>) {
          s->fn();
          s->out = true;
        } else {
          s->out.emplace(s->fn());
        }
      } catch (...) {
        s->err = std::current_exception();
      }
    };

    Enqueue(&item);
    {
      std::unique_lock<std::mutex> lock(item.done_mutex);
      item.done_cv.wait(lock, [&item] { return item.done; });
    }
    if (state.err) std::rethrow_exception(state.err);
    if constexpr (!std::is_void_v<Result>) {
      return std::move(*state.out);
    }
  }

 private:
  struct WorkItem {
    void (*invoke)(void*) = nullptr;
    void* context = nullptr;
    std::mutex done_mutex;
    std::condition_variable done_cv;
    bool done = false;
    WorkItem* next = nullptr;
  };

  void Enqueue(WorkItem* item);

  HRESULT status_ = E_FAIL;
  std::mutex mutex_;
  std::condition_variable ready_;
  WorkItem* head_ = nullptr;
  WorkItem* tail_ = nullptr;
  bool stopping_ = false;
  std::thread thread_;
};

HRESULT CreateSample(const uint8_t* data, size_t size, LONGLONG time,
                     LONGLONG duration, ComPtr<IMFSample>& sample,
                     const MiniRtcNativeVideoFrame* native_nv12 = nullptr);
HRESULT FillSampleBuffer(IMFSample* sample, IMFMediaBuffer* buffer,
                         const uint8_t* data, size_t size, LONGLONG time,
                         LONGLONG duration,
                         const MiniRtcNativeVideoFrame* native_nv12 = nullptr);
HRESULT ReadOutput(IMFTransform* transform, DWORD stream_id,
                   ComPtr<IMFSample>& sample);
HRESULT ReadOutput(IMFTransform* transform, DWORD stream_id,
                   const MFT_OUTPUT_STREAM_INFO& info,
                   ComPtr<IMFSample>& sample,
                   ComPtr<IMFSample>& reusable_sample);
HRESULT ReadBytes(IMFSample* sample, std::vector<uint8_t>& bytes);
void ShutdownTransform(ComPtr<IMFTransform>& transform);

struct Nalu {
  size_t offset;
  size_t size;
  uint8_t type;
  bool IsKeySlice(bool hevc) const {
    return hevc ? type >= 16 && type <= 21 : type == 5;
  }
};
std::vector<Nalu> AnnexBNalus(const uint8_t* data, size_t size, bool hevc);

}  // namespace minirtc::wmf
#endif
