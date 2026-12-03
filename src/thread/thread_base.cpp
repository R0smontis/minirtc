#include "thread_base.h"

#include "log.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

namespace minirtc {

ThreadBase::ThreadBase()
    : period_(std::chrono::milliseconds(100)),
      thread_name_("UnnamedThread"),
      running_(false),
      pause_(false) {
#ifdef _WIN32
  wake_event_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
  timer_ = CreateWaitableTimerExW(nullptr, nullptr,
                                  CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                  TIMER_ALL_ACCESS);
  if (!timer_) {
    timer_ = CreateWaitableTimerW(nullptr, FALSE, nullptr);
  }
#endif
}

ThreadBase::~ThreadBase() {
  Stop();
#ifdef _WIN32
  if (timer_) CloseHandle(static_cast<HANDLE>(timer_));
  if (wake_event_) CloseHandle(static_cast<HANDLE>(wake_event_));
#endif
}

void ThreadBase::Start() {
  {
    std::lock_guard<std::mutex> lock(cv_mtx_);
    if (running_) {
      return;
    }
    running_ = true;
  }

  std::thread t(&ThreadBase::Run, this);
  thread_ = std::move(t);
}

void ThreadBase::Stop() {
  {
    std::lock_guard<std::mutex> lock(cv_mtx_);
    if (!running_) {
      return;
    }
    running_ = false;
  }

#ifdef _WIN32
  if (wake_event_) SetEvent(static_cast<HANDLE>(wake_event_));
#endif
  cv_.notify_all();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void ThreadBase::Pause() { pause_ = true; }

void ThreadBase::Resume() { pause_ = false; }

void ThreadBase::SetPeriod(std::chrono::milliseconds period) {
  std::lock_guard<std::mutex> lock(cv_mtx_);
  period_ = period;
}

void ThreadBase::SetThreadName(const std::string& name) {
  std::lock_guard<std::mutex> lock(cv_mtx_);
  thread_name_ = name;
}

std::string ThreadBase::GetThreadName() {
  std::lock_guard<std::mutex> lock(cv_mtx_);
  return thread_name_;
}

void ThreadBase::RequestProcess() {
  {
    std::lock_guard<std::mutex> lock(cv_mtx_);
    process_requested_ = true;
  }
#ifdef _WIN32
  if (wake_event_) SetEvent(static_cast<HANDLE>(wake_event_));
#endif
  cv_.notify_one();
}

void ThreadBase::Run() {
  std::unique_lock<std::mutex> lock(cv_mtx_);
  while (running_) {
    std::chrono::milliseconds wait = period_;
    const int64_t hint_ms = ProcessDelayHintMs();
    if (hint_ms >= 0 && hint_ms < wait.count()) {
      wait = std::chrono::milliseconds(hint_ms);
    }
    if (wait.count() > 0 && !process_requested_) {
#ifdef _WIN32
      if (wake_event_ && timer_) {
        ResetEvent(static_cast<HANDLE>(wake_event_));
        if (running_ && !process_requested_) {
          lock.unlock();
          LARGE_INTEGER due{};
          due.QuadPart = -(static_cast<int64_t>(wait.count()) * 10'000LL);
          HANDLE handles[2] = {static_cast<HANDLE>(wake_event_),
                               static_cast<HANDLE>(timer_)};
          if (SetWaitableTimer(static_cast<HANDLE>(timer_), &due, 0, nullptr,
                               nullptr, FALSE)) {
            WaitForMultipleObjects(2, handles, FALSE, INFINITE);
          } else {
            WaitForSingleObject(static_cast<HANDLE>(wake_event_),
                                static_cast<DWORD>(wait.count()));
          }
          lock.lock();
        }
      } else
#endif
      {
        cv_.wait_for(lock, wait,
                     [this] { return !running_ || process_requested_; });
      }
    }
    if (!running_) break;
    process_requested_ = false;
    lock.unlock();
    Process();
    lock.lock();
  }
}
}  // namespace minirtc
