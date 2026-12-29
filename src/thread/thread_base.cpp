#include "thread_base.h"

#include "log.h"
#ifdef __APPLE__
#include <TargetConditionals.h>
#include <pthread/qos.h>
#endif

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
#elif defined(__APPLE__)
#include <sys/event.h>
#include <unistd.h>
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
#elif defined(__APPLE__)
  kq_ = kqueue();
  if (kq_ >= 0) {
    struct kevent reg {};
    EV_SET(&reg, 1, EVFILT_USER, EV_ADD | EV_CLEAR, 0, 0, nullptr);
    if (kevent(kq_, &reg, 1, nullptr, 0, nullptr) < 0) {
      close(kq_);
      kq_ = -1;
    }
  }
#endif
}

ThreadBase::~ThreadBase() {
  Stop();
#ifdef _WIN32
  if (timer_) CloseHandle(static_cast<HANDLE>(timer_));
  if (wake_event_) CloseHandle(static_cast<HANDLE>(wake_event_));
#elif defined(__APPLE__)
  if (kq_ >= 0) {
    close(kq_);
    kq_ = -1;
  }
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
#ifdef __APPLE__
    if (kq_ >= 0 && kq_sleeping_) {
      kq_sleeping_ = false;
      struct kevent ev {};
      EV_SET(&ev, 1, EVFILT_USER, 0, NOTE_TRIGGER, 0, nullptr);
      kevent(kq_, &ev, 1, nullptr, 0, nullptr);
    }
#endif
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

void ThreadBase::SetHighPriority(bool enabled) {
  std::lock_guard<std::mutex> lock(cv_mtx_);
  high_priority_ = enabled;
}

std::string ThreadBase::GetThreadName() {
  std::lock_guard<std::mutex> lock(cv_mtx_);
  return thread_name_;
}

void ThreadBase::RequestProcess() {
  {
    std::lock_guard<std::mutex> lock(cv_mtx_);
    process_requested_ = true;
#ifdef __APPLE__
    if (kq_ >= 0 && kq_sleeping_) {
      kq_sleeping_ = false;
      struct kevent ev {};
      EV_SET(&ev, 1, EVFILT_USER, 0, NOTE_TRIGGER, 0, nullptr);
      kevent(kq_, &ev, 1, nullptr, 0, nullptr);
    }
#endif
  }
#ifdef _WIN32
  if (wake_event_) SetEvent(static_cast<HANDLE>(wake_event_));
#endif
  cv_.notify_one();
}

void ThreadBase::Run() {
  std::unique_lock<std::mutex> lock(cv_mtx_);
#ifdef _WIN32
  if (high_priority_) {
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
  }
#elif defined(__APPLE__) && TARGET_OS_OSX
  if (high_priority_) pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
  while (running_) {
    std::chrono::milliseconds wait =
        period_.count() > 0 ? period_ : std::chrono::milliseconds(1);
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
#elif defined(__APPLE__)
      if (kq_ >= 0) {
        kq_sleeping_ = true;
        const intptr_t timeout_us =
            static_cast<intptr_t>(wait.count()) * 1000;
        lock.unlock();
        struct kevent change {};
        EV_SET(&change, 2, EVFILT_TIMER, EV_ADD | EV_ENABLE | EV_ONESHOT,
               NOTE_USECONDS | NOTE_CRITICAL, timeout_us, nullptr);
        struct kevent events[2];
        kevent(kq_, &change, 1, events, 2, nullptr);
        lock.lock();
        kq_sleeping_ = false;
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
