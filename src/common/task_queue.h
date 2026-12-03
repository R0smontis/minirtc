#ifndef _TASK_QUEUE_H_
#define _TASK_QUEUE_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#define MINIRTC_TASKQUEUE_CLEANED_WIN32_LEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#define MINIRTC_TASKQUEUE_CLEANED_NOMINMAX
#endif
#include <windows.h>
#ifdef MINIRTC_TASKQUEUE_CLEANED_NOMINMAX
#undef NOMINMAX
#undef MINIRTC_TASKQUEUE_CLEANED_NOMINMAX
#endif
#ifdef MINIRTC_TASKQUEUE_CLEANED_WIN32_LEAN
#undef WIN32_LEAN_AND_MEAN
#undef MINIRTC_TASKQUEUE_CLEANED_WIN32_LEAN
#endif
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

#include "any_invocable.h"
#include "log.h"

namespace minirtc {

class TaskQueue {
 public:
  TaskQueue(std::string task_name, bool log_enabled = false,
            size_t numThreads = 1)
      : task_name_(std::move(task_name)),
        log_enabled_(log_enabled),
        stop_(false) {
    workers_.reserve(numThreads);
    for (size_t i = 0; i < numThreads; ++i) {
      workers_.emplace_back([this]() { this->WorkerThread(); });
    }
  }

  ~TaskQueue() { Stop(); }

  bool PostTask(AnyInvocable<void()> task) {
    if (!task) return false;
#ifdef _WIN32
    HANDLE to_wake = nullptr;
#else
    bool notify = false;
#endif
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stop_) return false;
      immediateQueue_.push_back(std::move(task));
#ifdef _WIN32
      for (WorkerWaitState* w : worker_wait_states_) {
        if (w->sleeping) {
          w->sleeping = false;
          to_wake = w->wake_event;
          break;
        }
      }
#else
      notify = (waiting_workers_ > 0);
#endif
    }
#ifdef _WIN32
    if (to_wake) SetEvent(to_wake);
#else
    if (notify) cond_var_.notify_one();
#endif
    return true;
  }

  bool IsCurrent() const { return current_queue_ == this; }

  bool PostDelayedTask(AnyInvocable<void()> task, int delay_ms) {
    if (delay_ms <= 0) {
      return PostTask(std::move(task));
    }
    auto delay = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::milliseconds(delay_ms));
    return PostDelayedTaskAt(std::move(task),
                             std::chrono::steady_clock::now() + delay);
  }

  bool PostDelayedHighPrecisionTask(AnyInvocable<void()> task,
                                    std::chrono::microseconds delay) {
    if (delay.count() <= 0) {
      return PostTask(std::move(task));
    }
    auto precise_delay =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(delay);
    return PostDelayedTaskAt(std::move(task),
                             std::chrono::steady_clock::now() + precise_delay);
  }

  void ClearTasks() {
    decltype(immediateQueue_) cleared_immediate;
    decltype(taskQueue_) cleared_tasks;
#ifdef _WIN32
    std::vector<HANDLE> to_wake;
#endif
    {
      std::lock_guard<std::mutex> lock(mutex_);
      immediateQueue_.swap(cleared_immediate);
      taskQueue_.swap(cleared_tasks);
#ifdef _WIN32
      for (WorkerWaitState* w : worker_wait_states_) {
        if (w->sleeping) {
          w->sleeping = false;
          to_wake.push_back(w->wake_event);
        }
      }
#endif
    }
#ifdef _WIN32
    for (HANDLE ev : to_wake) SetEvent(ev);
#else
    cond_var_.notify_all();
#endif
  }

  void Stop() {
#ifdef _WIN32
    std::vector<HANDLE> to_wake;
#endif
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
#ifdef _WIN32
      for (WorkerWaitState* w : worker_wait_states_) {
        w->sleeping = false;
        to_wake.push_back(w->wake_event);
      }
#endif
    }
#ifdef _WIN32
    for (HANDLE ev : to_wake) SetEvent(ev);
#else
    cond_var_.notify_all();
#endif
    for (std::thread& worker : workers_) {
      if (worker.joinable()) {
        worker.join();
      }
    }
    workers_.clear();
  }

 private:
#ifdef _WIN32
  struct WorkerWaitState {
    HANDLE wake_event = nullptr;
    HANDLE timer = nullptr;
    bool sleeping = false;
    std::chrono::steady_clock::time_point wake_deadline{};
  };
#endif

  bool PostDelayedTaskAt(
      AnyInvocable<void()> task,
      std::chrono::steady_clock::time_point execute_time) {
    if (!task) return false;
#ifdef _WIN32
    HANDLE to_wake = nullptr;
#else
    bool notify = false;
#endif
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stop_) {
        return false;
      }
      const bool earlier =
          taskQueue_.empty() || execute_time < taskQueue_.top().execute_time;
      taskQueue_.emplace(execute_time, next_sequence_id_++, std::move(task));
#ifdef _WIN32
      if (earlier) {
        for (WorkerWaitState* w : worker_wait_states_) {
          if (w->sleeping && execute_time < w->wake_deadline) {
            w->sleeping = false;
            to_wake = w->wake_event;
            break;
          }
        }
      }
#else
      if (earlier && waiting_workers_ > 0) notify = true;
#endif
    }
#ifdef _WIN32
    if (to_wake) SetEvent(to_wake);
#else
    if (notify) cond_var_.notify_one();
#endif
    return true;
  }

  struct TaskItem {
    std::chrono::steady_clock::time_point enqueue_time;
    std::chrono::steady_clock::time_point execute_time;
    uint64_t sequence_id;
    AnyInvocable<void()> task = nullptr;

    TaskItem(std::chrono::steady_clock::time_point execute_time_,
             uint64_t sequence_id_,
             AnyInvocable<void()> func)
        : enqueue_time(std::chrono::steady_clock::now()),
          execute_time(execute_time_),
          sequence_id(sequence_id_),
          task(std::move(func)) {}

    bool operator>(const TaskItem& other) const {
      if (execute_time != other.execute_time) {
        return execute_time > other.execute_time;
      }
      return sequence_id > other.sequence_id;
    }
  };

  void WorkerThread() {
    struct CurrentQueueGuard {
      const TaskQueue* previous;
      explicit CurrentQueueGuard(const TaskQueue* self)
          : previous(current_queue_) {
        current_queue_ = self;
      }
      ~CurrentQueueGuard() { current_queue_ = previous; }
    } queue_guard(this);

#ifdef _WIN32
    WorkerWaitState wait_state{};
    wait_state.wake_event = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    wait_state.timer = CreateWaitableTimerExW(
        nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
        TIMER_ALL_ACCESS);
    if (!wait_state.timer) {
      wait_state.timer = CreateWaitableTimerW(nullptr, FALSE, nullptr);
    }
    struct WaitStateGuard {
      TaskQueue* self;
      WorkerWaitState* state;
      WaitStateGuard(TaskQueue* s, WorkerWaitState* st) : self(s), state(st) {
        std::lock_guard<std::mutex> lock(self->mutex_);
        self->worker_wait_states_.push_back(state);
      }
      ~WaitStateGuard() {
        {
          std::lock_guard<std::mutex> lock(self->mutex_);
          auto& vec = self->worker_wait_states_;
          for (size_t i = 0; i < vec.size(); ++i) {
            if (vec[i] == state) {
              vec[i] = vec.back();
              vec.pop_back();
              break;
            }
          }
        }
        if (state->timer) CloseHandle(state->timer);
        if (state->wake_event) CloseHandle(state->wake_event);
      }
    } wait_guard(this, &wait_state);
#endif

    while (true) {
      AnyInvocable<void()> next_task;
      bool from_delayed = false;
      std::chrono::steady_clock::time_point delayed_enqueue_time{};

      {
        std::unique_lock<std::mutex> lock(mutex_);
        while (true) {
          if (!immediateQueue_.empty()) {
            next_task = std::move(immediateQueue_.front());
            immediateQueue_.pop_front();
            break;
          }
          if (!taskQueue_.empty()) {
            const auto& top = taskQueue_.top();
            const auto execute_time = top.execute_time;
            const auto now = std::chrono::steady_clock::now();
            if (execute_time <= now) {
              delayed_enqueue_time = top.enqueue_time;
              next_task = std::move(const_cast<TaskItem&>(top).task);
              taskQueue_.pop();
              from_delayed = true;
              break;
            }
            if (stop_) return;
            const auto remaining_us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    execute_time - now)
                    .count();
#ifdef _WIN32
            if (wait_state.wake_event && wait_state.timer) {
              if (remaining_us < 300) {
                lock.unlock();
                std::this_thread::yield();
                lock.lock();
                if (!immediateQueue_.empty()) continue;
                if (stop_ && taskQueue_.empty()) return;
                continue;
              }
              wait_state.sleeping = true;
              wait_state.wake_deadline = execute_time;
              ResetEvent(wait_state.wake_event);
              lock.unlock();
              LARGE_INTEGER due{};
              const int64_t wait_100ns =
                  std::max<int64_t>(1, (remaining_us - 150) * 10);
              due.QuadPart = -wait_100ns;
              HANDLE handles[2] = {wait_state.wake_event, wait_state.timer};
              if (SetWaitableTimer(wait_state.timer, &due, 0, nullptr, nullptr,
                                   FALSE)) {
                WaitForMultipleObjects(2, handles, FALSE, INFINITE);
              } else {
                WaitForSingleObject(wait_state.wake_event,
                                    static_cast<DWORD>((remaining_us + 999) / 1000));
              }
              lock.lock();
              wait_state.sleeping = false;
              continue;
            }
#endif
            ++waiting_workers_;
            cond_var_.wait_until(lock, execute_time);
            --waiting_workers_;
            if (stop_ && immediateQueue_.empty() && taskQueue_.empty()) return;
            continue;
          }

          if (stop_) return;
#ifdef _WIN32
          if (wait_state.wake_event) {
            wait_state.sleeping = true;
            wait_state.wake_deadline =
                std::chrono::steady_clock::time_point::max();
            ResetEvent(wait_state.wake_event);
            lock.unlock();
            WaitForSingleObject(wait_state.wake_event, INFINITE);
            lock.lock();
            wait_state.sleeping = false;
            continue;
          }
#endif
          ++waiting_workers_;
          cond_var_.wait(lock, [this]() {
            return stop_ || !immediateQueue_.empty() || !taskQueue_.empty();
          });
          --waiting_workers_;
        }
      }

      if (!next_task) {
        continue;
      }

      if (log_enabled_) {
        auto start_exec = std::chrono::steady_clock::now();
        if (from_delayed) {
          auto queue_duration =
              std::chrono::duration_cast<std::chrono::milliseconds>(
                  start_exec - delayed_enqueue_time);
          LOG_INFO("[TaskQueue: {}] Task queued for {} ms", task_name_.c_str(),
                   queue_duration.count());
        }
        next_task();
        auto exec_end = std::chrono::steady_clock::now();
        auto exec_duration =
            std::chrono::duration_cast<std::chrono::milliseconds>(exec_end -
                                                                  start_exec);
        LOG_INFO("[TaskQueue: {}] Task executed in {} ms", task_name_,
                 exec_duration.count());
      } else {
        next_task();
      }
    }
  }

  std::string task_name_;
  bool log_enabled_ = false;
  std::vector<std::thread> workers_;
  std::deque<AnyInvocable<void()>> immediateQueue_;
  std::priority_queue<TaskItem, std::vector<TaskItem>, std::greater<>>
      taskQueue_;
  std::mutex mutex_;
  std::condition_variable cond_var_;
  int waiting_workers_ = 0;
#ifdef _WIN32
  std::vector<WorkerWaitState*> worker_wait_states_;
#endif
  bool stop_;
  uint64_t next_sequence_id_ = 0;

  inline static thread_local const TaskQueue* current_queue_ = nullptr;
};
}  // namespace minirtc

#endif  // _TASK_QUEUE_H_
