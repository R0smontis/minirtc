/*
 * @Author: DI JUNKUN
 * @Date: 2025-06-04
 * Copyright (c) 2025 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _TASK_QUEUE_LOCK_FREE_H_
#define _TASK_QUEUE_LOCK_FREE_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#define MINIRTC_TQLF_CLEANED_WIN32_LEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#define MINIRTC_TQLF_CLEANED_NOMINMAX
#endif
#include <windows.h>
#ifdef MINIRTC_TQLF_CLEANED_NOMINMAX
#undef NOMINMAX
#undef MINIRTC_TQLF_CLEANED_NOMINMAX
#endif
#ifdef MINIRTC_TQLF_CLEANED_WIN32_LEAN
#undef WIN32_LEAN_AND_MEAN
#undef MINIRTC_TQLF_CLEANED_WIN32_LEAN
#endif
#endif

#include "any_invocable.h"
#include "concurrentqueue.h"  // MoodyCamel's lock-free queue
#include "log.h"
#ifdef __APPLE__
#include <TargetConditionals.h>
#include <pthread/qos.h>
#endif

namespace minirtc {

class TaskQueueLockFree {
 public:
  TaskQueueLockFree(std::string task_name, bool log_enabled = false,
                    size_t numThreads = 1, bool high_priority = false)
      : task_name_(std::move(task_name)),
        log_enabled_(log_enabled),
        high_priority_(high_priority) {
    workers_.reserve(numThreads);
    for (size_t i = 0; i < numThreads; ++i) {
      workers_.emplace_back([this]() { this->WorkerThread(); });
    }
  }

  ~TaskQueueLockFree() { Stop(); }

  void PostTask(AnyInvocable<void()> task) {
    if (!task) {
      return;
    }

    // Claim an active-producer slot before reading the stop bit so Stop()
    // cannot finish joining workers while an enqueue is still in flight.
    const uint64_t prev_state =
        state_.fetch_add(1, std::memory_order_acq_rel);
    if (prev_state & kStopBit) {
      ReleaseProducer();
      return;
    }

    TaskItem item;
    item.enqueue_time = std::chrono::steady_clock::now();
    item.task = std::move(task);

    // Increment pending_tasks_ before enqueue() so a consumer can never
    // observe a dequeued task before its count is accounted for.
    pending_tasks_.fetch_add(1, std::memory_order_acq_rel);
    const bool enqueued = task_queue_.enqueue(std::move(item));
    if (!enqueued) {
      pending_tasks_.fetch_sub(1, std::memory_order_acq_rel);
      LOG_ERROR("[TaskQueue: {}] Failed to enqueue task", task_name_);
      ReleaseProducer();
      return;
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    if (waiting_workers_.load(std::memory_order_acquire) > 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      cond_var_.notify_one();
    }

    ReleaseProducer();
  }

  void Stop() {
    std::lock_guard<std::mutex> stop_lock(stop_mutex_);
    const uint64_t prev_state =
        state_.fetch_or(kStopBit, std::memory_order_acq_rel);
    if ((prev_state & kStopBit) == 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      cond_var_.notify_all();
    }

    std::vector<std::thread> workers_to_join;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      workers_to_join.swap(workers_);
    }

    for (std::thread& worker : workers_to_join) {
      if (worker.joinable()) {
        worker.join();
      }
    }
  }

  int PendingTasks() const {
    return pending_tasks_.load(std::memory_order_acquire);
  }

  long long CurrentTaskQueueDelayMs() const { return tls_current_delay_ms_; }
  long long LastQueueDelayMs() const {
    return last_delay_ms_.load(std::memory_order_acquire);
  }
  long long MaxQueueDelayMs() const {
    return max_delay_ms_.load(std::memory_order_acquire);
  }
  double AvgQueueDelayMs() const {
    return avg_delay_ms_.load(std::memory_order_acquire);
  }

 private:
  static constexpr uint64_t kStopBit = uint64_t{1} << 63;

  void ReleaseProducer() {
    const uint64_t after =
        state_.fetch_sub(1, std::memory_order_acq_rel) - 1;
    if (after == kStopBit) {
      std::lock_guard<std::mutex> lock(mutex_);
      cond_var_.notify_all();
    }
  }

  struct TaskItem {
    std::chrono::steady_clock::time_point enqueue_time;
    AnyInvocable<void()> task;
  };

  void WorkerThread() {
#ifdef _WIN32
    if (high_priority_) {
      SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
    }
#elif defined(__APPLE__) && TARGET_OS_OSX
    if (high_priority_) pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    TaskItem item;
    while (true) {
      while (task_queue_.try_dequeue(item)) {
        // A successful dequeue always matches an earlier pending_tasks_++.
        pending_tasks_.fetch_sub(1, std::memory_order_acq_rel);
        if (!item.task) {
          LOG_ERROR("[TaskQueue: {}] Dequeued empty task", task_name_);
          continue;
        }

        auto now = std::chrono::steady_clock::now();
        auto delay_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now - item.enqueue_time)
                            .count();
        tls_current_delay_ms_ = delay_ms;
        last_delay_ms_.store(delay_ms, std::memory_order_release);
        long long prev_max = max_delay_ms_.load(std::memory_order_relaxed);
        if (delay_ms > prev_max) {
          max_delay_ms_.store(delay_ms, std::memory_order_relaxed);
        }
        double prev_avg = avg_delay_ms_.load(std::memory_order_relaxed);
        if (prev_avg == 0.0) {
          avg_delay_ms_.store(static_cast<double>(delay_ms),
                              std::memory_order_relaxed);
        } else {
          double updated = prev_avg * 0.9 + static_cast<double>(delay_ms) * 0.1;
          avg_delay_ms_.store(updated, std::memory_order_relaxed);
        }

        if (log_enabled_) {
          auto start = std::chrono::steady_clock::now();
          try {
            item.task();
          } catch (const std::exception& e) {
            LOG_ERROR("[TaskQueue: {}] Task threw exception: {}", task_name_,
                      e.what());
          } catch (...) {
            LOG_ERROR("[TaskQueue: {}] Task threw unknown exception",
                      task_name_);
          }
          auto end = std::chrono::steady_clock::now();
          auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
              end - start);
          LOG_INFO("[TaskQueue: {}] Task executed in {} ms", task_name_,
                   duration.count());
        } else {
          try {
            item.task();
          } catch (const std::exception& e) {
            LOG_ERROR("[TaskQueue: {}] Task threw exception: {}", task_name_,
                      e.what());
          } catch (...) {
            LOG_ERROR("[TaskQueue: {}] Task threw unknown exception",
                      task_name_);
          }
        }
      }
      if (pending_tasks_.load(std::memory_order_acquire) > 0) {
        // A producer incremented pending_tasks_ and is finishing enqueue().
        std::this_thread::yield();
        continue;
      }

      std::unique_lock<std::mutex> lock(mutex_);
      waiting_workers_.fetch_add(1, std::memory_order_seq_cst);
      cond_var_.wait(lock, [this] {
        return state_.load(std::memory_order_acquire) == kStopBit ||
               pending_tasks_.load(std::memory_order_acquire) > 0;
      });
      waiting_workers_.fetch_sub(1, std::memory_order_relaxed);

      if (state_.load(std::memory_order_acquire) == kStopBit &&
          pending_tasks_.load(std::memory_order_acquire) == 0) {
        break;
      }
    }
  }

 private:
  std::string task_name_;
  bool log_enabled_;
  bool high_priority_ = false;

  std::atomic<uint64_t> state_{0};
  std::atomic<int> pending_tasks_{0};
  std::atomic<int> waiting_workers_{0};
  moodycamel::ConcurrentQueue<TaskItem> task_queue_;
  std::vector<std::thread> workers_;

  std::mutex stop_mutex_;
  std::mutex mutex_;
  std::condition_variable cond_var_;
  inline static thread_local long long tls_current_delay_ms_ = 0;
  std::atomic<long long> last_delay_ms_{0};
  std::atomic<long long> max_delay_ms_{0};
  std::atomic<double> avg_delay_ms_{0.0};
};
}  // namespace minirtc

#endif