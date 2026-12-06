#ifndef _THREAD_BASE_H_
#define _THREAD_BASE_H_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

namespace minirtc {

class ThreadBase {
 public:
  ThreadBase();
  virtual ~ThreadBase();

 public:
  void Start();
  void Stop();

  void Pause();
  void Resume();

  void SetPeriod(std::chrono::milliseconds period);
  void SetThreadName(const std::string& name);
  void SetHighPriority(bool enabled);
  std::string GetThreadName();
  virtual bool Process() = 0;

  // Optional deadline hint as a RELATIVE delay: milliseconds from now until
  // the subclass's next time-sensitive deadline. -1 (the default) means "no
  // pending deadline — wait the full period"; 0 means "already due — run
  // immediately". When a subclass reports a non-negative delay, the run loop
  // shortens its next wait to min(period, that delay), so deadline-driven work
  // (e.g. a playout buffer) is released within ~1 ms of its target rather than
  // quantized to the full process period. A relative delay is used so there is
  // no clock-domain coupling between the subclass and the threading primitive.
  // The hook runs on the process thread between passes; it must be cheap and
  // lock-free.
  virtual int64_t ProcessDelayHintMs() const { return -1; }

 protected:
  void RequestProcess();

 private:
  void Run();

 private:
  std::thread thread_;
  std::chrono::milliseconds period_;
  std::string thread_name_;

  std::condition_variable cv_;
  std::mutex cv_mtx_;
  bool process_requested_ = false;
  bool high_priority_ = false;

  std::atomic<bool> running_;
  std::atomic<bool> pause_;
#ifdef _WIN32
  void* wake_event_ = nullptr;
  void* timer_ = nullptr;
#elif defined(__APPLE__)
  int kq_ = -1;
  bool kq_sleeping_ = false;
#endif
};
}  // namespace minirtc

#endif
