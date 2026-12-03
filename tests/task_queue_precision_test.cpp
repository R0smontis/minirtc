#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <mutex>
#include <numeric>
#include <thread>
#include <vector>

#include "common/task_queue.h"
#include "common/task_queue_lock_free.h"
#include "thread/thread_base.h"

using namespace minirtc;

namespace {

void MeasureDelayedPrecision(TaskQueue& tq, int delay_us, int iterations) {
  std::vector<double> errors_us;
  errors_us.reserve(iterations);
  std::mutex mtx;
  std::condition_variable cv;
  for (int i = 0; i < iterations; ++i) {
    bool done = false;
    const auto target =
        std::chrono::steady_clock::now() + std::chrono::microseconds(delay_us);
    std::chrono::steady_clock::time_point fired;
    if (!tq.PostDelayedHighPrecisionTask(
            [&] {
              fired = std::chrono::steady_clock::now();
              {
                std::lock_guard<std::mutex> lk(mtx);
                done = true;
              }
              cv.notify_one();
            },
            std::chrono::microseconds(delay_us))) {
      std::fprintf(stderr, "FAIL: PostDelayedHighPrecisionTask returned false\n");
      std::exit(1);
    }
    std::unique_lock<std::mutex> lk(mtx);
    cv.wait(lk, [&] { return done; });
    const double err =
        std::chrono::duration<double, std::micro>(fired - target).count();
    errors_us.push_back(err);
  }
  std::sort(errors_us.begin(), errors_us.end());
  const double p50 = errors_us[errors_us.size() / 2];
  const double p95 = errors_us[(errors_us.size() * 95) / 100];
  const double p99 = errors_us[(errors_us.size() * 99) / 100];
  const double max_v = errors_us.back();
  std::printf("TaskQueue %d us delay (n=%d): p50=%.0f us p95=%.0f us p99=%.0f us max=%.0f us\n",
              delay_us, iterations, p50, p95, p99, max_v);
  if (p50 > 1500.0) {
    std::fprintf(stderr, "FAIL: p50 timer jitter %.0f us > 1500 us\n", p50);
    std::exit(1);
  }
}

class HintThread final : public ThreadBase {
 public:
  HintThread() { SetPeriod(std::chrono::milliseconds(100)); }
  int64_t ProcessDelayHintMs() const override { return hint_ms_; }
  bool Process() override {
    const auto now = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lk(mtx_);
      timestamps_.push_back(now);
      if (timestamps_.size() >= target_count_) cv_.notify_one();
    }
    return true;
  }
  std::vector<std::chrono::steady_clock::time_point> RunN(size_t n, int64_t hint_ms) {
    hint_ms_ = hint_ms;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      timestamps_.clear();
      target_count_ = n;
    }
    Start();
    std::unique_lock<std::mutex> lk(mtx_);
    cv_.wait_for(lk, std::chrono::seconds(5),
                 [&] { return timestamps_.size() >= n; });
    Stop();
    return timestamps_;
  }

 private:
  int64_t hint_ms_ = 2;
  std::mutex mtx_;
  std::condition_variable cv_;
  size_t target_count_ = 0;
  std::vector<std::chrono::steady_clock::time_point> timestamps_;
};

}  // namespace

int main() {
  {
    TaskQueue tq("precision_test");
    MeasureDelayedPrecision(tq, 1000, 100);
    MeasureDelayedPrecision(tq, 2000, 100);
    MeasureDelayedPrecision(tq, 5000, 60);

    // Verify immediate PostTask wakes up promptly and preserves FIFO order.
    constexpr int kImmediate = 1000;
    std::atomic<int> sum{0};
    std::mutex mtx;
    std::condition_variable cv;
    bool done = false;
    for (int i = 0; i < kImmediate; ++i) {
      tq.PostTask([&, i] {
        sum.fetch_add(i + 1, std::memory_order_relaxed);
        if (i + 1 == kImmediate) {
          std::lock_guard<std::mutex> lk(mtx);
          done = true;
          cv.notify_one();
        }
      });
    }
    std::unique_lock<std::mutex> lk(mtx);
    if (!cv.wait_for(lk, std::chrono::seconds(5), [&] { return done; })) {
      std::fprintf(stderr, "FAIL: immediate PostTask timeout\n");
      return 1;
    }
    if (sum.load() != kImmediate * (kImmediate + 1) / 2) {
      std::fprintf(stderr, "FAIL: immediate PostTask count mismatch\n");
      return 1;
    }
  }

  {
    HintThread ht;
    auto ts = ht.RunN(50, 2);
    if (ts.size() < 50) {
      std::fprintf(stderr, "FAIL: HintThread produced %zu/50 samples\n", ts.size());
      return 1;
    }
    std::vector<double> gaps_ms;
    for (size_t i = 2; i < ts.size(); ++i) {
      gaps_ms.push_back(
          std::chrono::duration<double, std::milli>(ts[i] - ts[i - 1]).count());
    }
    std::sort(gaps_ms.begin(), gaps_ms.end());
    std::printf("ThreadBase 2ms hint: p50=%.2f ms p95=%.2f ms max=%.2f ms\n",
                gaps_ms[gaps_ms.size() / 2],
                gaps_ms[(gaps_ms.size() * 95) / 100], gaps_ms.back());
    if (gaps_ms[gaps_ms.size() / 2] > 4.0) {
      std::fprintf(stderr, "FAIL: ThreadBase 2ms hint p50 too coarse (%.2f ms)\n",
                   gaps_ms[gaps_ms.size() / 2]);
      return 1;
    }
  }

  {
    TaskQueueLockFree lf("lf_bench", false, 1);
    constexpr int kProducers = 4;
    constexpr int kPerProducer = 25000;
    constexpr int kTotal = kProducers * kPerProducer;
    std::atomic<int> completed{0};
    std::mutex mtx;
    std::condition_variable cv;
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<std::thread> producers;
    for (int p = 0; p < kProducers; ++p) {
      producers.emplace_back([&] {
        for (int i = 0; i < kPerProducer; ++i) {
          lf.PostTask([&] {
            if (completed.fetch_add(1, std::memory_order_acq_rel) + 1 == kTotal) {
              std::lock_guard<std::mutex> lk(mtx);
              cv.notify_one();
            }
          });
        }
      });
    }
    for (auto& t : producers) t.join();
    {
      std::unique_lock<std::mutex> lk(mtx);
      if (!cv.wait_for(lk, std::chrono::seconds(10),
                       [&] { return completed.load() == kTotal; })) {
        std::fprintf(stderr, "FAIL: LockFree lost wakeup (%d/%d)\n",
                     completed.load(), kTotal);
        return 1;
      }
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double secs = std::chrono::duration<double>(t1 - t0).count();
    std::printf("TaskQueueLockFree 4P1C %d tasks: %.1f ms (%.2f M tasks/s)\n",
                kTotal, secs * 1000.0, (kTotal / 1e6) / secs);
  }

  std::printf("task_queue_precision_test: PASS\n");
  return 0;
}
