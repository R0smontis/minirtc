// Wave-5A data-channel transport benchmark and correctness test.
//
// Covers three things, deterministically and fast:
//   1. RingBuffer multi-producer/multi-consumer stress: 4 producer threads x
//      10,000 packets each must arrive exactly once, bit-intact, with no
//      loss, duplication, or corruption.
//   2. Loopback latency: DataChannelSend wired to DataChannelReceive over an
//      in-process link. On a zero-delay link, one-way delivery latency for
//      reliable (KCP) traffic must be well under 1 ms at p50/p95 (the
//      pre-upgrade pipeline queued messages for up to ~15 ms: 10 ms KCP poll
//      plus 5 ms RTP sender poll). Ping-pong RTT is measured the same way.
//   3. Loss recovery: with 20 ms RTT and 2% random packet loss, 500 reliable
//      messages must arrive 100% and in order.
//
// Compile (standalone, from the repo root):
//   clang++ -std=c++17 -O2 -I src -I src/api -I src/common -I src/log \
//     -I src/thread -I src/ringbuffer -I src/statistics \
//     -I src/rtp/rtp_packet -I src/rtp/rtp_packetizer \
//     -I src/rtcp -I src/rtcp/rtcp_packet -I src/transport \
//     -I src/transport/channel -I src/transport/paced_sender \
//     -I src/qos -I src/ice -I src/ws -I src/fec -I src/frame \
//     -I src/media -I src/media/video/playout -I src/srtp \
//     -I <kcp-include> -I <concurrentqueue-include> \
//     tests/data_channel_latency_test.cpp <sources...> -lkcp -o /tmp/dc_test
// (The xmake target `data_channel_latency_test` wires all of this up.)

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <mutex>
#include <numeric>
#include <random>
#include <set>
#include <thread>
#include <vector>

#include "data_channel_receive.h"
#include "data_channel_send.h"
#include "ringbuffer.h"

using namespace minirtc;
using namespace std::chrono;

namespace {

int failures = 0;
#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

// ---------------------------------------------------------------------------
// 1. RingBuffer MPMC stress
// ---------------------------------------------------------------------------

// Each packet carries a producer id and a sequence number; the consumers
// validate that every (producer, seq) pair arrives exactly once and that the
// payload checksum is intact.
struct StressPacket {
  uint32_t producer = 0;
  uint32_t seq = 0;
  uint64_t checksum = 0;
};

bool TestRingBufferStress() {
  std::printf("[ringbuffer] MPMC stress: 4 producers x 10000 packets\n");
  constexpr int kProducers = 4;
  constexpr int kPerProducer = 10000;
  constexpr int kTotal = kProducers * kPerProducer;

  RingBuffer<StressPacket> ring(1024);  // bounded: producers must retry
  std::atomic<bool> start{false};
  std::atomic<int> produced{0};
  std::atomic<int> consumed{0};

  std::vector<std::set<uint32_t>> seen(kProducers);
  std::mutex seen_mutex;
  std::atomic<int> corrupt{0};
  std::atomic<int> duplicates{0};

  auto produce = [&](int id) {
    while (!start.load(std::memory_order_acquire)) {
    }
    for (uint32_t seq = 0; seq < (uint32_t)kPerProducer; ++seq) {
      StressPacket pkt;
      pkt.producer = (uint32_t)id;
      pkt.seq = seq;
      pkt.checksum = 0x9e3779b97f4a7c15ull * (id + 1) + seq * 0xbf58476d1ce4e5b9ull;
      while (!ring.push(pkt)) {
        std::this_thread::yield();
      }
      produced.fetch_add(1, std::memory_order_relaxed);
    }
  };

  auto consume = [&]() {
    while (!start.load(std::memory_order_acquire)) {
    }
    while (consumed.load(std::memory_order_acquire) < kTotal) {
      auto pkt = ring.pop();
      if (!pkt) {
        if (produced.load(std::memory_order_relaxed) >= kTotal &&
            ring.isEmpty()) {
          break;
        }
        std::this_thread::yield();
        continue;
      }
      const uint64_t expect = 0x9e3779b97f4a7c15ull * (pkt->producer + 1) +
                              pkt->seq * 0xbf58476d1ce4e5b9ull;
      if (pkt->checksum != expect || pkt->producer >= (uint32_t)kProducers ||
          pkt->seq >= (uint32_t)kPerProducer) {
        corrupt.fetch_add(1, std::memory_order_relaxed);
      } else {
        std::lock_guard<std::mutex> lock(seen_mutex);
        if (!seen[pkt->producer].insert(pkt->seq).second) {
          duplicates.fetch_add(1, std::memory_order_relaxed);
        }
      }
      consumed.fetch_add(1, std::memory_order_relaxed);
    }
  };

  std::vector<std::thread> threads;
  for (int i = 0; i < kProducers; ++i) threads.emplace_back(produce, i);
  for (int i = 0; i < 2; ++i) threads.emplace_back(consume);
  start.store(true, std::memory_order_release);
  for (auto& t : threads) t.join();

  int missing = 0;
  for (int p = 0; p < kProducers; ++p) {
    missing += kPerProducer - (int)seen[p].size();
  }
  std::printf("  produced=%d consumed=%d corrupt=%d duplicates=%d missing=%d\n",
              produced.load(), consumed.load(), corrupt.load(),
              duplicates.load(), missing);
  CHECK(corrupt.load() == 0);
  CHECK(duplicates.load() == 0);
  CHECK(missing == 0);
  CHECK(consumed.load() == kTotal);
  return failures == 0;
}

// ---------------------------------------------------------------------------
// 2/3. Loopback link simulation
// ---------------------------------------------------------------------------

// In-process simulated network link with configurable one-way delay, loss,
// and a mutex-protected delivery callback. Packets are delivered on a
// dedicated timer thread so the sender is never blocked by the receiver.
class SimulatedLink {
 public:
  using DeliverFunc = std::function<void(const char*, size_t)>;

  SimulatedLink(double loss_rate, int64_t one_way_delay_us)
      : loss_rate_(loss_rate),
        one_way_delay_us_(one_way_delay_us),
        rng_(0x1234567) {
    worker_ = std::thread([this] { Run(); });
  }

  ~SimulatedLink() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

  void SetDeliverFunc(DeliverFunc fn) {
    std::lock_guard<std::mutex> lock(mu_);
    deliver_ = std::move(fn);
  }

  // Wire entry point. Returns 0 on acceptance, matching the ICE send
  // signature. Never blocks the caller beyond a mutex push.
  int Send(const char* data, size_t size) {
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (dist(rng_) < loss_rate_) {
        dropped_.fetch_add(1, std::memory_order_relaxed);
        return 0;  // silently lost, like UDP
      }
      Pending p;
      p.bytes.assign(data, data + size);
      p.deliver_at = steady_clock::now() + microseconds(one_way_delay_us_);
      queue_.push_back(std::move(p));
      enqueued_.fetch_add(1, std::memory_order_relaxed);
    }
    cv_.notify_one();
    return 0;
  }

  int dropped() const { return dropped_.load(); }

 private:
  struct Pending {
    std::vector<char> bytes;
    steady_clock::time_point deliver_at;
  };

  void Run() {
    std::unique_lock<std::mutex> lock(mu_);
    while (!stop_) {
      if (queue_.empty()) {
        cv_.wait(lock);
        continue;
      }
      auto now = steady_clock::now();
      auto& front = queue_.front();
      if (front.deliver_at > now) {
        cv_.wait_until(lock, front.deliver_at);
        continue;
      }
      Pending p = std::move(front);
      queue_.pop_front();
      DeliverFunc fn = deliver_;
      lock.unlock();
      if (fn) fn(p.bytes.data(), p.bytes.size());
      lock.lock();
    }
  }

  double loss_rate_;
  int64_t one_way_delay_us_;
  std::mt19937_64 rng_;
  std::deque<Pending> queue_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::thread worker_;
  bool stop_ = false;
  DeliverFunc deliver_;
  std::atomic<int> dropped_{0};
  std::atomic<int> enqueued_{0};
};

// Bidirectional test pair: A sends, B receives (and B's ACKs flow back to A).
struct ChannelPair {
  std::unique_ptr<SimulatedLink> a_to_b;
  std::unique_ptr<SimulatedLink> b_to_a;
  std::unique_ptr<DataChannelSend> sender;
  std::unique_ptr<DataChannelReceive> receiver;
  std::function<void(const char*, size_t)> on_receive;

  ChannelPair(double loss_rate, int64_t one_way_delay_us,
              std::function<void(const char*, size_t)> on_recv)
      : on_receive(std::move(on_recv)) {
    a_to_b = std::make_unique<SimulatedLink>(loss_rate, one_way_delay_us);
    b_to_a = std::make_unique<SimulatedLink>(0.0, one_way_delay_us);

    sender = std::make_unique<DataChannelSend>("bench", nullptr, nullptr,
                                               /*use_reliable=*/true);
    // KCP requires both ends to share one conversation id. Production
    // negotiates the sender's SSRC into both sides; the bench does the same
    // by seeding the receiver with the sender's SSRC.
    receiver = std::make_unique<DataChannelReceive>(
        "bench", sender->GetSsrc(), nullptr, nullptr,
        [this](const char* d, size_t s) {
          if (on_receive) on_receive(d, s);
        },
        /*use_reliable=*/true);

    // Wire sender output into the link toward the receiver.
    SimulatedLink* fwd = a_to_b.get();
    sender->SetSendPacketFunc([fwd](const char* d, size_t s) -> int {
      return fwd->Send(d, s);
    });
    // Wire receiver output (ACKs) back toward the sender.
    SimulatedLink* rev = b_to_a.get();
    receiver->SetSendPacketFunc([rev](const char* d, size_t s) -> int {
      return rev->Send(d, s);
    });

    sender->Initialize(rtp::PAYLOAD_TYPE::DATA, nullptr);
    receiver->Initialize(rtp::PAYLOAD_TYPE::DATA);

    a_to_b->SetDeliverFunc([this](const char* d, size_t s) {
      receiver->OnReceiveRtpPacket(d, s);
    });
    b_to_a->SetDeliverFunc([this](const char* d, size_t s) {
      sender->OnReceiveRtpPacket(d, s);
    });
  }

  ~ChannelPair() {
    sender->Destroy();
    receiver->Destroy();
    a_to_b.reset();
    b_to_a.reset();
  }
};

double Percentile(std::vector<double>& v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  size_t idx = (size_t)((v.size() - 1) * p / 100.0);
  return v[idx];
}

// Measure one-way latency of reliable messages over a zero-delay link.
bool TestReliableLatency0ms() {
  std::printf("[latency] 500 reliable messages over 0ms link\n");
  constexpr int kCount = 500;
  std::mutex mu;
  std::vector<double> latencies_us;
  latencies_us.reserve(kCount);
  std::atomic<int> received{0};

  ChannelPair pair(0.0, 0, [&](const char* data, size_t size) {
    if (size != sizeof(int64_t) + sizeof(uint32_t)) {
      received.fetch_add(1);
      return;
    }
    int64_t sent_us = 0;
    memcpy(&sent_us, data, sizeof(int64_t));
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    double lat = (double)(now_us - sent_us);
    {
      std::lock_guard<std::mutex> lock(mu);
      latencies_us.push_back(lat);
    }
    received.fetch_add(1);
  });

  // Warm up KCP/rtp sender threads.
  std::this_thread::sleep_for(milliseconds(20));

  for (uint32_t i = 0; i < (uint32_t)kCount; ++i) {
    char buf[sizeof(int64_t) + sizeof(uint32_t)];
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    memcpy(buf, &now_us, sizeof(int64_t));
    memcpy(buf + sizeof(int64_t), &i, sizeof(uint32_t));
    pair.sender->SendReliableData(buf, sizeof(buf));
    // ~1000 Hz input rate, like a mouse channel.
    std::this_thread::sleep_for(microseconds(1000));
  }

  // Wait for stragglers.
  for (int i = 0; i < 200 && received.load() < kCount; ++i) {
    std::this_thread::sleep_for(milliseconds(5));
  }

  std::vector<double> snapshot;
  {
    std::lock_guard<std::mutex> lock(mu);
    snapshot = latencies_us;
  }
  double p50 = Percentile(snapshot, 50);
  double p95 = Percentile(snapshot, 95);
  double p99 = Percentile(snapshot, 99);
  double mean = snapshot.empty()
                    ? 0.0
                    : std::accumulate(snapshot.begin(), snapshot.end(), 0.0) /
                          snapshot.size();
  std::printf("  received=%d/%d one-way latency us: mean=%.0f p50=%.0f "
              "p95=%.0f p99=%.0f\n",
              received.load(), kCount, mean, p50, p95, p99);
  CHECK(received.load() == kCount);
  // Pre-upgrade this path took ~7.5 ms at p50 and ~15 ms at p95 because of
  // the 10 ms KCP update poll plus the 5 ms RTP sender poll. The event-driven
  // pipeline must land well under 1 ms even with scheduler noise on a loaded
  // CI machine.
  CHECK(p50 < 1000.0);
  CHECK(p95 < 1000.0);
  return failures == 0;
}

// Measure ping-pong RTT: receiver echoes each message back to the sender's
// channel, sender timestamps the round trip. Uses two independent channel
// pairs sharing the same links is overkill; instead, measure one-way latency
// doubled is not a real RTT. We do a true application-level ping-pong: the
// receiver, upon delivery, sends the same payload back through a second
// channel pair where roles are reversed. Simpler and still faithful: use
// KCP's own ACK timing by measuring send->deliver and the reverse path
// symmetrically. For test simplicity and determinism we implement echo.
bool TestPingPongRtt0ms() {
  std::printf("[latency] ping-pong RTT over 0ms link (echo)\n");
  constexpr int kCount = 200;

  // B side: echo server — what it receives it sends back.
  // A side: measures send->echo-received latency.
  std::atomic<int> echoes_received{0};
  std::mutex mu;
  std::vector<double> rtts_us;
  rtts_us.reserve(kCount);

  // We build two channel pairs. Pair1: A->B. Pair2: B->A (roles swapped).
  // B echoes whatever arrives on pair1 into pair2.
  std::unique_ptr<ChannelPair> pair_ab;
  std::unique_ptr<ChannelPair> pair_ba;

  pair_ba = std::make_unique<ChannelPair>(0.0, 0, [&](const char* data,
                                                      size_t size) {
    // A side receives echo.
    if (size < sizeof(int64_t)) return;
    int64_t sent_us = 0;
    memcpy(&sent_us, data, sizeof(int64_t));
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    {
      std::lock_guard<std::mutex> lock(mu);
      rtts_us.push_back((double)(now_us - sent_us));
    }
    echoes_received.fetch_add(1);
  });

  pair_ab = std::make_unique<ChannelPair>(0.0, 0, [&](const char* data,
                                                      size_t size) {
    // B side: echo back through pair_ba's sender.
    pair_ba->sender->SendReliableData(data, size);
  });

  std::this_thread::sleep_for(milliseconds(20));

  for (uint32_t i = 0; i < (uint32_t)kCount; ++i) {
    char buf[sizeof(int64_t) + sizeof(uint32_t)];
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    memcpy(buf, &now_us, sizeof(int64_t));
    memcpy(buf + sizeof(int64_t), &i, sizeof(uint32_t));
    pair_ab->sender->SendReliableData(buf, sizeof(buf));
    std::this_thread::sleep_for(microseconds(2000));
  }

  for (int i = 0; i < 200 && echoes_received.load() < kCount; ++i) {
    std::this_thread::sleep_for(milliseconds(5));
  }

  std::vector<double> snapshot;
  {
    std::lock_guard<std::mutex> lock(mu);
    snapshot = rtts_us;
  }
  double p50 = Percentile(snapshot, 50);
  double p95 = Percentile(snapshot, 95);
  double mean = snapshot.empty()
                    ? 0.0
                    : std::accumulate(snapshot.begin(), snapshot.end(), 0.0) /
                          snapshot.size();
  std::printf("  echoes=%d/%d RTT us: mean=%.0f p50=%.0f p95=%.0f\n",
              echoes_received.load(), kCount, mean, p50, p95);
  CHECK(echoes_received.load() == kCount);
  // RTT budget is twice the one-way budget.
  CHECK(p50 < 2000.0);
  CHECK(p95 < 2000.0);
  return failures == 0;
}

// Unreliable path latency (SendData — no KCP, straight to RTP sender).
bool TestUnreliableLatency0ms() {
  std::printf("[latency] 500 unreliable messages over 0ms link\n");
  constexpr int kCount = 500;
  std::mutex mu;
  std::vector<double> latencies_us;
  latencies_us.reserve(kCount);
  std::atomic<int> received{0};

  // use_reliable=false on both sides: raw RTP data path.
  SimulatedLink link(0.0, 0);

  auto sender = std::make_unique<DataChannelSend>("bench-u", nullptr, nullptr,
                                                  /*use_reliable=*/false);
  auto receiver = std::make_unique<DataChannelReceive>(
      "bench-u", 54321, nullptr, nullptr,
      [&](const char* data, size_t size) {
        if (size < sizeof(int64_t)) {
          received.fetch_add(1);
          return;
        }
        int64_t sent_us = 0;
        memcpy(&sent_us, data, sizeof(int64_t));
        int64_t now_us = duration_cast<microseconds>(
                             steady_clock::now().time_since_epoch())
                             .count();
        {
          std::lock_guard<std::mutex> lock(mu);
          latencies_us.push_back((double)(now_us - sent_us));
        }
        received.fetch_add(1);
      },
      /*use_reliable=*/false);

  SimulatedLink* lp = &link;
  sender->SetSendPacketFunc(
      [lp](const char* d, size_t s) -> int { return lp->Send(d, s); });
  sender->Initialize(rtp::PAYLOAD_TYPE::DATA, nullptr);
  receiver->Initialize(rtp::PAYLOAD_TYPE::DATA);
  link.SetDeliverFunc([&](const char* d, size_t s) {
    receiver->OnReceiveRtpPacket(d, s);
  });

  std::this_thread::sleep_for(milliseconds(20));

  for (uint32_t i = 0; i < (uint32_t)kCount; ++i) {
    char buf[sizeof(int64_t) + sizeof(uint32_t)];
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    memcpy(buf, &now_us, sizeof(int64_t));
    memcpy(buf + sizeof(int64_t), &i, sizeof(uint32_t));
    sender->SendData(buf, sizeof(buf));
    std::this_thread::sleep_for(microseconds(1000));
  }

  for (int i = 0; i < 200 && received.load() < kCount; ++i) {
    std::this_thread::sleep_for(milliseconds(5));
  }

  std::vector<double> snapshot;
  {
    std::lock_guard<std::mutex> lock(mu);
    snapshot = latencies_us;
  }
  double p50 = Percentile(snapshot, 50);
  double p95 = Percentile(snapshot, 95);
  double mean = snapshot.empty()
                    ? 0.0
                    : std::accumulate(snapshot.begin(), snapshot.end(), 0.0) /
                          snapshot.size();
  std::printf("  received=%d/%d one-way latency us: mean=%.0f p50=%.0f "
              "p95=%.0f\n",
              received.load(), kCount, mean, p50, p95);
  CHECK(received.load() == kCount);
  CHECK(p50 < 1000.0);
  CHECK(p95 < 1000.0);

  sender->Destroy();
  receiver->Destroy();
  return failures == 0;
}

// Loss recovery: 20ms RTT + 2% loss, 500 reliable messages must arrive
// completely and in order.
bool TestReliableLossRecovery() {
  std::printf("[loss] 500 reliable messages, 20ms RTT, 2%% loss\n");
  constexpr int kCount = 500;
  constexpr int64_t kOneWayUs = 10000;  // 20ms RTT
  std::mutex mu;
  std::vector<uint32_t> order;
  order.reserve(kCount);
  std::atomic<int> received{0};

  ChannelPair pair(0.02, kOneWayUs, [&](const char* data, size_t size) {
    if (size != sizeof(int64_t) + sizeof(uint32_t)) {
      received.fetch_add(1);
      return;
    }
    uint32_t seq = 0;
    memcpy(&seq, data + sizeof(int64_t), sizeof(uint32_t));
    {
      std::lock_guard<std::mutex> lock(mu);
      order.push_back(seq);
    }
    received.fetch_add(1);
  });

  std::this_thread::sleep_for(milliseconds(20));

  for (uint32_t i = 0; i < (uint32_t)kCount; ++i) {
    char buf[sizeof(int64_t) + sizeof(uint32_t)];
    int64_t now_us = duration_cast<microseconds>(
                         steady_clock::now().time_since_epoch())
                         .count();
    memcpy(buf, &now_us, sizeof(int64_t));
    memcpy(buf + sizeof(int64_t), &i, sizeof(uint32_t));
    pair.sender->SendReliableData(buf, sizeof(buf));
    // 500 Hz input keeps the KCP window busy but not saturated.
    std::this_thread::sleep_for(microseconds(2000));
  }

  // Loss recovery can take several RTTs; allow generous but bounded time.
  for (int i = 0; i < 600 && received.load() < kCount; ++i) {
    std::this_thread::sleep_for(milliseconds(10));
  }

  std::vector<uint32_t> snapshot;
  {
    std::lock_guard<std::mutex> lock(mu);
    snapshot = order;
  }
  bool ordered = std::is_sorted(snapshot.begin(), snapshot.end());
  bool contiguous = !snapshot.empty();
  for (size_t i = 1; i < snapshot.size(); ++i) {
    if (snapshot[i] != snapshot[i - 1] + 1) {
      contiguous = false;
      break;
    }
  }
  if (!snapshot.empty() && snapshot[0] != 0) contiguous = false;
  std::printf("  received=%d/%d in_order=%s contiguous=%s dropped_wire=%d\n",
              received.load(), kCount, ordered ? "yes" : "no",
              contiguous ? "yes" : "no", pair.a_to_b->dropped());
  CHECK(received.load() == kCount);
  CHECK(ordered);
  CHECK(contiguous);
  return failures == 0;
}

}  // namespace

int main() {
  auto t0 = steady_clock::now();
  TestRingBufferStress();
  TestReliableLatency0ms();
  TestUnreliableLatency0ms();
  TestPingPongRtt0ms();
  TestReliableLossRecovery();
  auto elapsed_ms = duration_cast<milliseconds>(steady_clock::now() - t0).count();

  if (failures == 0) {
    std::printf("ALL TESTS PASSED in %lld ms\n", (long long)elapsed_ms);
    return 0;
  }
  std::printf("%d CHECK(s) FAILED\n", failures);
  return 1;
}
