// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/ring_buffer.hpp"

#include "test_framework.hpp"

using namespace pmvision;

static_assert(RingElement<FrameView>, "FrameView must travel through lock-free queues");

QRV_TEST(SpscRingBuffer, FifoAndFull) {
    SpscRingBuffer<int, 4> q;
    for (int i = 0; i < 4; ++i) {
        QRV_CHECK(q.tryPush(i));
    }
    QRV_CHECK(!q.tryPush(99));
    QRV_CHECK_EQ(q.sizeApprox(), 4U);
    int v = -1;
    for (int i = 0; i < 4; ++i) {
        QRV_CHECK(q.tryPop(v));
        QRV_CHECK_EQ(v, i);
    }
    QRV_CHECK(!q.tryPop(v));
}

QRV_TEST(SpscRingBuffer, ConcurrentOrdering) {
    constexpr std::uint64_t kCount = 200000;
    SpscRingBuffer<std::uint64_t, 1024> q;
    std::atomic<bool> ordered{true};
    std::thread consumer([&] {
        std::uint64_t expected = 0;
        std::uint64_t v = 0;
        while (expected < kCount) {
            if (q.tryPop(v)) {
                if (v != expected) {
                    ordered.store(false);
                }
                ++expected;
            }
        }
    });
    for (std::uint64_t i = 0; i < kCount;) {
        if (q.tryPush(std::uint64_t{i})) {
            ++i;
        }
    }
    consumer.join();
    QRV_CHECK(ordered.load());
}

QRV_TEST(MpmcRingBuffer, DropOldestEvictsHead) {
    MpmcRingBuffer<int, 4> q;
    int evicted = -1;
    bool didEvict = false;
    for (int i = 0; i < 4; ++i) {
        QRV_CHECK(q.push(int{i}, OverflowPolicy::DropOldest, evicted, didEvict));
        QRV_CHECK(!didEvict);
    }
    QRV_CHECK(q.push(4, OverflowPolicy::DropOldest, evicted, didEvict));
    QRV_CHECK(didEvict);
    QRV_CHECK_EQ(evicted, 0);
    QRV_CHECK_EQ(q.droppedCount(), 1U);
    QRV_CHECK(!q.push(5, OverflowPolicy::RejectNewest, evicted, didEvict));
    int v = -1;
    QRV_CHECK(q.tryPop(v));
    QRV_CHECK_EQ(v, 1);
}

QRV_TEST(MpmcRingBuffer, ConcurrentConservation) {
    constexpr int kProducers = 3;
    constexpr int kConsumers = 3;
    constexpr std::uint64_t kPerProducer = 50000;
    MpmcRingBuffer<std::uint64_t, 256> q;
    std::atomic<std::uint64_t> consumedSum{0};
    std::atomic<std::uint64_t> consumedCount{0};
    std::atomic<bool> done{false};

    std::vector<std::thread> threads;
    for (int c = 0; c < kConsumers; ++c) {
        threads.emplace_back([&] {
            std::uint64_t v = 0;
            for (;;) {
                if (q.tryPop(v)) {
                    consumedSum.fetch_add(v, std::memory_order_relaxed);
                    consumedCount.fetch_add(1, std::memory_order_relaxed);
                } else if (done.load(std::memory_order_acquire) && q.sizeApprox() == 0) {
                    break;
                }
            }
        });
    }
    std::vector<std::thread> producers;
    for (int p = 0; p < kProducers; ++p) {
        producers.emplace_back([&, p] {
            for (std::uint64_t i = 1; i <= kPerProducer;) {
                if (q.tryPush(std::uint64_t{i + static_cast<std::uint64_t>(p) * kPerProducer})) {
                    ++i;
                }
            }
        });
    }
    for (auto& t : producers) {
        t.join();
    }
    done.store(true, std::memory_order_release);
    for (auto& t : threads) {
        t.join();
    }
    const std::uint64_t n = kPerProducer * kProducers;
    QRV_CHECK_EQ(consumedCount.load(), n);
    QRV_CHECK_EQ(consumedSum.load(), n * (n + 1) / 2);
}

QRV_TEST(LatestValue, ReaderSeesNewestAndOverwritesAreReported) {
    LatestValue<int> lv;
    QRV_CHECK(lv.tryAcquire() == nullptr);
    int stale = -1;
    lv.writeSlot() = 1;
    QRV_CHECK(!lv.publish(stale));
    lv.writeSlot() = 2;
    QRV_CHECK(lv.publish(stale)); // 1 was never read
    QRV_CHECK_EQ(stale, 1);
    const int* v = lv.tryAcquire();
    QRV_REQUIRE(v != nullptr);
    QRV_CHECK_EQ(*v, 2);
    QRV_CHECK(lv.tryAcquire() == nullptr);
    QRV_CHECK_EQ(lv.overwrittenCount(), 1U);
}

QRV_TEST(LatestValue, ConcurrentMonotonic) {
    constexpr std::uint64_t kCount = 200000;
    LatestValue<std::uint64_t> lv;
    std::atomic<bool> monotonic{true};
    std::atomic<bool> finished{false};
    std::thread reader([&] {
        std::uint64_t last = 0;
        for (;;) {
            const bool fin = finished.load(std::memory_order_acquire);
            if (const std::uint64_t* v = lv.tryAcquire()) {
                if (*v <= last) {
                    monotonic.store(false);
                }
                last = *v;
                if (last == kCount) {
                    break;
                }
            } else if (fin) {
                break;
            }
        }
    });
    std::uint64_t stale = 0;
    std::uint64_t overwrites = 0;
    for (std::uint64_t i = 1; i <= kCount; ++i) {
        lv.writeSlot() = i;
        if (lv.publish(stale)) {
            ++overwrites;
        }
    }
    finished.store(true, std::memory_order_release);
    reader.join();
    QRV_CHECK(monotonic.load());
    QRV_CHECK_EQ(lv.overwrittenCount(), overwrites);
}
