// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 1 benchmarks: core primitives on the hot path. Phase 6 extends this
// suite with end-to-end latency / FPS on synthetic motion sequences.

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

#include "bench_harness.hpp"
#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/ring_buffer.hpp"
#include "pmvision/core/simd.hpp"
#include "pmvision/geometry/homography.hpp"

using namespace pmvision;

namespace {

void benchArena() {
    ArenaAllocator arena(std::size_t{64} << 20U);
    bench::run("arena: 1080p gray image + reset", 2000, 64, 10, [&] {
        const MutableGrayView img = arena.allocateImage<std::uint8_t>(1920, 1080);
        bench::doNotOptimize(img);
        arena.reset();
    });
}

void benchSpscPingPong() {
    SpscRingBuffer<std::uint64_t, 1024> q;
    bench::run("spsc: push+pop same thread", 2000, 1024, 10, [&] {
        static std::uint64_t v = 0;
        (void)q.tryPush(std::uint64_t{v});
        (void)q.tryPop(v);
        bench::doNotOptimize(v);
    });
}

void benchSpscThroughput() {
    constexpr std::uint64_t kCount = 5'000'000;
    SpscRingBuffer<std::uint64_t, 4096> q;
    const auto t0 = std::chrono::steady_clock::now();
    std::thread consumer([&] {
        std::uint64_t got = 0;
        std::uint64_t v = 0;
        while (got < kCount) {
            if (q.tryPop(v)) {
                ++got;
            }
        }
        bench::doNotOptimize(v);
    });
    for (std::uint64_t i = 0; i < kCount;) {
        if (q.tryPush(std::uint64_t{i})) {
            ++i;
        }
    }
    consumer.join();
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%-40s %14.0f msgs/s (2 threads)\n", "spsc: cross-thread throughput", static_cast<double>(kCount) / s);
}

void benchLatestValue() {
    LatestValue<FrameView> lv;
    FrameView stale;
    bench::run("latest-value: publish+acquire FrameView", 2000, 1024, 10, [&] {
        lv.writeSlot() = FrameView{};
        lv.publish(stale);
        const FrameView* f = lv.tryAcquire();
        bench::doNotOptimize(f);
    });
}

void benchHomography() {
    const Point2f src[4] = {{0, 0}, {25, 0}, {25, 25}, {0, 25}};
    const Point2f dst[4] = {{102.5F, 80.0F}, {340.0F, 95.0F}, {330.0F, 320.0F}, {90.0F, 300.0F}};
    bench::run("homography: 4-point DLT solve", 2000, 256, 10, [&] {
        const auto h = Homography::fromCorrespondences(src, dst);
        bench::doNotOptimize(h);
    });
}

} // namespace

int main() {
    std::printf("pmvision core benchmarks  (SIMD level: %.*s)\n\n",
                static_cast<int>(simd::toString(simd::activeLevel()).size()), simd::toString(simd::activeLevel()).data());
    benchArena();
    benchSpscPingPong();
    benchSpscThroughput();
    benchLatestValue();
    benchHomography();
    return 0;
}
