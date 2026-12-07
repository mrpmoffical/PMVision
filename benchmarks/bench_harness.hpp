// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Minimal zero-dependency micro-benchmark harness: warm-up, fixed iteration
// count, per-iteration latency samples, percentile report in microseconds.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <string_view>
#include <vector>

namespace pmvision::bench {

/// Prevents the optimiser from discarding a computed value.
template <typename T>
inline void doNotOptimize(const T& value) noexcept {
#if defined(__GNUC__) || defined(__clang__)
    asm volatile("" : : "g"(&value) : "memory");
#else
    static_cast<void>(*static_cast<const volatile char*>(static_cast<const volatile void*>(&value)));
#endif
}

struct Report {
    double meanUs = 0.0;
    double p50Us = 0.0;
    double p99Us = 0.0;
    double maxUs = 0.0;
    double opsPerSec = 0.0;
};

/// Runs `batch` operations per timed sample, `samples` samples after `warmup`.
template <typename Fn>
Report run(std::string_view name, std::size_t samples, std::size_t batch, std::size_t warmup, Fn&& fn) {
    using Clock = std::chrono::steady_clock;
    for (std::size_t i = 0; i < warmup * batch; ++i) {
        fn();
    }
    std::vector<double> us(samples); // allocated before timing
    for (std::size_t s = 0; s < samples; ++s) {
        const auto t0 = Clock::now();
        for (std::size_t i = 0; i < batch; ++i) {
            fn();
        }
        const auto t1 = Clock::now();
        us[s] = std::chrono::duration<double, std::micro>(t1 - t0).count() / static_cast<double>(batch);
    }
    std::sort(us.begin(), us.end());
    Report r;
    double sum = 0.0;
    for (double v : us) {
        sum += v;
    }
    r.meanUs = sum / static_cast<double>(samples);
    r.p50Us = us[samples / 2];
    r.p99Us = us[std::min(samples - 1, samples * 99 / 100)];
    r.maxUs = us.back();
    r.opsPerSec = r.meanUs > 0.0 ? 1.0e6 / r.meanUs : 0.0;
    std::printf("%-40.*s mean %10.4f us  p50 %10.4f us  p99 %10.4f us  max %10.4f us  %14.0f ops/s\n",
                static_cast<int>(name.size()), name.data(), r.meanUs, r.p50Us, r.p99Us, r.maxUs, r.opsPerSec);
    return r;
}

} // namespace pmvision::bench
