// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/parallel.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

#if defined(__x86_64__) || defined(__i386__) || defined(_M_X64) || defined(_M_IX86)
#include <immintrin.h>
#define PMVISION_CPU_RELAX() _mm_pause()
#elif (defined(__aarch64__) || defined(__arm__)) && (defined(__GNUC__) || defined(__clang__))
#define PMVISION_CPU_RELAX() __asm__ __volatile__("yield" ::: "memory")
#else
#define PMVISION_CPU_RELAX() ((void)0)
#endif

namespace pmvision {

IParallelExecutor::~IParallelExecutor() = default;
SerialExecutor::~SerialExecutor() = default;

namespace {

constexpr std::uint64_t kIndexBits = 32;
constexpr std::uint64_t kIndexMask = (std::uint64_t{1} << kIndexBits) - 1U;

/// Polls before sleeping. A frame issues tens of fork-join jobs a few
/// hundred microseconds apart, and waking a sleeping thread costs a futex
/// round trip (measured 20-50 us in a VM), so workers and the caller poll
/// for up to kSpinNs first. The bound is in time, not iterations, because a
/// pause instruction costs 10 cycles on some x86 cores and 140 on others;
/// a longer spin was measured to slow the submitting thread when workers
/// share physical cores with it (SMT siblings).
constexpr std::int64_t kSpinNs = 20'000;

template <typename Pred>
[[nodiscard]] bool spinUntil(Pred ready) noexcept {
    const auto start = std::chrono::steady_clock::now();
    for (;;) {
        for (int i = 0; i < 32; ++i) {
            if (ready()) {
                return true;
            }
            PMVISION_CPU_RELAX();
        }
        if (std::chrono::steady_clock::now() - start > std::chrono::nanoseconds(kSpinNs)) {
            return false;
        }
    }
}

[[nodiscard]] constexpr std::uint64_t generationOf(std::uint64_t ticket) noexcept { return ticket >> kIndexBits; }
[[nodiscard]] constexpr std::uint64_t indexOf(std::uint64_t ticket) noexcept { return ticket & kIndexMask; }

void pinCurrentThread(std::int32_t core) noexcept {
    if (core < 0) {
        return;
    }
#if defined(_WIN32)
    if (core < 64) {
        (void)SetThreadAffinityMask(GetCurrentThread(), DWORD_PTR{1} << static_cast<unsigned>(core));
    }
#elif defined(__linux__)
    if (core < CPU_SETSIZE) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(static_cast<unsigned>(core), &set);
        (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
#endif
}

} // namespace

struct ThreadPoolExecutor::State {
    /// (generation << 32) | next task index. Generation 0 = no job yet.
    alignas(64) std::atomic<std::uint64_t> ticket{0};
    alignas(64) std::atomic<std::size_t> done{0};
    // Job description (relaxed atomics: read only after a successful ticket
    // claim of the same generation, see claim()).
    alignas(64) std::atomic<std::size_t> count{0};
    std::atomic<void*> object{nullptr};
    std::atomic<void (*)(void*, std::size_t) noexcept> call{nullptr};
    std::atomic<bool> stop{false};
    // Sleeping (after the spin) uses a mutex + condition variables: every
    // state change is an atomic store followed by an empty critical section
    // and a notify, so a waiter that checked its predicate under the mutex
    // cannot miss it. The mutex is never held while tasks run.
    std::mutex sleepMutex;
    std::condition_variable wakeWorkers;
    std::condition_variable jobDone;
    std::vector<std::thread> workers;

    void signal(std::condition_variable& cv, bool all) noexcept {
        { const std::lock_guard<std::mutex> lock(sleepMutex); }
        if (all) {
            cv.notify_all();
        } else {
            cv.notify_one();
        }
    }
    std::size_t threads = 1;

    /// Claims the next index of generation `gen`; false when the job is
    /// exhausted or a different generation is current.
    bool claim(std::uint64_t gen, std::size_t& index) noexcept {
        std::uint64_t t = ticket.load(std::memory_order_acquire);
        for (;;) {
            // Acquire pairs with the release store of `count` in forEach():
            // a worker that sees a new count also sees the closed ticket, so
            // its CAS on a stale ticket value fails.
            if (generationOf(t) != gen || indexOf(t) >= count.load(std::memory_order_acquire)) {
                return false;
            }
            if (ticket.compare_exchange_weak(t, t + 1, std::memory_order_acq_rel, std::memory_order_acquire)) {
                index = static_cast<std::size_t>(indexOf(t));
                return true;
            }
        }
    }

    void runTasks(std::uint64_t gen) noexcept {
        std::size_t index = 0;
        while (claim(gen, index)) {
            // The claim succeeded for `gen`, which cannot end before this task
            // completes, so object/call still describe this generation.
            call.load(std::memory_order_relaxed)(object.load(std::memory_order_relaxed), index);
            const std::size_t finished = done.fetch_add(1, std::memory_order_acq_rel) + 1U;
            if (finished == count.load(std::memory_order_relaxed)) {
                signal(jobDone, false);
            }
        }
    }

    void workerLoop(std::int32_t core) noexcept {
        pinCurrentThread(core);
        std::uint64_t seen = 0;
        for (;;) {
            // `stop` is part of the predicate: the destructor may set it
            // after this thread read `seen`, and must still wake it.
            auto ready = [&]() noexcept {
                return stop.load(std::memory_order_acquire) || ticket.load(std::memory_order_acquire) != seen;
            };
            if (!spinUntil(ready)) {
                std::unique_lock<std::mutex> lock(sleepMutex);
                wakeWorkers.wait(lock, ready);
            }
            if (stop.load(std::memory_order_acquire)) {
                return;
            }
            const std::uint64_t t = ticket.load(std::memory_order_acquire);
            runTasks(generationOf(t));
            seen = ticket.load(std::memory_order_acquire);
        }
    }
};

ThreadPoolExecutor::ThreadPoolExecutor(std::size_t threads, std::span<const std::int32_t> cores)
    : state_(std::make_unique<State>()) {
    state_->threads = std::max<std::size_t>(1, threads);
    state_->workers.reserve(state_->threads - 1);
    for (std::size_t i = 0; i + 1 < state_->threads; ++i) {
        const std::int32_t core = cores.empty() ? -1 : cores[i % cores.size()];
        State* s = state_.get();
        state_->workers.emplace_back([s, core] { s->workerLoop(core); });
    }
}

ThreadPoolExecutor::~ThreadPoolExecutor() {
    state_->stop.store(true, std::memory_order_release);
    state_->signal(state_->wakeWorkers, true);
    for (std::thread& t : state_->workers) {
        t.join();
    }
}

std::size_t ThreadPoolExecutor::concurrency() const noexcept { return state_->threads; }

void ThreadPoolExecutor::forEach(std::size_t count, TaskRef task) noexcept {
    if (count == 0) {
        return;
    }
    State& s = *state_;
    if (s.workers.empty() || count == 1 || count >= kIndexMask) {
        for (std::size_t i = 0; i < count; ++i) {
            task(i);
        }
        return;
    }
    // 1. Close the ticket: the new generation with an exhausted index. A
    //    worker still holding the previous ticket value (its job exhausted)
    //    could otherwise compare it with the *new* count and claim a
    //    phantom index before the new generation is published.
    const std::uint64_t gen = generationOf(s.ticket.load(std::memory_order_relaxed)) + 1U;
    s.ticket.store((gen << kIndexBits) | kIndexMask, std::memory_order_relaxed);
    // 2. Describe the job (count with release: see claim()).
    s.count.store(count, std::memory_order_release);
    s.object.store(&task, std::memory_order_relaxed);
    s.call.store([](void* object, std::size_t index) noexcept { (*static_cast<TaskRef*>(object))(index); },
                 std::memory_order_relaxed);
    s.done.store(0, std::memory_order_relaxed);
    // 3. Open it.
    s.ticket.store(gen << kIndexBits, std::memory_order_release);
    s.signal(s.wakeWorkers, true);

    s.runTasks(gen);
    // Wait for tasks still running on workers.
    auto finished = [&]() noexcept { return s.done.load(std::memory_order_acquire) == count; };
    if (!spinUntil(finished)) {
        std::unique_lock<std::mutex> lock(s.sleepMutex);
        s.jobDone.wait(lock, finished);
    }
}

} // namespace pmvision
