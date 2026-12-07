// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <type_traits>
#include <utility>

#include "pmvision/export.hpp"

namespace pmvision {

/// Non-owning, non-allocating reference to a callable `void(std::size_t) noexcept`
/// (the referenced object must outlive the call).
class TaskRef {
public:
    template <typename F,
              typename = std::enable_if_t<!std::is_same_v<std::remove_cv_t<std::remove_reference_t<F>>, TaskRef>>>
    TaskRef(F& f) noexcept // NOLINT(google-explicit-constructor)
        : object_(static_cast<void*>(std::addressof(f))), call_(&invoke<F>) {}

    void operator()(std::size_t index) const noexcept { call_(object_, index); }

private:
    template <typename F>
    static void invoke(void* object, std::size_t index) noexcept {
        (*static_cast<F*>(object))(index);
    }

    void* object_;
    void (*call_)(void*, std::size_t) noexcept;
};

/// Fork-join executor for data-parallel kernels (Strategy, injected into
/// the preprocessing components).
///
/// forEach(count, task) runs task(0) ... task(count - 1), possibly
/// concurrently, and returns when all have finished. The calling thread
/// takes part. Tasks must be independent and must not call forEach on the
/// same executor. One thread submits at a time (each pipeline stage owns its
/// executor). No allocation.
class PMVISION_API IParallelExecutor {
public:
    virtual ~IParallelExecutor();
    IParallelExecutor(const IParallelExecutor&) = delete;
    IParallelExecutor& operator=(const IParallelExecutor&) = delete;
    IParallelExecutor(IParallelExecutor&&) = delete;
    IParallelExecutor& operator=(IParallelExecutor&&) = delete;

    /// Threads that execute tasks, including the caller (>= 1).
    [[nodiscard]] virtual std::size_t concurrency() const noexcept = 0;
    virtual void forEach(std::size_t count, TaskRef task) noexcept = 0;

protected:
    IParallelExecutor() = default;
};

/// Runs every task on the calling thread.
class PMVISION_API SerialExecutor final : public IParallelExecutor {
public:
    SerialExecutor() noexcept = default;
    ~SerialExecutor() override;
    [[nodiscard]] std::size_t concurrency() const noexcept override { return 1; }
    void forEach(std::size_t count, TaskRef task) noexcept override {
        for (std::size_t i = 0; i < count; ++i) {
            task(i);
        }
    }
};

/// Persistent worker threads. Tasks are claimed with a compare-exchange on a
/// (generation, index) ticket, so a late worker can never run a task of a
/// newer job; the ticket is closed before a new job is described and opened
/// after. Waiting (workers for a job, the caller for completion) spins for a
/// few microseconds, then sleeps on a condition variable; the mutex guards
/// only the sleep, never task execution.
class PMVISION_API ThreadPoolExecutor final : public IParallelExecutor {
public:
    /// `threads` = total concurrency including the caller (>= 1; 1 = serial).
    /// `cores` optionally pins worker i to cores[i % size] (Linux / Windows).
    explicit ThreadPoolExecutor(std::size_t threads, std::span<const std::int32_t> cores = {});
    ~ThreadPoolExecutor() override;

    [[nodiscard]] std::size_t concurrency() const noexcept override;
    void forEach(std::size_t count, TaskRef task) noexcept override;

    struct State;

private:
    std::unique_ptr<State> state_;
};

/// Smallest amount of per-pixel work worth handing to another thread. Waking
/// a worker costs microseconds to tens of microseconds; a band of 128K
/// pixels (about 50-150 us of kernel time) amortises that. Smaller images
/// (predicted ROIs, coarse pyramid levels) run on the calling thread, which
/// was measured to be faster than splitting them.
inline constexpr std::int32_t kParallelGrainPixels = 1 << 17;

/// Rows of `rowPixels` pixels that make up one parallel grain (>= 1).
[[nodiscard]] constexpr std::int32_t grainRows(std::int32_t rowPixels) noexcept {
    return rowPixels <= 0 ? kParallelGrainPixels
                          : std::max<std::int32_t>(1, (kParallelGrainPixels + rowPixels - 1) / rowPixels);
}

/// Splits [0, total) into contiguous ranges of at least `minChunk` items,
/// about two per thread (load balance), and runs body(begin, end) on each.
/// A null executor runs serially.
template <typename Body>
void parallelRanges(IParallelExecutor* executor, std::int32_t total, std::int32_t minChunk, Body&& body) noexcept {
    if (total <= 0) {
        return;
    }
    const std::int32_t threads =
        executor == nullptr ? 1 : static_cast<std::int32_t>(std::min<std::size_t>(executor->concurrency(), 64));
    const std::int32_t maxChunks = std::max(1, total / std::max(1, minChunk));
    const std::int32_t chunks = std::min(threads == 1 ? 1 : threads * 2, maxChunks);
    if (chunks <= 1) {
        body(0, total);
        return;
    }
    auto task = [&](std::size_t i) noexcept {
        const auto k = static_cast<std::int64_t>(i);
        const auto begin = static_cast<std::int32_t>(k * total / chunks);
        const auto end = static_cast<std::int32_t>((k + 1) * total / chunks);
        body(begin, end);
    };
    executor->forEach(static_cast<std::size_t>(chunks), TaskRef{task});
}

} // namespace pmvision
