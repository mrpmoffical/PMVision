// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

#include "pmvision/core/arena_allocator.hpp" // kCacheLineSize

namespace pmvision {

/// Element requirements for every lock-free queue in the library. Slots are
/// pre-constructed once; push/pop only move-assign, so no allocation ever
/// happens after construction.
template <typename T>
concept RingElement = std::is_nothrow_default_constructible_v<T> &&
                      std::is_nothrow_move_assignable_v<T> &&
                      std::is_nothrow_destructible_v<T>;

/// What a producer does when the queue is full.
enum class OverflowPolicy : std::uint8_t {
    RejectNewest, ///< push fails; caller decides (back-pressure).
    DropOldest    ///< oldest element is discarded ("latest-frame-wins").
};

// ---------------------------------------------------------------------------
// SPSC
// ---------------------------------------------------------------------------

/// Bounded wait-free single-producer / single-consumer ring buffer.
///
/// * Capacity must be a power of two; all Capacity slots are usable.
/// * Indices are free-running 64-bit counters (no ABA, no wrap in practice).
/// * Producer and consumer indices live on separate cache lines, and each
///   side keeps a private cached copy of the other's index, so the shared
///   line is touched only when the cached view says full/empty.
/// * Memory ordering: the slot write happens-before the release store of
///   `tail_`, which the consumer reads with acquire (and symmetrically for
///   `head_`).
///
/// SPSC cannot implement DropOldest safely (only the consumer may advance
/// head). Use MpmcRingBuffer or LatestValue for latest-frame-wins.
template <RingElement T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 2 && std::has_single_bit(Capacity), "Capacity must be a power of two >= 2");

public:
    SpscRingBuffer() noexcept = default;
    SpscRingBuffer(const SpscRingBuffer&) = delete;
    SpscRingBuffer& operator=(const SpscRingBuffer&) = delete;
    SpscRingBuffer(SpscRingBuffer&&) = delete;
    SpscRingBuffer& operator=(SpscRingBuffer&&) = delete;
    ~SpscRingBuffer() = default;

    [[nodiscard]] static constexpr std::size_t capacity() noexcept { return Capacity; }

    /// Producer thread only.
    [[nodiscard]] bool tryPush(T&& value) noexcept {
        const std::uint64_t tail = producer_.tail.load(std::memory_order_relaxed);
        if (tail - producer_.cachedHead >= Capacity) {
            producer_.cachedHead = consumer_.head.load(std::memory_order_acquire);
            if (tail - producer_.cachedHead >= Capacity) {
                return false;
            }
        }
        slots_[tail & kMask].value = std::move(value);
        producer_.tail.store(tail + 1, std::memory_order_release);
        return true;
    }

    [[nodiscard]] bool tryPush(const T& value) noexcept(std::is_nothrow_copy_constructible_v<T>) {
        T copy = value;
        return tryPush(std::move(copy));
    }

    /// Consumer thread only.
    [[nodiscard]] bool tryPop(T& out) noexcept {
        const std::uint64_t head = consumer_.head.load(std::memory_order_relaxed);
        if (head == consumer_.cachedTail) {
            consumer_.cachedTail = producer_.tail.load(std::memory_order_acquire);
            if (head == consumer_.cachedTail) {
                return false;
            }
        }
        out = std::move(slots_[head & kMask].value);
        consumer_.head.store(head + 1, std::memory_order_release);
        return true;
    }

    /// Approximate (exact when called from either endpoint while the other is idle).
    [[nodiscard]] std::size_t sizeApprox() const noexcept {
        const std::uint64_t tail = producer_.tail.load(std::memory_order_acquire);
        const std::uint64_t head = consumer_.head.load(std::memory_order_acquire);
        return tail >= head ? static_cast<std::size_t>(tail - head) : 0U;
    }
    [[nodiscard]] bool emptyApprox() const noexcept { return sizeApprox() == 0; }

private:
    static constexpr std::uint64_t kMask = Capacity - 1;

    struct alignas(kCacheLineSize) Slot {
        T value{};
    };
    struct alignas(kCacheLineSize) ProducerSide {
        std::atomic<std::uint64_t> tail{0};
        std::uint64_t cachedHead = 0;
    };
    struct alignas(kCacheLineSize) ConsumerSide {
        std::atomic<std::uint64_t> head{0};
        std::uint64_t cachedTail = 0;
    };

    ProducerSide producer_{};
    ConsumerSide consumer_{};
    std::array<Slot, Capacity> slots_{};
};

// ---------------------------------------------------------------------------
// MPMC
// ---------------------------------------------------------------------------

/// Bounded lock-free multi-producer / multi-consumer queue (per-slot sequence
/// numbers, D. Vyukov's scheme). Supports OverflowPolicy::DropOldest: a full
/// producer pops and discards the oldest element, then retries.
template <RingElement T, std::size_t Capacity>
class MpmcRingBuffer {
    static_assert(Capacity >= 2 && std::has_single_bit(Capacity), "Capacity must be a power of two >= 2");

public:
    MpmcRingBuffer() noexcept {
        for (std::size_t i = 0; i < Capacity; ++i) {
            slots_[i].sequence.store(i, std::memory_order_relaxed);
        }
    }
    MpmcRingBuffer(const MpmcRingBuffer&) = delete;
    MpmcRingBuffer& operator=(const MpmcRingBuffer&) = delete;
    MpmcRingBuffer(MpmcRingBuffer&&) = delete;
    MpmcRingBuffer& operator=(MpmcRingBuffer&&) = delete;
    ~MpmcRingBuffer() = default;

    [[nodiscard]] static constexpr std::size_t capacity() noexcept { return Capacity; }

    [[nodiscard]] bool tryPush(T&& value) noexcept {
        std::size_t pos = enqueuePos_.load(std::memory_order_relaxed);
        for (;;) {
            Slot& slot = slots_[pos & kMask];
            const std::size_t seq = slot.sequence.load(std::memory_order_acquire);
            const auto diff = static_cast<std::ptrdiff_t>(seq) - static_cast<std::ptrdiff_t>(pos);
            if (diff == 0) {
                if (enqueuePos_.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
                    slot.value = std::move(value);
                    slot.sequence.store(pos + 1, std::memory_order_release);
                    return true;
                }
            } else if (diff < 0) {
                return false; // full
            } else {
                pos = enqueuePos_.load(std::memory_order_relaxed);
            }
        }
    }

    [[nodiscard]] bool tryPush(const T& value) noexcept(std::is_nothrow_copy_constructible_v<T>) {
        T copy = value;
        return tryPush(std::move(copy));
    }

    [[nodiscard]] bool tryPop(T& out) noexcept {
        std::size_t pos = dequeuePos_.load(std::memory_order_relaxed);
        for (;;) {
            Slot& slot = slots_[pos & kMask];
            const std::size_t seq = slot.sequence.load(std::memory_order_acquire);
            const auto diff = static_cast<std::ptrdiff_t>(seq) - static_cast<std::ptrdiff_t>(pos + 1);
            if (diff == 0) {
                if (dequeuePos_.compare_exchange_weak(pos, pos + 1, std::memory_order_relaxed)) {
                    out = std::move(slot.value);
                    slot.sequence.store(pos + Capacity, std::memory_order_release);
                    return true;
                }
            } else if (diff < 0) {
                return false; // empty
            } else {
                pos = dequeuePos_.load(std::memory_order_relaxed);
            }
        }
    }

    /// Push honouring `policy`. With DropOldest, the discarded element is
    /// moved into `evicted` (so the caller can e.g. release its camera
    /// buffer) and `*didEvict` is set. Returns false only for RejectNewest
    /// on a full queue, or if `maxAttempts` evict/retry rounds were exhausted
    /// under extreme contention.
    [[nodiscard]] bool push(T&& value, OverflowPolicy policy, T& evicted, bool& didEvict,
                            std::uint32_t maxAttempts = 64) noexcept {
        didEvict = false;
        for (std::uint32_t attempt = 0; attempt < maxAttempts; ++attempt) {
            if (tryPush(std::move(value))) {
                return true;
            }
            if (policy == OverflowPolicy::RejectNewest) {
                return false;
            }
            if (tryPop(evicted)) {
                didEvict = true;
                dropped_.fetch_add(1, std::memory_order_relaxed);
                // An evicted element must be handed back before evicting another.
                if (tryPush(std::move(value))) {
                    return true;
                }
                return false;
            }
        }
        return false;
    }

    [[nodiscard]] std::size_t sizeApprox() const noexcept {
        const std::size_t enq = enqueuePos_.load(std::memory_order_acquire);
        const std::size_t deq = dequeuePos_.load(std::memory_order_acquire);
        return enq >= deq ? enq - deq : 0U;
    }
    /// Number of elements discarded by DropOldest since construction.
    [[nodiscard]] std::uint64_t droppedCount() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    static constexpr std::size_t kMask = Capacity - 1;

    struct alignas(kCacheLineSize) Slot {
        std::atomic<std::size_t> sequence{0};
        T value{};
    };

    alignas(kCacheLineSize) std::atomic<std::size_t> enqueuePos_{0};
    alignas(kCacheLineSize) std::atomic<std::size_t> dequeuePos_{0};
    alignas(kCacheLineSize) std::atomic<std::uint64_t> dropped_{0};
    std::array<Slot, Capacity> slots_{};
};

// ---------------------------------------------------------------------------
// Latest-value (triple buffer)
// ---------------------------------------------------------------------------

/// Wait-free single-producer / single-consumer "latest value wins" channel.
///
/// Three slots: the writer fills its private back slot and publishes it by
/// atomically swapping it with the shared middle slot; the reader takes the
/// middle slot only when a fresh value exists. A value published but not yet
/// consumed is overwritten by the next publish: this is the zero-latency
/// drop-oldest policy between capture and detection. Neither side ever blocks.
template <RingElement T>
class LatestValue {
public:
    LatestValue() noexcept = default;
    LatestValue(const LatestValue&) = delete;
    LatestValue& operator=(const LatestValue&) = delete;
    LatestValue(LatestValue&&) = delete;
    LatestValue& operator=(LatestValue&&) = delete;
    ~LatestValue() = default;

    /// Writer: slot to fill before publish(). Stable until publish().
    [[nodiscard]] T& writeSlot() noexcept { return slots_[back_].value; }

    /// Writer: publish the write slot. Returns true if this overwrote a value
    /// the reader never saw; `overwritten` then receives that stale value so
    /// the caller can release resources tied to it (e.g. a camera buffer).
    bool publish(T& overwritten) noexcept {
        const std::uint8_t prev = state_.exchange(static_cast<std::uint8_t>(back_ | kFreshBit),
                                                  std::memory_order_acq_rel);
        back_ = static_cast<std::uint8_t>(prev & kIndexMask);
        if ((prev & kFreshBit) != 0U) {
            overwritten = std::move(slots_[back_].value);
            overwrittenCount_.fetch_add(1, std::memory_order_relaxed);
            return true;
        }
        return false;
    }

    /// Reader: if a fresh value exists, makes it current and returns it;
    /// otherwise returns nullptr. The pointer stays valid until the next
    /// successful tryAcquire().
    [[nodiscard]] T* tryAcquire() noexcept {
        if ((state_.load(std::memory_order_relaxed) & kFreshBit) == 0U) {
            return nullptr;
        }
        const std::uint8_t prev = state_.exchange(front_, std::memory_order_acq_rel);
        front_ = static_cast<std::uint8_t>(prev & kIndexMask);
        return &slots_[front_].value;
    }

    [[nodiscard]] bool hasFresh() const noexcept {
        return (state_.load(std::memory_order_acquire) & kFreshBit) != 0U;
    }
    [[nodiscard]] std::uint64_t overwrittenCount() const noexcept {
        return overwrittenCount_.load(std::memory_order_relaxed);
    }

private:
    static constexpr std::uint8_t kIndexMask = 0x3U;
    static constexpr std::uint8_t kFreshBit = 0x4U;

    struct alignas(kCacheLineSize) Slot {
        T value{};
    };

    std::array<Slot, 3> slots_{};
    alignas(kCacheLineSize) std::atomic<std::uint8_t> state_{1}; // middle = slot 1, not fresh
    alignas(kCacheLineSize) std::uint8_t back_ = 0;              // writer-owned
    alignas(kCacheLineSize) std::uint8_t front_ = 2;             // reader-owned
    alignas(kCacheLineSize) std::atomic<std::uint64_t> overwrittenCount_{0};
};

} // namespace pmvision
