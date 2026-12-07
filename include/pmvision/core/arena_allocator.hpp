// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <span>
#include <type_traits>

#include "pmvision/core/image_view.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Cache line size used for every alignment decision in the library.
/// (std::hardware_destructive_interference_size is not reliably available
/// and triggers ABI warnings on GCC, so a fixed 64 is used.)
inline constexpr std::size_t kCacheLineSize = 64;

/// Monotonic (bump-pointer) arena over one 64-byte-aligned block.
///
/// * The block is allocated exactly once, in the constructor (cold path).
/// * allocate() is O(1), noexcept, and never touches the heap. When the arena
///   is exhausted it returns nullptr / an empty span and records the failure;
///   callers report ErrorCode::OutOfMemory.
/// * reset() rewinds the arena in O(1); the pipeline calls it once per frame.
/// * Marker / rewind() enable nested scratch scopes (see ScopedArenaRewind).
/// * Objects placed in the arena must be trivially destructible: the arena
///   never runs destructors.
///
/// Not thread-safe: each pipeline stage/thread owns its own arena.
class PMVISION_API ArenaAllocator {
public:
    using Marker = std::size_t;

    /// Allocates `capacityBytes` (rounded up to a cache line). Throws
    /// std::bad_alloc on failure: this happens only at configuration time.
    explicit ArenaAllocator(std::size_t capacityBytes);
    ~ArenaAllocator();

    ArenaAllocator(const ArenaAllocator&) = delete;
    ArenaAllocator& operator=(const ArenaAllocator&) = delete;
    ArenaAllocator(ArenaAllocator&& other) noexcept;
    ArenaAllocator& operator=(ArenaAllocator&& other) noexcept;

    /// Raw allocation. `alignment` must be a power of two (<= 4096).
    [[nodiscard]] void* allocateBytes(std::size_t bytes, std::size_t alignment = kCacheLineSize) noexcept;

    /// Typed, uninitialised array allocation. Restricted to implicit-lifetime
    /// types (trivially copyable + trivially destructible): the backing block
    /// comes from ::operator new, which implicitly creates such objects.
    template <typename T>
    [[nodiscard]] std::span<T> allocate(std::size_t count, std::size_t alignment = alignof(T)) noexcept {
        static_assert(std::is_trivially_destructible_v<T>, "arena never runs destructors");
        static_assert(std::is_trivially_copyable_v<T>, "uninitialised arena memory requires implicit-lifetime types");
        const std::size_t align = alignment < alignof(T) ? alignof(T) : alignment;
        if (count > maxCount<T>()) {
            recordFailure();
            return {};
        }
        void* p = allocateBytes(count * sizeof(T), align);
        if (p == nullptr) {
            return {};
        }
        return {static_cast<T*>(p), count};
    }

    /// Typed allocation with every element value-initialised (T{}), for
    /// types with default member initialisers.
    template <typename T>
    [[nodiscard]] std::span<T> allocateConstructed(std::size_t count, std::size_t alignment = alignof(T)) noexcept {
        static_assert(std::is_trivially_destructible_v<T>, "arena never runs destructors");
        static_assert(std::is_nothrow_default_constructible_v<T>, "construction must not throw");
        const std::size_t align = alignment < alignof(T) ? alignof(T) : alignment;
        if (count > maxCount<T>()) {
            recordFailure();
            return {};
        }
        void* p = allocateBytes(count * sizeof(T), align);
        if (p == nullptr) {
            return {};
        }
        T* first = static_cast<T*>(p);
        for (std::size_t i = 0; i < count; ++i) {
            ::new (static_cast<void*>(first + i)) T{};
        }
        return {first, count};
    }

    /// 2D image whose rows start on cache-line boundaries (SIMD friendly).
    /// Stride is rounded up so that each row is a multiple of 64 bytes.
    template <typename T>
    [[nodiscard]] ImageView<T> allocateImage(std::int32_t width, std::int32_t height) noexcept {
        if (width <= 0 || height <= 0) {
            return {};
        }
        constexpr std::size_t perLine = kCacheLineSize / sizeof(T) > 0 ? kCacheLineSize / sizeof(T) : 1;
        const std::size_t w = static_cast<std::size_t>(width);
        const std::size_t stride = (w + perLine - 1) / perLine * perLine;
        std::span<T> s = allocate<T>(stride * static_cast<std::size_t>(height), kCacheLineSize);
        if (s.empty()) {
            return {};
        }
        return ImageView<T>{s.data(), width, height, static_cast<std::int32_t>(stride)};
    }

    [[nodiscard]] Marker mark() const noexcept { return offset_; }
    /// Rewinds to a previous marker. Markers newer than the current offset are ignored.
    void rewind(Marker m) noexcept;
    /// Releases everything allocated since construction / last reset.
    void reset() noexcept;

    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }
    [[nodiscard]] std::size_t used() const noexcept { return offset_; }
    [[nodiscard]] std::size_t remaining() const noexcept { return capacity_ - offset_; }
    /// Largest `used()` ever observed: sizes the arena in production configs.
    [[nodiscard]] std::size_t highWaterMark() const noexcept { return highWater_; }
    /// Number of allocations that failed due to exhaustion since construction.
    [[nodiscard]] std::uint64_t failedAllocations() const noexcept { return failures_; }

    /// True if `p` lies inside this arena's block.
    [[nodiscard]] bool owns(const void* p) const noexcept;

private:
    template <typename T>
    static constexpr std::size_t maxCount() noexcept {
        return static_cast<std::size_t>(-1) / sizeof(T);
    }
    void recordFailure() noexcept { ++failures_; }
    void release() noexcept;

    std::byte* base_ = nullptr;
    std::size_t capacity_ = 0;
    std::size_t offset_ = 0;
    std::size_t highWater_ = 0;
    std::uint64_t failures_ = 0;
};

/// RAII scratch scope: everything allocated inside is released on exit.
class ScopedArenaRewind {
public:
    explicit ScopedArenaRewind(ArenaAllocator& arena) noexcept : arena_(arena), marker_(arena.mark()) {}
    ~ScopedArenaRewind() { arena_.rewind(marker_); }
    ScopedArenaRewind(const ScopedArenaRewind&) = delete;
    ScopedArenaRewind& operator=(const ScopedArenaRewind&) = delete;
    ScopedArenaRewind(ScopedArenaRewind&&) = delete;
    ScopedArenaRewind& operator=(ScopedArenaRewind&&) = delete;

private:
    ArenaAllocator& arena_;
    ArenaAllocator::Marker marker_;
};

/// Fixed pool of equally sized, cache-line aligned slabs, carved from a single
/// allocation made at construction. Slabs are addressed by index so that they
/// can travel through lock-free queues as plain integers. Acquire/release
/// ownership is managed by the caller (e.g. via an MpmcRingBuffer of free
/// indices), which keeps this type free of synchronisation.
class PMVISION_API SlabPool {
public:
    /// Throws std::bad_alloc on failure (configuration time only).
    SlabPool(std::size_t slabBytes, std::size_t slabCount);
    ~SlabPool();

    SlabPool(const SlabPool&) = delete;
    SlabPool& operator=(const SlabPool&) = delete;
    SlabPool(SlabPool&& other) noexcept;
    SlabPool& operator=(SlabPool&& other) noexcept;

    [[nodiscard]] std::size_t slabCount() const noexcept { return count_; }
    /// Usable bytes per slab (rounded up to a cache line).
    [[nodiscard]] std::size_t slabBytes() const noexcept { return slabBytes_; }
    /// Precondition: index < slabCount(). Out-of-range returns an empty span.
    [[nodiscard]] std::span<std::byte> slab(std::size_t index) const noexcept;

private:
    void release() noexcept;

    std::byte* base_ = nullptr;
    std::size_t slabBytes_ = 0;
    std::size_t count_ = 0;
};

} // namespace pmvision
