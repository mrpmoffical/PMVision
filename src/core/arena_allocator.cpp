// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/arena_allocator.hpp"

#include <bit>
#include <cstdint>
#include <new>
#include <utility>

namespace pmvision {

namespace {

constexpr std::size_t kMaxAlignment = 4096;
constexpr std::align_val_t kBlockAlignment{kCacheLineSize};

[[nodiscard]] std::size_t roundToCacheLine(std::size_t n) {
    if (n > static_cast<std::size_t>(-1) - (kCacheLineSize - 1)) {
        throw std::bad_alloc();
    }
    return (n + kCacheLineSize - 1) & ~(kCacheLineSize - 1);
}

[[nodiscard]] std::byte* allocateBlock(std::size_t bytes) {
    if (bytes == 0) {
        return nullptr;
    }
    return static_cast<std::byte*>(::operator new(bytes, kBlockAlignment));
}

void freeBlock(std::byte* p) noexcept {
    if (p != nullptr) {
        ::operator delete(p, kBlockAlignment);
    }
}

} // namespace

// ---------------------------------------------------------------------------
// ArenaAllocator
// ---------------------------------------------------------------------------

ArenaAllocator::ArenaAllocator(std::size_t capacityBytes)
    : base_(allocateBlock(roundToCacheLine(capacityBytes))), capacity_(roundToCacheLine(capacityBytes)) {}

ArenaAllocator::~ArenaAllocator() { release(); }

ArenaAllocator::ArenaAllocator(ArenaAllocator&& other) noexcept
    : base_(std::exchange(other.base_, nullptr)),
      capacity_(std::exchange(other.capacity_, 0)),
      offset_(std::exchange(other.offset_, 0)),
      highWater_(std::exchange(other.highWater_, 0)),
      failures_(std::exchange(other.failures_, 0)) {}

ArenaAllocator& ArenaAllocator::operator=(ArenaAllocator&& other) noexcept {
    if (this != &other) {
        release();
        base_ = std::exchange(other.base_, nullptr);
        capacity_ = std::exchange(other.capacity_, 0);
        offset_ = std::exchange(other.offset_, 0);
        highWater_ = std::exchange(other.highWater_, 0);
        failures_ = std::exchange(other.failures_, 0);
    }
    return *this;
}

void ArenaAllocator::release() noexcept {
    freeBlock(base_);
    base_ = nullptr;
    capacity_ = 0;
    offset_ = 0;
}

void* ArenaAllocator::allocateBytes(std::size_t bytes, std::size_t alignment) noexcept {
    if (bytes == 0) {
        return nullptr;
    }
    if (alignment == 0 || !std::has_single_bit(alignment) || alignment > kMaxAlignment || base_ == nullptr) {
        recordFailure();
        return nullptr;
    }
    const auto address = reinterpret_cast<std::uintptr_t>(base_ + offset_); // NOLINT
    const std::size_t padding = (alignment - (address & (alignment - 1))) & (alignment - 1);
    const std::size_t available = capacity_ - offset_;
    if (padding > available || bytes > available - padding) {
        recordFailure();
        return nullptr;
    }
    std::byte* p = base_ + offset_ + padding;
    offset_ += padding + bytes;
    if (offset_ > highWater_) {
        highWater_ = offset_;
    }
    return p;
}

void ArenaAllocator::rewind(Marker m) noexcept {
    if (m <= offset_) {
        offset_ = m;
    }
}

void ArenaAllocator::reset() noexcept { offset_ = 0; }

bool ArenaAllocator::owns(const void* p) const noexcept {
    if (base_ == nullptr || p == nullptr) {
        return false;
    }
    const auto a = reinterpret_cast<std::uintptr_t>(p);     // NOLINT
    const auto b = reinterpret_cast<std::uintptr_t>(base_); // NOLINT
    return a >= b && a < b + capacity_;
}

// ---------------------------------------------------------------------------
// SlabPool
// ---------------------------------------------------------------------------

SlabPool::SlabPool(std::size_t slabBytes, std::size_t slabCount)
    : slabBytes_(roundToCacheLine(slabBytes)), count_(slabCount) {
    if (slabBytes_ != 0 && count_ > static_cast<std::size_t>(-1) / slabBytes_) {
        throw std::bad_alloc();
    }
    base_ = allocateBlock(slabBytes_ * count_);
    if (base_ == nullptr) {
        slabBytes_ = 0;
        count_ = 0;
    }
}

SlabPool::~SlabPool() { release(); }

SlabPool::SlabPool(SlabPool&& other) noexcept
    : base_(std::exchange(other.base_, nullptr)),
      slabBytes_(std::exchange(other.slabBytes_, 0)),
      count_(std::exchange(other.count_, 0)) {}

SlabPool& SlabPool::operator=(SlabPool&& other) noexcept {
    if (this != &other) {
        release();
        base_ = std::exchange(other.base_, nullptr);
        slabBytes_ = std::exchange(other.slabBytes_, 0);
        count_ = std::exchange(other.count_, 0);
    }
    return *this;
}

void SlabPool::release() noexcept {
    freeBlock(base_);
    base_ = nullptr;
    slabBytes_ = 0;
    count_ = 0;
}

std::span<std::byte> SlabPool::slab(std::size_t index) const noexcept {
    if (index >= count_ || base_ == nullptr) {
        return {};
    }
    return {base_ + index * slabBytes_, slabBytes_};
}

} // namespace pmvision
