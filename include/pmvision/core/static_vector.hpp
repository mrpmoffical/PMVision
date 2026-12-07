// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <type_traits>
#include <utility>

namespace pmvision {

/// Fixed-capacity vector with inline storage. Never touches the heap, so it is
/// safe on the zero-allocation hot path. Overflow is reported, not undefined.
template <typename T, std::size_t Capacity>
class StaticVector {
    static_assert(Capacity > 0, "StaticVector capacity must be positive");
    static_assert(std::is_nothrow_default_constructible_v<T>, "T must be nothrow default constructible");
    static_assert(std::is_nothrow_move_assignable_v<T>, "T must be nothrow move assignable");

public:
    using value_type      = T;
    using size_type       = std::size_t;
    using iterator        = T*;
    using const_iterator  = const T*;

    constexpr StaticVector() noexcept = default;

    [[nodiscard]] static constexpr size_type capacity() noexcept { return Capacity; }
    [[nodiscard]] constexpr size_type size() const noexcept { return size_; }
    [[nodiscard]] constexpr bool empty() const noexcept { return size_ == 0; }
    [[nodiscard]] constexpr bool full() const noexcept { return size_ == Capacity; }

    /// Returns false (and leaves the vector unchanged) when full.
    constexpr bool pushBack(const T& v) noexcept(std::is_nothrow_copy_assignable_v<T>) {
        if (size_ == Capacity) {
            return false;
        }
        data_[size_++] = v;
        return true;
    }
    constexpr bool pushBack(T&& v) noexcept {
        if (size_ == Capacity) {
            return false;
        }
        data_[size_++] = std::move(v);
        return true;
    }
    constexpr void popBack() noexcept {
        if (size_ > 0) {
            --size_;
        }
    }
    constexpr void clear() noexcept { size_ = 0; }

    /// Shrinks to `n` (no-op when n >= size()).
    constexpr void truncate(size_type n) noexcept {
        if (n < size_) {
            size_ = n;
        }
    }
    /// Swap-with-last removal, O(1), does not preserve order.
    constexpr void eraseUnordered(size_type index) noexcept {
        if (index < size_) {
            data_[index] = std::move(data_[size_ - 1]);
            --size_;
        }
    }

    [[nodiscard]] constexpr T& operator[](size_type i) noexcept { return data_[i]; }
    [[nodiscard]] constexpr const T& operator[](size_type i) const noexcept { return data_[i]; }
    [[nodiscard]] constexpr T& back() noexcept { return data_[size_ - 1]; }
    [[nodiscard]] constexpr const T& back() const noexcept { return data_[size_ - 1]; }

    [[nodiscard]] constexpr iterator begin() noexcept { return data_.data(); }
    [[nodiscard]] constexpr iterator end() noexcept { return data_.data() + size_; }
    [[nodiscard]] constexpr const_iterator begin() const noexcept { return data_.data(); }
    [[nodiscard]] constexpr const_iterator end() const noexcept { return data_.data() + size_; }

    [[nodiscard]] constexpr std::span<T> span() noexcept { return {data_.data(), size_}; }
    [[nodiscard]] constexpr std::span<const T> span() const noexcept { return {data_.data(), size_}; }

    /// Full backing storage, for interfaces that write into a caller span and
    /// return a count; follow with `resize(count)`.
    [[nodiscard]] constexpr std::span<T, Capacity> storage() noexcept { return std::span<T, Capacity>{data_}; }
    constexpr void resize(size_type n) noexcept { size_ = n < Capacity ? n : Capacity; }

private:
    std::array<T, Capacity> data_{};
    size_type size_ = 0;
};

} // namespace pmvision
