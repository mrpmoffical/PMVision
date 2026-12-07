// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

#include "pmvision/core/types.hpp"

namespace pmvision {

/// Non-owning strided 2D view. `stride` is expressed in elements of T.
/// Used for intermediate images living in arena memory (gray, binary,
/// integral) and for zero-copy luma planes of camera frames.
template <typename T>
class ImageView {
public:
    using element_type = T;

    constexpr ImageView() noexcept = default;
    constexpr ImageView(T* data, std::int32_t width, std::int32_t height, std::int32_t stride) noexcept
        : data_(data), width_(width), height_(height), stride_(stride) {}

    /// Implicit conversion ImageView<T> -> ImageView<const T>.
    template <typename U>
        requires(std::is_const_v<T> && std::is_same_v<std::remove_const_t<T>, U>)
    constexpr ImageView(const ImageView<U>& o) noexcept // NOLINT(google-explicit-constructor)
        : data_(o.data()), width_(o.width()), height_(o.height()), stride_(o.stride()) {}

    [[nodiscard]] constexpr T* data() const noexcept { return data_; }
    [[nodiscard]] constexpr std::int32_t width() const noexcept { return width_; }
    [[nodiscard]] constexpr std::int32_t height() const noexcept { return height_; }
    [[nodiscard]] constexpr std::int32_t stride() const noexcept { return stride_; }
    [[nodiscard]] constexpr Size2i size() const noexcept { return {width_, height_}; }
    [[nodiscard]] constexpr Rect bounds() const noexcept { return {0, 0, width_, height_}; }
    [[nodiscard]] constexpr bool empty() const noexcept {
        return data_ == nullptr || width_ <= 0 || height_ <= 0;
    }

    /// Row `y` as a contiguous span of `width()` elements. Precondition: 0 <= y < height().
    [[nodiscard]] constexpr std::span<T> row(std::int32_t y) const noexcept {
        return {data_ + static_cast<std::ptrdiff_t>(y) * stride_, static_cast<std::size_t>(width_)};
    }
    [[nodiscard]] constexpr T& at(std::int32_t x, std::int32_t y) const noexcept {
        return data_[static_cast<std::ptrdiff_t>(y) * stride_ + x];
    }

    /// Sub-view clipped to the image bounds. Shares memory.
    [[nodiscard]] constexpr ImageView subView(const Rect& r) const noexcept {
        const Rect c = r.intersect(bounds());
        if (c.empty()) {
            return {};
        }
        return {data_ + static_cast<std::ptrdiff_t>(c.y) * stride_ + c.x, c.width, c.height, stride_};
    }

private:
    T* data_ = nullptr;
    std::int32_t width_ = 0;
    std::int32_t height_ = 0;
    std::int32_t stride_ = 0;
};

using GrayView        = ImageView<const std::uint8_t>; ///< 8-bit luma, read-only.
using MutableGrayView = ImageView<std::uint8_t>;
using BinaryView      = ImageView<const std::uint8_t>; ///< 0 = light, 1 = dark module.
using MutableBinaryView = ImageView<std::uint8_t>;
using IntegralView    = ImageView<const std::uint32_t>; ///< (w+1) x (h+1) summed-area table.
using MutableIntegralView = ImageView<std::uint32_t>;

} // namespace pmvision
