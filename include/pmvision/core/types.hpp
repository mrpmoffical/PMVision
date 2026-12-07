// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace pmvision {

/// Monotonic timestamp in nanoseconds (sensor clock or steady_clock).
using TimestampNs = std::int64_t;
/// Duration in nanoseconds.
using DurationNs = std::int64_t;

struct Point2f {
    float x = 0.0F;
    float y = 0.0F;

    friend constexpr Point2f operator+(Point2f a, Point2f b) noexcept { return {a.x + b.x, a.y + b.y}; }
    friend constexpr Point2f operator-(Point2f a, Point2f b) noexcept { return {a.x - b.x, a.y - b.y}; }
    friend constexpr Point2f operator*(Point2f a, float s) noexcept { return {a.x * s, a.y * s}; }
    friend constexpr Point2f operator*(float s, Point2f a) noexcept { return {a.x * s, a.y * s}; }
    friend constexpr bool operator==(Point2f, Point2f) noexcept = default;

    [[nodiscard]] constexpr float dot(Point2f o) const noexcept { return x * o.x + y * o.y; }
    [[nodiscard]] constexpr float cross(Point2f o) const noexcept { return x * o.y - y * o.x; }
    [[nodiscard]] constexpr float squaredNorm() const noexcept { return x * x + y * y; }
    [[nodiscard]] float norm() const noexcept { return std::sqrt(squaredNorm()); }
};

[[nodiscard]] inline float distance(Point2f a, Point2f b) noexcept { return (a - b).norm(); }

struct Point2i {
    std::int32_t x = 0;
    std::int32_t y = 0;
    friend constexpr bool operator==(Point2i, Point2i) noexcept = default;
};

struct Size2i {
    std::int32_t width = 0;
    std::int32_t height = 0;
    [[nodiscard]] constexpr bool empty() const noexcept { return width <= 0 || height <= 0; }
    friend constexpr bool operator==(Size2i, Size2i) noexcept = default;
};

/// Integer axis-aligned rectangle, half-open: [x, x+width) x [y, y+height).
struct Rect {
    std::int32_t x = 0;
    std::int32_t y = 0;
    std::int32_t width = 0;
    std::int32_t height = 0;

    [[nodiscard]] constexpr bool empty() const noexcept { return width <= 0 || height <= 0; }
    [[nodiscard]] constexpr std::int32_t right() const noexcept { return x + width; }
    [[nodiscard]] constexpr std::int32_t bottom() const noexcept { return y + height; }
    [[nodiscard]] constexpr std::int64_t area() const noexcept {
        return empty() ? 0 : static_cast<std::int64_t>(width) * static_cast<std::int64_t>(height);
    }
    [[nodiscard]] constexpr bool contains(Point2i p) const noexcept {
        return p.x >= x && p.y >= y && p.x < right() && p.y < bottom();
    }
    [[nodiscard]] constexpr Rect intersect(const Rect& o) const noexcept {
        const std::int32_t l = std::max(x, o.x);
        const std::int32_t t = std::max(y, o.y);
        const std::int32_t r = std::min(right(), o.right());
        const std::int32_t b = std::min(bottom(), o.bottom());
        if (r <= l || b <= t) {
            return Rect{};
        }
        return Rect{l, t, r - l, b - t};
    }
    /// Grow by `margin` on every side, then clip to `bounds`.
    [[nodiscard]] constexpr Rect inflated(std::int32_t margin, const Rect& bounds) const noexcept {
        return Rect{x - margin, y - margin, width + 2 * margin, height + 2 * margin}.intersect(bounds);
    }
    friend constexpr bool operator==(const Rect&, const Rect&) noexcept = default;
};

/// Oriented quadrilateral in image coordinates (QR corner order:
/// top-left, top-right, bottom-right, bottom-left in code space).
struct Quad {
    Point2f corners[4]{};
};

} // namespace pmvision
