// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Internal helpers shared by the finder and alignment detectors.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/types.hpp"

namespace pmvision::detail {

[[nodiscard]] inline bool inside(const ImageView<const std::uint8_t>& img, std::int32_t x, std::int32_t y) noexcept {
    return x >= 0 && y >= 0 && x < img.width() && y < img.height();
}

/// Number of consecutive pixels equal to `value`, starting at (x, y)
/// inclusive and stepping by (dx, dy); stops at the border or at maxRun.
[[nodiscard]] inline std::int32_t runFrom(BinaryView b, std::int32_t x, std::int32_t y, std::int32_t dx,
                                          std::int32_t dy, std::uint8_t value, std::int32_t maxRun) noexcept {
    std::int32_t n = 0;
    while (n < maxRun && inside(b, x, y) && b.at(x, y) == value) {
        ++n;
        x += dx;
        y += dy;
    }
    return n;
}

/// Five-run cross-check through a dark centre pixel along (dx, dy).
struct CrossCheck5 {
    bool ok = false;
    std::array<std::int32_t, 5> runs{};
    float centerOffset = 0.0F; ///< Pattern centre relative to (cx, cy), in steps.
    std::int32_t total = 0;
};

[[nodiscard]] inline CrossCheck5 crossCheck5(BinaryView b, std::int32_t cx, std::int32_t cy, std::int32_t dx,
                                             std::int32_t dy, std::int32_t maxRun) noexcept {
    CrossCheck5 r;
    if (!inside(b, cx, cy) || b.at(cx, cy) != 1U) {
        return r;
    }
    // Backwards (excluding centre) then forwards (excluding centre).
    const std::int32_t d0b = runFrom(b, cx - dx, cy - dy, -dx, -dy, 1, maxRun);
    std::int32_t x = cx - dx * (d0b + 1);
    std::int32_t y = cy - dy * (d0b + 1);
    const std::int32_t l1b = runFrom(b, x, y, -dx, -dy, 0, maxRun);
    x -= dx * l1b;
    y -= dy * l1b;
    const std::int32_t d2b = runFrom(b, x, y, -dx, -dy, 1, maxRun);

    const std::int32_t d0f = runFrom(b, cx + dx, cy + dy, dx, dy, 1, maxRun);
    x = cx + dx * (d0f + 1);
    y = cy + dy * (d0f + 1);
    const std::int32_t l1f = runFrom(b, x, y, dx, dy, 0, maxRun);
    x += dx * l1f;
    y += dy * l1f;
    const std::int32_t d2f = runFrom(b, x, y, dx, dy, 1, maxRun);

    if (l1b == 0 || d2b == 0 || l1f == 0 || d2f == 0) {
        return r;
    }
    r.runs = {d2b, l1b, d0b + 1 + d0f, l1f, d2f};
    r.total = d2b + l1b + d0b + 1 + d0f + l1f + d2f;
    const std::int32_t start = -(d0b + l1b + d2b);
    const std::int32_t end = d0f + l1f + d2f;
    r.centerOffset = 0.5F * static_cast<float>(start + end);
    r.ok = true;
    return r;
}

/// 1:1:3:1:1 test. Returns false if any run deviates more than `tol`
/// (relative) from its expected length; `error` receives the mean deviation.
[[nodiscard]] inline bool finderRatioOk(const std::array<std::int32_t, 5>& runs, float tol, float& module,
                                        float& error) noexcept {
    std::int32_t total = 0;
    for (const std::int32_t v : runs) {
        total += v;
    }
    if (total < 7) {
        return false;
    }
    module = static_cast<float>(total) / 7.0F;
    constexpr std::array<float, 5> expected{1.0F, 1.0F, 3.0F, 1.0F, 1.0F};
    float sum = 0.0F;
    for (std::size_t i = 0; i < 5; ++i) {
        const float e = expected[i] * module;
        const float dev = std::abs(static_cast<float>(runs[i]) - e) / e;
        if (dev > tol) {
            return false;
        }
        sum += dev;
    }
    error = sum / 5.0F;
    return true;
}

/// Mean gray of the 3x3 neighbourhood (clamped to the image).
[[nodiscard]] inline float mean3x3(GrayView g, std::int32_t cx, std::int32_t cy) noexcept {
    float s = 0.0F;
    std::int32_t n = 0;
    for (std::int32_t y = cy - 1; y <= cy + 1; ++y) {
        for (std::int32_t x = cx - 1; x <= cx + 1; ++x) {
            if (inside(g, x, y)) {
                s += static_cast<float>(g.at(x, y));
                ++n;
            }
        }
    }
    return n > 0 ? s / static_cast<float>(n) : 0.0F;
}

/// Sub-pixel positions of up to `rings` crossings of level `threshold` on
/// both sides of (cx, cy) along (dx, dy), in steps from the centre pixel
/// (positive distances). Returns the number of crossings found on *both*
/// sides (0..rings); inner crossings are the most reliable.
template <std::size_t MaxRings>
[[nodiscard]] std::int32_t ringCrossingCount(GrayView g, std::int32_t cx, std::int32_t cy, std::int32_t dx,
                                             std::int32_t dy, float threshold, std::int32_t rings,
                                             std::int32_t maxSteps, std::array<float, MaxRings>& negative,
                                             std::array<float, MaxRings>& positive) noexcept {
    if (rings <= 0 || static_cast<std::size_t>(rings) > MaxRings || !inside(g, cx, cy)) {
        return 0;
    }
    std::int32_t common = rings;
    for (std::int32_t side = 0; side < 2; ++side) {
        const std::int32_t sx = side == 0 ? -dx : dx;
        const std::int32_t sy = side == 0 ? -dy : dy;
        std::array<float, MaxRings>& out = side == 0 ? negative : positive;
        float prev = static_cast<float>(g.at(cx, cy));
        bool prevBelow = prev < threshold;
        std::int32_t found = 0;
        for (std::int32_t k = 1; k <= maxSteps && found < rings; ++k) {
            const std::int32_t x = cx + sx * k;
            const std::int32_t y = cy + sy * k;
            if (!inside(g, x, y)) {
                break;
            }
            const auto v = static_cast<float>(g.at(x, y));
            const bool below = v < threshold;
            if (below != prevBelow) {
                const float denom = v - prev;
                const float frac = denom != 0.0F ? (threshold - prev) / denom : 0.5F;
                out[static_cast<std::size_t>(found++)] = static_cast<float>(k - 1) + std::clamp(frac, 0.0F, 1.0F);
            }
            prev = v;
            prevBelow = below;
        }
        common = std::min(common, found);
    }
    return common;
}

/// All-or-nothing form of ringCrossingCount.
template <std::size_t MaxRings>
[[nodiscard]] bool ringCrossings(GrayView g, std::int32_t cx, std::int32_t cy, std::int32_t dx, std::int32_t dy,
                                 float threshold, std::int32_t rings, std::int32_t maxSteps,
                                 std::array<float, MaxRings>& negative, std::array<float, MaxRings>& positive) noexcept {
    return ringCrossingCount<MaxRings>(g, cx, cy, dx, dy, threshold, rings, maxSteps, negative, positive) == rings;
}

} // namespace pmvision::detail
