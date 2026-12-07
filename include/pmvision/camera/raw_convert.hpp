// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

/// Sensor-format to Gray8 converters used by camera adapters whose native
/// formats carry no zero-copy luma plane (packed YUV 4:2:2, 10/12/16-bit
/// monochrome, raw Bayer). Portable, allocation-free, one pass per frame.

#include <cstdint>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Colour filter array layout: the colours of the top-left 2x2 cell in
/// reading order (RGGB = R at (0,0), G at (1,0) and (0,1), B at (1,1)).
enum class BayerPattern : std::uint8_t { RGGB, BGGR, GRBG, GBRG };

/// Description of a raw input plane.
struct RawPlane {
    const std::uint8_t* data = nullptr;
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::int32_t strideBytes = 0;
};

/// Packed 4:2:2 (YUYV / UYVY / YVYU / VYUY): luma bytes at `lumaOffset`
/// (0 for YUYV/YVYU, 1 for UYVY/VYUY) of every 2-byte pixel.
[[nodiscard]] PMVISION_API Status packedLumaToGray(const RawPlane& src, std::int32_t lumaOffset,
                                                   MutableGrayView dst) noexcept;

/// 16-bit little-endian samples (Y10 / Y12 / Y16 and unpacked raw formats):
/// dst = clamp(sample >> shift, 0, 255). shift = significant bits - 8
/// (Y10: 2, Y12: 4, Y16: 8). MSB-aligned containers use shift = 8.
[[nodiscard]] PMVISION_API Status unpack16ToGray(const RawPlane& src, std::int32_t shift, MutableGrayView dst) noexcept;

/// Full-resolution luma proxy from a Bayer mosaic: the green channel, which
/// samples half of the pixels and carries most of the luminance.
///   * Green sites: the sample itself.
///   * Red/blue sites: green interpolated along the direction (horizontal or
///     vertical) with the smaller green difference, so the bars of a code are
///     not averaged across their edges, minus a quarter of the second
///     difference of the site's own colour along that direction (restores
///     the edge position that a plain green mean would blur). The direction
///     test uses both the green difference and that second difference.
/// Border pixels use the replicated mosaic. `bytesPerSample` is 1 (8-bit) or
/// 2 (16-bit little-endian, reduced with `shift` as in unpack16ToGray).
[[nodiscard]] PMVISION_API Status bayerToGray(const RawPlane& src, BayerPattern pattern, std::int32_t bytesPerSample,
                                              std::int32_t shift, MutableGrayView dst) noexcept;

} // namespace pmvision
