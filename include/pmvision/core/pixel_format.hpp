// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "pmvision/export.hpp"

namespace pmvision {

/// Raw buffer layouts accepted without conversion by FrameView.
enum class PixelFormat : std::uint8_t {
    Gray8 = 0, ///< Y8 / Grayscale, 1 plane, 1 byte per pixel.
    NV12,      ///< Y plane + interleaved UV plane (4:2:0), U first.
    NV21,      ///< Y plane + interleaved VU plane (4:2:0), V first (Android default).
    I420,      ///< YUV420 planar: Y, U, V (U and V at half resolution).
    YV12,      ///< YUV420 planar: Y, V, U.
    RGB24,     ///< Packed 8-bit R,G,B.
    BGR24,     ///< Packed 8-bit B,G,R.
    Count_
};

inline constexpr std::size_t kMaxPlanes = 3;

/// Compile-time description of a pixel format.
struct PixelFormatTraits {
    std::uint8_t planeCount = 0;
    std::uint8_t bytesPerPixel = 0;    ///< Of plane 0 (packed formats: per pixel).
    bool         hasLumaPlane = false; ///< Plane 0 is directly usable as Gray8 (zero-copy).
    bool         chromaSubsampled = false; ///< 4:2:0 — chroma planes at ceil(w/2) x ceil(h/2).
    bool         interleavedChroma = false;///< NV12/NV21 — plane 1 holds 2 bytes per chroma sample.
};

[[nodiscard]] constexpr PixelFormatTraits traitsOf(PixelFormat f) noexcept {
    switch (f) {
        case PixelFormat::Gray8: return {1, 1, true, false, false};
        case PixelFormat::NV12:
        case PixelFormat::NV21:  return {2, 1, true, true, true};
        case PixelFormat::I420:
        case PixelFormat::YV12:  return {3, 1, true, true, false};
        case PixelFormat::RGB24:
        case PixelFormat::BGR24: return {1, 3, false, false, false};
        case PixelFormat::Count_: break;
    }
    return {};
}

/// Width/height of `plane` for an image of the given luma dimensions.
struct PlaneGeometry {
    std::int32_t width = 0;        ///< In samples (pixels) of that plane.
    std::int32_t height = 0;
    std::int32_t minRowBytes = 0;  ///< Minimal stride for a tightly packed row.
};

[[nodiscard]] constexpr PlaneGeometry planeGeometry(PixelFormat f, std::size_t plane,
                                                    std::int32_t width, std::int32_t height) noexcept {
    const PixelFormatTraits t = traitsOf(f);
    if (plane >= t.planeCount || width <= 0 || height <= 0) {
        return {};
    }
    if (plane == 0) {
        return {width, height, width * static_cast<std::int32_t>(t.bytesPerPixel)};
    }
    const std::int32_t cw = (width + 1) / 2;
    const std::int32_t ch = (height + 1) / 2;
    return {cw, ch, t.interleavedChroma ? cw * 2 : cw};
}

/// Minimum number of bytes for a tightly packed, single-allocation frame.
[[nodiscard]] constexpr std::size_t packedFrameSize(PixelFormat f, std::int32_t width, std::int32_t height) noexcept {
    std::size_t total = 0;
    const PixelFormatTraits t = traitsOf(f);
    for (std::size_t p = 0; p < t.planeCount; ++p) {
        const PlaneGeometry g = planeGeometry(f, p, width, height);
        total += static_cast<std::size_t>(g.minRowBytes) * static_cast<std::size_t>(g.height);
    }
    return total;
}

[[nodiscard]] PMVISION_API std::string_view toString(PixelFormat f) noexcept;

} // namespace pmvision
