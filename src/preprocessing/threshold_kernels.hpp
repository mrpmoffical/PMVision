// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Internal (not installed): Bradley-Roth row kernels shared by the scalar,
// AVX2 and NEON paths. Every path evaluates the same float expressions in
// the same order, so their outputs are bit-identical (tested).

#include <array>
#include <cstdint>
#include <cstring>

namespace pmvision::detail {

/// A run of pixels [xBegin, xEnd) of one output row in which the window
/// clipping regime and the tile range offset are constant:
///   lo(x) = loFixed ? 0     : x - radius      (window left edge, integral column)
///   hi(x) = hiFixed ? width : x + radius + 1  (window right edge, exclusive)
struct BradleySegment {
    const std::uint8_t* src = nullptr;     ///< Source row.
    const std::uint32_t* top = nullptr;    ///< Integral row y1 (window top).
    const std::uint32_t* bottom = nullptr; ///< Integral row y2 (window bottom + 1).
    std::uint8_t* dst = nullptr;           ///< Output row.
    std::int32_t xBegin = 0;
    std::int32_t xEnd = 0;
    std::int32_t radius = 0;
    std::int32_t width = 0;
    bool loFixed = false;
    bool hiFixed = false;
    float rows = 0.0F;         ///< Window height (clipped).
    float scale = 0.0F;        ///< 1 - bias.
    float halfContrast = 0.0F; ///< minContrast / 2 (grey levels).
    const float* rangeOffset = nullptr; ///< Per column: max(minContrast, rangeFraction * local range); +inf disables.
};

/// The decision rule, written once (o = rangeOffset[x]):
///   d = S - p*n
///   dark <=> (p*n < S*(1-bias)  ||  d > o*n)  &&  d >= (minContrast/2)*n
/// The first term is classic Bradley-Roth; the second lowers the offset in
/// low-range tiles so faint labels separate (mean - p > rangeFraction*range).
[[nodiscard]] inline bool bradleyDark(std::uint8_t p, std::uint32_t sum, float area, float offset,
                                      const BradleySegment& s) noexcept {
    const float fs = static_cast<float>(sum);
    const float pa = static_cast<float>(p) * area;
    const float d = fs - pa;
    return ((pa < fs * s.scale) || (d > offset * area)) && (d >= s.halfContrast * area);
}

inline void bradleySegmentScalar(const BradleySegment& s) noexcept {
    for (std::int32_t x = s.xBegin; x < s.xEnd; ++x) {
        // Clamped per pixel (equal to the fixed edges whenever a flag is set),
        // so the scalar path is also correct for windows wider than the image.
        const std::int32_t lo = x - s.radius < 0 ? 0 : x - s.radius;
        const std::int32_t hi = x + s.radius + 1 > s.width ? s.width : x + s.radius + 1;
        const std::uint32_t sum = s.bottom[hi] - s.bottom[lo] - s.top[hi] + s.top[lo];
        const float area = s.rows * static_cast<float>(hi - lo);
        s.dst[x] = bradleyDark(s.src[x], sum, area, s.rangeOffset[x], s) ? 1U : 0U;
    }
}

/// 8-bit mask -> eight 0/1 bytes.
[[nodiscard]] constexpr std::array<std::uint64_t, 256> makeMaskToBytes() noexcept {
    std::array<std::uint64_t, 256> t{};
    for (std::uint32_t m = 0; m < 256; ++m) {
        std::uint64_t v = 0;
        for (std::uint32_t b = 0; b < 8; ++b) {
            if ((m >> b) & 1U) {
                v |= std::uint64_t{1} << (8U * b);
            }
        }
        t[m] = v;
    }
    return t;
}
inline constexpr std::array<std::uint64_t, 256> kMaskToBytes = makeMaskToBytes();

#if defined(PMVISION_HAVE_AVX2_KERNELS)
/// threshold_avx2.cpp (AVX2 code generation). Only when activeLevel() == Avx2.
void bradleySegmentAvx2(const BradleySegment& s) noexcept;
#endif
#if defined(PMVISION_HAVE_NEON_KERNELS)
/// threshold_neon.cpp. Only when activeLevel() == Neon.
void bradleySegmentNeon(const BradleySegment& s) noexcept;
#endif

} // namespace pmvision::detail
