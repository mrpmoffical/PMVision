// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// Summed-area table builder.
///
/// dst(x, y) = Σ src(i, j) for i < x, j < y; row 0 and column 0 are zero.
/// Sums are uint32 with modular (wrap-around) arithmetic: any window sum
/// computed as D - B - C + A is exact as long as the *window* total is below
/// 2^32 (window area <= 16.8 Mpx), independent of image size.
/// Each row is one fused pass: running row sum plus the previous integral
/// row. The AVX2 / NEON row kernels compute the running sum as in-register
/// prefix sums of 16-pixel blocks whose totals are broadcast off the carry
/// chain, so the loop-carried dependency is one vector add per 16 pixels
/// (scalar: one add per pixel). Measured 1080p: 0.9 ms scalar -> 0.45 ms AVX2
/// on a 2.1 GHz Xeon VM. The build is single-threaded on purpose: it is
/// bound by writing the 4-byte-per-pixel table, and the column-banded
/// parallel variant measured no faster there.
class PMVISION_API IntegralImageBuilder final : public IIntegralImageBuilder {
public:
    IntegralImageBuilder() noexcept = default;
    ~IntegralImageBuilder() override;

    [[nodiscard]] Status build(GrayView src, MutableIntegralView dst,
                               ImageView<std::uint64_t> squared) noexcept override;
};

} // namespace pmvision
