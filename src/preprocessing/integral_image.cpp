// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/integral_image.hpp"

#include <algorithm>
#include <cstdint>

#include "integral_kernels.hpp"
#include "pmvision/core/simd.hpp"

namespace pmvision {

namespace {

[[nodiscard]] detail::IntegralRowKernel selectRowKernel() noexcept {
#if defined(PMVISION_HAVE_AVX2_KERNELS)
    if (simd::activeLevel() == simd::SimdLevel::Avx2) {
        return &detail::integralRowAvx2;
    }
#endif
#if defined(PMVISION_HAVE_NEON_KERNELS)
    if (simd::activeLevel() == simd::SimdLevel::Neon) {
        return &detail::integralRowNeon;
    }
#endif
    return &detail::integralRowScalar;
}

/// One fused pass per row: cur = (row prefix) + (previous integral row).
void integrate(GrayView src, MutableIntegralView dst, ImageView<std::uint64_t> squared) noexcept {
    const std::int32_t w = src.width();
    const std::int32_t h = src.height();
    const bool withSquares = !squared.empty();
    const detail::IntegralRowKernel kernel = selectRowKernel();
    for (std::int32_t y = 0; y < h; ++y) {
        const std::uint8_t* const s = src.row(y).data();
        const std::uint32_t* const prev = dst.row(y).data();
        std::uint32_t* const cur = dst.row(y + 1).data();
        cur[0] = 0;
        (void)kernel(s, prev + 1, cur + 1, w, 0U);
        if (withSquares) {
            const std::uint64_t* const sp = squared.row(y).data();
            std::uint64_t* const sc = squared.row(y + 1).data();
            std::uint64_t sqRun = 0;
            sc[0] = 0;
            for (std::int32_t x = 0; x < w; ++x) {
                const std::uint64_t v = s[x];
                sqRun += v * v;
                sc[x + 1] = sqRun + sp[x + 1];
            }
        }
    }
}

} // namespace

IntegralImageBuilder::~IntegralImageBuilder() = default;

Status IntegralImageBuilder::build(GrayView src, MutableIntegralView dst, ImageView<std::uint64_t> squared) noexcept {
    if (src.empty() || dst.empty()) {
        return ErrorCode::InvalidArgument;
    }
    const std::int32_t w = src.width();
    const std::int32_t h = src.height();
    if (dst.width() != w + 1 || dst.height() != h + 1) {
        return ErrorCode::InvalidArgument;
    }
    const bool withSquares = !squared.empty();
    if (withSquares && (squared.width() != w + 1 || squared.height() != h + 1)) {
        return ErrorCode::InvalidArgument;
    }

    // Row 0 is zero.
    std::uint32_t* row0 = dst.row(0).data();
    std::fill(row0, row0 + w + 1, 0U);
    if (withSquares) {
        std::uint64_t* sq0 = squared.row(0).data();
        std::fill(sq0, sq0 + w + 1, std::uint64_t{0});
    }

    integrate(src, dst, squared);
    return Status::ok();
}

} // namespace pmvision
