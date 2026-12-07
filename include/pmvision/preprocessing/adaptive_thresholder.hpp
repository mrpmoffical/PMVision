// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/parallel.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// Local adaptive binariser over a summed-area table.
///
/// Bradley-Roth : dark  <=>  (p * n < S * (1 - bias)  or  mean - p > rangeFraction * range)
///                          and  mean - p >= minContrast / 2
/// Sauvola      : dark  <=>  p < m * (1 + k (s / R - 1))     and  mean - p >= minContrast / 2
/// (S = window sum, n = window pixel count, m = mean, s = std-dev; the window
/// is clipped at the image border.) The contrast guard suppresses noise in
/// flat regions. Output: 1 = dark, 0 = light.
///
/// Bradley-Roth has AVX2 and NEON kernels (8 px / iteration), including the
/// clipped border columns; scalar, AVX2 and NEON use identical float
/// arithmetic and produce bit-identical output. Rows are split into bands
/// on the injected executor (null = calling thread only). Sauvola needs a squared integral, which is
/// built in the scratch arena.
class PMVISION_API AdaptiveThresholder final : public IThresholder {
public:
    explicit AdaptiveThresholder(const ThresholdParams& params = {}, IParallelExecutor* executor = nullptr) noexcept;
    ~AdaptiveThresholder() override;

    [[nodiscard]] Status binarize(GrayView src, IntegralView integral, MutableBinaryView dst,
                                  ArenaAllocator& scratch) noexcept override;
    [[nodiscard]] const ThresholdParams& params() const noexcept override { return params_; }

    /// Window side actually used for an image of the given size (odd, >= 3).
    [[nodiscard]] std::int32_t effectiveWindow(std::int32_t width, std::int32_t height) const noexcept;

private:
    ThresholdParams params_;
    IParallelExecutor* executor_ = nullptr;
};

} // namespace pmvision
