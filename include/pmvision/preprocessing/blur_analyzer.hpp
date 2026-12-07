// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/core/parallel.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// Directional motion-blur estimator for (near-)binary patterns.
///
/// For a set of step edges of equal height C blurred by a linear kernel of
/// length L, the gradient projected on the blur axis satisfies
///     Σ|g| = n·C   and   Σg² = n·C²/L     =>     L ≈ C · Σ|g| / Σg².
/// The estimator therefore:
///   1. samples central-difference gradients on a sub-sampled grid,
///   2. finds the blur axis as the minor eigenvector of the gradient
///      structure tensor (or uses the tracker's motion hint if given),
///   3. measures the edge-spread length along the blur axis and across it,
///      with C from the 5th/95th intensity percentiles,
///   4. reports lengthPx = sqrt(L_along² − L_across²): optics, defocus and the
///      discretisation of the gradient operator affect both axes equally;
///      since kernel widths compose like standard deviations under
///      convolution, they are removed in quadrature.
/// Cost: one pass over ~1/stride² of the region, no allocation. The stride
/// grows so that at most ~262k gradients are sampled; integer gradients and
/// count-only histograms keep the per-sample work to a few operations; rows
/// are split into bands on the injected executor (null = calling thread).
class PMVISION_API BlurAnalyzer final : public IBlurAnalyzer {
public:
    explicit BlurAnalyzer(const BlurParams& params = {}, IParallelExecutor* executor = nullptr) noexcept;
    ~BlurAnalyzer() override;

    [[nodiscard]] BlurEstimate analyze(GrayView src, const Rect& roi, Point2f motionHint) noexcept override;
    [[nodiscard]] const BlurParams& params() const noexcept override { return params_; }

private:
    BlurParams params_;
    IParallelExecutor* executor_ = nullptr;
};

} // namespace pmvision
