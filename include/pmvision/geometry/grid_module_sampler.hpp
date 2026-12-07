// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <memory>
#include <span>

#include "pmvision/export.hpp"
#include "pmvision/geometry/module_sampler.hpp"

namespace pmvision {

struct GridSamplerParams {
    /// Offset of the four outer taps from the module centre (modules). The
    /// five taps (centre + 4 diagonal-free neighbours) are averaged, which
    /// suppresses noise without reaching into adjacent modules even with
    /// ~0.25 module of residual grid error.
    float tapOffsetModules = 0.22F;
    /// Side of the local illumination window (modules, odd). 0 = automatic:
    /// max(15, dimension / 3).
    std::int32_t localWindowModules = 0;
    /// Minimum dark/light separation (grey levels) for a symbol to be read.
    float minContrast = 12.0F;
    /// Fraction of module centres allowed outside the image (they become
    /// zero-confidence modules for the erasure decoder).
    float maxOutsideFraction = 0.04F;
};

/// Default IModuleSampler.
///
/// 1. Five bilinear taps per module through the SamplingGrid (pixel centres
///    at integer coordinates), averaged into one intensity per module.
/// 2. Otsu split into dark / light classes over all modules; T is the
///    midpoint of the class means.
/// 3. Illumination compensation: the threshold for each module is scaled by
///    localMean / globalMean, with localMean the mean module intensity over
///    a window of W x W modules (data masking keeps the dark ratio near 50 %,
///    so the local mean tracks illumination, not content).
/// 4. Confidence = |s - T_local| / (0.5 * local contrast), clamped to 0..255.
///
/// All buffers (~250 KB) are allocated in the constructor; sample() never
/// allocates. One instance per thread.
class PMVISION_API GridModuleSampler final : public IModuleSampler {
public:
    explicit GridModuleSampler(const GridSamplerParams& params = {});
    ~GridModuleSampler() override;

    [[nodiscard]] Status sample(GrayView gray, const SamplingGrid& grid, ModuleMatrix& out,
                                std::span<std::uint8_t> confidence) noexcept override;

    /// Contrast (light mean - dark mean) of the last successful sample().
    [[nodiscard]] float lastContrast() const noexcept { return lastContrast_; }

private:
    GridSamplerParams params_;
    std::unique_ptr<float[]> samples_;   ///< kMaxDimension^2 module intensities.
    std::unique_ptr<double[]> integral_; ///< (kMaxDimension + 1)^2 summed-area table.
    std::unique_ptr<std::uint8_t[]> inside_;
    float lastContrast_ = 0.0F;
};

} // namespace pmvision
