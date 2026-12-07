// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/export.hpp"
#include "pmvision/geometry/sampling_grid.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"

namespace pmvision {

struct GridRefinerParams {
    /// Search radius around each predicted alignment centre (modules).
    float searchRadiusModules = 2.5F;
    /// Residuals larger than this (modules) are treated as false detections.
    float maxResidualModules = 1.5F;
    /// Minimum located alignment patterns before the grid is changed.
    std::int32_t minPatterns = 3;
};

/// Locates every alignment pattern of versions >= 7 (up to 46) through the
/// current grid and adds a smooth correction for what the base map misses
/// (lens distortion, surface curvature, residual rolling-shutter effects):
/// residuals r_k = observed_k - grid(m_k) of the alignment patterns and the
/// three finder anchors are interpolated onto the lattice by degree-1 moving
/// least squares (Gaussian weights, sigma = 0.6 alignment spacings; a local
/// plane extrapolates to the symbol border, where radial distortion is
/// largest) and added to the existing correction field. Versions < 7 have a
/// single alignment pattern, which the compensator already uses; the grid is
/// then left unchanged.
///
/// Measured (tests): 2.5 modules of radial distortion at the corners leave
/// 0.14 (v25) / 0.09 (v40) modules of grid error, against 0.53 / 0.58
/// without refinement.
class PMVISION_API AlignmentGridRefiner {
public:
    explicit AlignmentGridRefiner(IAlignmentDetector& detector, const GridRefinerParams& params = {}) noexcept;

    /// `binary`, `gray`, the observation and the grid must share one
    /// coordinate system. Returns the number of alignment patterns used
    /// (0 = grid unchanged).
    [[nodiscard]] Result<std::int32_t> refine(BinaryView binary, GrayView gray, const GeometryObservation& observation,
                                              SamplingGrid& grid) noexcept;

private:
    IAlignmentDetector& detector_;
    GridRefinerParams params_;
};

} // namespace pmvision
