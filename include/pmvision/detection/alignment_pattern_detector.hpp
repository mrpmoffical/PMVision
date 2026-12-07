// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

struct AlignmentDetectorParams {
    float runTolerance = 0.6F; ///< Relative deviation allowed per 1-module run.
};

/// IAlignmentDetector: searches the window around the predicted centre for
/// the light-dark-light (1:1:1) core of the 5x5 alignment pattern, bounded by
/// dark on both sides (the outer ring may merge with neighbouring dark
/// modules, so only the inner runs are required to be 1 module). Each hit is
/// cross-checked vertically; hits are merged and the best one (most hits,
/// closest to the prediction) is refined to sub-pixel accuracy on the gray
/// image.
class PMVISION_API AlignmentPatternDetector final : public IAlignmentDetector {
public:
    explicit AlignmentPatternDetector(const AlignmentDetectorParams& params = {}) noexcept;
    ~AlignmentPatternDetector() override;

    [[nodiscard]] Result<AlignmentPattern> locate(BinaryView binary, GrayView gray, Point2f predicted,
                                                  float moduleSize, float searchRadiusModules) noexcept override;

private:
    AlignmentDetectorParams params_;
};

} // namespace pmvision
