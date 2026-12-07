// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Finds the 1:1:1 alignment pattern near a predicted position (versions >= 2).
class PMVISION_API IAlignmentDetector {
public:
    virtual ~IAlignmentDetector();
    IAlignmentDetector(const IAlignmentDetector&) = delete;
    IAlignmentDetector& operator=(const IAlignmentDetector&) = delete;
    IAlignmentDetector(IAlignmentDetector&&) = delete;
    IAlignmentDetector& operator=(IAlignmentDetector&&) = delete;

    /// Searches a square of +-searchRadiusModules around `predicted`.
    /// Returns NotFound if no pattern passes the ratio test.
    [[nodiscard]] virtual Result<AlignmentPattern> locate(BinaryView binary, GrayView gray, Point2f predicted,
                                                          float moduleSize, float searchRadiusModules) noexcept = 0;

protected:
    IAlignmentDetector() = default;
};

} // namespace pmvision
