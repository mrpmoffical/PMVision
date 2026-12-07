// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

struct EdgeLocatorParams {
    /// Edge samples per finder side (spread over its 7 modules).
    std::int32_t samplesPerSide = 13;
    /// Search window across the predicted edge (modules, each direction).
    float searchModules = 1.0F;
    /// Minimum dark/light step (grey levels) for an edge sample.
    float minStep = 12.0F;
    /// Samples further than this from the fitted line are dropped (modules).
    float maxResidualModules = 0.25F;
};

/// Outer corners of a symbol measured from the finder patterns' outer edges.
///
/// A projective map keeps straight lines straight, so the symbol's top edge
/// passes through the top edges of the top-left and top-right finders, the
/// left edge through those of the top-left and bottom-left finders, the right
/// edge through the right edge of the top-right finder and the bottom edge
/// through the bottom edge of the bottom-left finder. Fitting these four
/// lines and intersecting them yields all four corners, including the
/// bottom-right one where there is no finder: unlike the parallelogram
/// completion of the finder centres, this captures perspective for version 1
/// symbols and for symbols whose alignment pattern is unreadable.
///
/// Corner order: top-left, top-right, bottom-right, bottom-left (module
/// coordinates (0,0), (d,0), (d,d), (0,d)). Pixel centres are at integer
/// coordinates. Allocation-free.
class PMVISION_API SymbolEdgeLocator {
public:
    explicit SymbolEdgeLocator(const EdgeLocatorParams& params = {}) noexcept;

    /// `candidate` must be in the coordinates of `gray`. Returns NotFound when
    /// an edge cannot be measured (finder clipped, low contrast) and
    /// GeometryDegenerate when the result is implausible.
    [[nodiscard]] Result<Quad> locate(GrayView gray, const QrCandidate& candidate, std::int32_t version) const noexcept;

private:
    EdgeLocatorParams params_;
};

} // namespace pmvision
