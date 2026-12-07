// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>

#include "pmvision/core/static_vector.hpp"
#include "pmvision/core/types.hpp"

namespace pmvision {

/// Upper bounds for fixed-capacity buffers (zero-allocation hot path).
inline constexpr std::size_t kMaxFinderPatterns = 96;
inline constexpr std::size_t kMaxCandidates = 16;
inline constexpr std::size_t kMaxScanRegions = 8;

/// A 1:1:3:1:1 finder pattern with sub-pixel centre.
struct FinderPattern {
    Point2f center{};
    float moduleSize = 0.0F;   ///< Mean of horizontal/vertical estimates.
    float moduleSizeX = 0.0F;
    float moduleSizeY = 0.0F;
    float score = 0.0F;        ///< Ratio-fit quality in [0, 1].
    std::uint16_t hits = 0;    ///< Number of confirming scan lines.
};

struct AlignmentPattern {
    Point2f center{};
    float moduleSize = 0.0F;
    float score = 0.0F;
    bool found = false;
};

/// Three finder patterns forming a plausible QR symbol.
struct QrCandidate {
    FinderPattern topLeft{};
    FinderPattern topRight{};
    FinderPattern bottomLeft{};
    float moduleSize = 0.0F;
    std::int32_t estimatedVersion = 0; ///< From finder spacing; refined by version info.
    float score = 0.0F;
    std::int32_t pyramidLevel = 0;     ///< Level the candidate was found at (0 = full resolution).
    Rect boundingBox{};                ///< In full-resolution frame coordinates.
};

using FinderPatternList = StaticVector<FinderPattern, kMaxFinderPatterns>;
using CandidateList = StaticVector<QrCandidate, kMaxCandidates>;

struct FinderDetectorParams {
    float ratioTolerance = 0.5F;       ///< Allowed relative deviation per run (sharp images).
    bool  adaptiveBlurTolerance = true;///< Widen tolerance as BlurEstimate::lengthPx grows.
    std::int32_t rowStep = 1;          ///< Scan every n-th row (raised for large frames).
    float minModuleSizePx = 1.5F;
    float maxModuleSizePx = 64.0F;
};

/// Regions to scan in one frame. Empty `regions` = full frame.
struct ScanRequest {
    StaticVector<Rect, kMaxScanRegions> regions{};
    std::int32_t maxPyramidLevels = 3;
    bool fullFrameFallback = true; ///< If ROIs yield nothing, scan the full pyramid.
};

} // namespace pmvision
