// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/detection/finder_detector.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// IFinderDetector: run-length 1:1:3:1:1 scanner.
///
///  1. Every `rowStep`-th row of the binary image is run-length scanned; each
///     dark-light-dark-light-dark run quintuple is tested against 1:1:3:1:1.
///     The per-run tolerance is widened by the blur kernel projected on the
///     scan axis (adaptive tolerance for motion-softened edges).
///  2. Vertical, horizontal-again and diagonal cross-checks reject text and
///     texture; the vertical/horizontal extents must agree within 2x.
///  3. Hits of the same pattern on neighbouring rows are merged.
///  4. Sub-pixel refinement on the gray image: the three ring boundaries on
///     each side are located by linear interpolation of the mid-level
///     crossing (dark/light means sampled from the pattern itself); the
///     centre is the mean of the symmetric boundary midpoints.
/// Coordinates are in the pixel frame of the input views (pixel centres at
/// integer coordinates). Allocation-free (fixed-capacity work buffers).
class PMVISION_API FinderPatternDetector final : public IFinderDetector {
public:
    explicit FinderPatternDetector(const FinderDetectorParams& params = {}) noexcept;
    ~FinderPatternDetector() override;

    [[nodiscard]] Result<std::size_t> detect(BinaryView binary, GrayView gray, const Rect& roi,
                                             const BlurEstimate& blur, std::span<FinderPattern> out,
                                             ArenaAllocator& scratch) noexcept override;
    [[nodiscard]] const FinderDetectorParams& params() const noexcept override { return params_; }

private:
    FinderDetectorParams params_;
};

struct FinderGrouperParams {
    float maxCosine = 0.4F;           ///< |cos| of the corner angle (perspective tolerance).
    float maxLegRatio = 1.7F;         ///< Longer / shorter TL-TR vs TL-BL distance.
    float maxModuleRatio = 1.8F;      ///< Largest / smallest finder module size.
    std::size_t maxPatternsConsidered = 32; ///< Best-scoring patterns entering the O(n^3) search.
};

/// IFinderGrouper: exhaustive triplet search over the best patterns, scored
/// by corner angle, leg balance, module-size consistency and version fit;
/// greedy selection so that each finder belongs to at most one candidate.
/// Orientation follows image coordinates (y down): cross(TR-TL, BL-TL) > 0.
/// Mirrored symbols therefore appear transposed and are handled by the
/// decoder's tryMirrored option.
class PMVISION_API FinderPatternGrouper final : public IFinderGrouper {
public:
    explicit FinderPatternGrouper(const FinderGrouperParams& params = {}) noexcept;
    ~FinderPatternGrouper() override;

    [[nodiscard]] Result<std::size_t> group(std::span<const FinderPattern> patterns,
                                            std::span<QrCandidate> out) noexcept override;

private:
    FinderGrouperParams params_;
};

} // namespace pmvision
