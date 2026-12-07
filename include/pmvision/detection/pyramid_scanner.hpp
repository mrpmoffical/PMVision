// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/detection/finder_detector.hpp"
#include "pmvision/detection/multi_scale_scanner.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

struct ScannerOptions {
    std::int32_t minLevelSize = 96;   ///< Smallest pyramid level side (pixels).
    bool refineAtFullResolution = true; ///< Re-detect coarse candidates at level 0 inside their bounding box.
    bool exhaustive = false;          ///< Scan all levels even after candidates were found.
};

/// IMultiScaleScanner implementation.
///
/// ROI phase: each requested region is preprocessed and scanned at full
/// resolution (cheap: the tracker's predicted ROI).
/// Fallback / no ROI: a 2x box-filtered luma pyramid is scanned coarse to
/// fine; the first level producing a confirmed candidate ends the search (unless
/// `exhaustive`), and each coarse candidate is re-detected at full
/// resolution inside its bounding box for sub-pixel accuracy. Pyramid
/// levels are wrapped as zero-copy Gray8 FrameViews over arena memory.
/// Worst case (nothing found) costs ~1.33x one full-resolution scan.
/// Collaborators are injected and must outlive the scanner.
class PMVISION_API MultiScaleScanner final : public IMultiScaleScanner {
public:
    MultiScaleScanner(ILumaExtractor& luma, IPreprocessor& preprocessor, IFinderDetector& finder,
                      IFinderGrouper& grouper, const ScannerOptions& options = {}) noexcept;
    ~MultiScaleScanner() override;

    [[nodiscard]] Result<std::size_t> scan(const FrameView& frame, const ScanRequest& request, Point2f motionHint,
                                           std::span<QrCandidate> out, ArenaAllocator& arena) noexcept override;

private:
    /// Preprocess + detect + group one region of `frame`; candidates are
    /// returned in `frame` coordinates.
    [[nodiscard]] Result<std::size_t> scanRegion(const FrameView& frame, const Rect& region, Point2f motionHint,
                                                 std::span<QrCandidate> out, ArenaAllocator& arena) noexcept;

    ILumaExtractor& luma_;
    IPreprocessor& preprocessor_;
    IFinderDetector& finder_;
    IFinderGrouper& grouper_;
    ScannerOptions options_;
};

} // namespace pmvision
