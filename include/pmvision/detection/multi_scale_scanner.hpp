// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <span>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Orchestrates detection over ROIs and an image pyramid: predicted ROIs
/// first (cheap), then — if they yield nothing and fullFrameFallback is
/// set — a coarse-to-fine full-frame scan. Concrete implementations receive
/// IPreprocessor / IFinderDetector / IFinderGrouper by constructor injection.
class PMVISION_API IMultiScaleScanner {
public:
    virtual ~IMultiScaleScanner();
    IMultiScaleScanner(const IMultiScaleScanner&) = delete;
    IMultiScaleScanner& operator=(const IMultiScaleScanner&) = delete;
    IMultiScaleScanner(IMultiScaleScanner&&) = delete;
    IMultiScaleScanner& operator=(IMultiScaleScanner&&) = delete;

    /// Candidates are reported in full-resolution frame coordinates.
    [[nodiscard]] virtual Result<std::size_t> scan(const FrameView& frame, const ScanRequest& request,
                                                   Point2f motionHint, std::span<QrCandidate> out,
                                                   ArenaAllocator& arena) noexcept = 0;

protected:
    IMultiScaleScanner() = default;
};

} // namespace pmvision
