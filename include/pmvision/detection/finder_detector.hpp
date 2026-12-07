// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <span>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// Locates 1:1:3:1:1 finder patterns (horizontal scan, vertical + diagonal
/// cross-check, sub-pixel centre refinement on the gray image).
class PMVISION_API IFinderDetector {
public:
    virtual ~IFinderDetector();
    IFinderDetector(const IFinderDetector&) = delete;
    IFinderDetector& operator=(const IFinderDetector&) = delete;
    IFinderDetector(IFinderDetector&&) = delete;
    IFinderDetector& operator=(IFinderDetector&&) = delete;

    /// Writes up to out.size() patterns, best first; returns the count.
    [[nodiscard]] virtual Result<std::size_t> detect(BinaryView binary, GrayView gray, const Rect& roi,
                                                     const BlurEstimate& blur, std::span<FinderPattern> out,
                                                     ArenaAllocator& scratch) noexcept = 0;
    [[nodiscard]] virtual const FinderDetectorParams& params() const noexcept = 0;

protected:
    IFinderDetector() = default;
};

/// Groups finder patterns into (top-left, top-right, bottom-left) triplets
/// using geometric consistency (right angle, equal module size, spacing).
class PMVISION_API IFinderGrouper {
public:
    virtual ~IFinderGrouper();
    IFinderGrouper(const IFinderGrouper&) = delete;
    IFinderGrouper& operator=(const IFinderGrouper&) = delete;
    IFinderGrouper(IFinderGrouper&&) = delete;
    IFinderGrouper& operator=(IFinderGrouper&&) = delete;

    [[nodiscard]] virtual Result<std::size_t> group(std::span<const FinderPattern> patterns,
                                                    std::span<QrCandidate> out) noexcept = 0;

protected:
    IFinderGrouper() = default;
};

} // namespace pmvision
