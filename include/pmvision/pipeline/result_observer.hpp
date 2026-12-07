// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/static_vector.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// A decoded code in one frame.
struct QrDetection {
    QrDecodeResult decoded{};
    Quad corners{};                 ///< Image coordinates, row-delay corrected.
    std::uint32_t trackId = 0;      ///< Stable across frames while locked (0 = untracked).
    std::uint64_t frameIndex = 0;
    TimestampNs captureTimestampNs = 0;
    TimestampNs decodeTimestampNs = 0;
    BlurEstimate blur{};
    bool fromPredictedRoi = false;
};

/// Per-frame latency breakdown (steady_clock ns).
struct FrameStats {
    std::uint64_t frameIndex = 0;
    DurationNs captureToDetectNs = 0;
    DurationNs preprocessNs = 0;
    DurationNs detectNs = 0;
    DurationNs decodeNs = 0;
    DurationNs endToEndNs = 0;
    std::uint16_t candidates = 0;
    std::uint16_t decoded = 0;
    bool usedPredictedRoi = false;
    bool fullFrameFallback = false;
};

/// Geometry of one symbol candidate in a frame (for visualisation / logging).
struct SymbolAnnotation {
    Point2f finders[3]{};   ///< Finder centres: top-left, top-right, bottom-left.
    Quad outline{};         ///< Measured corners if decoded, else the finder-based estimate.
    std::uint32_t trackId = 0;
    bool decoded = false;
};

inline constexpr std::size_t kMaxAnnotatedSymbols = 8;

/// Everything the pipeline found in one frame, decoded or not, delivered
/// even when deduplication suppresses onDetection().
struct FrameAnnotations {
    std::uint64_t frameIndex = 0;
    Size2i frameSize{};
    StaticVector<Rect, kMaxAnnotatedSymbols> predictedRois{}; ///< Scanned ROIs (empty: full-frame scan).
    StaticVector<SymbolAnnotation, kMaxAnnotatedSymbols> symbols{};
};

/// Observer for pipeline output. Callbacks run on the decode thread (or the
/// caller's thread in Synchronous mode) and must not block; references are
/// valid only during the call. Observers are registered before start().
class PMVISION_API IResultObserver {
public:
    virtual ~IResultObserver();
    IResultObserver(const IResultObserver&) = delete;
    IResultObserver& operator=(const IResultObserver&) = delete;
    IResultObserver(IResultObserver&&) = delete;
    IResultObserver& operator=(IResultObserver&&) = delete;

    virtual void onDetection(const QrDetection& detection) noexcept = 0;
    virtual void onFrameProcessed(const FrameStats& stats) noexcept = 0;
    virtual void onError(ErrorCode code, std::uint64_t frameIndex) noexcept = 0;
    /// Optional: per-frame geometry, called before onFrameProcessed().
    virtual void onFrameAnnotated(const FrameAnnotations& /*annotations*/) noexcept {}

protected:
    IResultObserver() = default;
};

} // namespace pmvision
