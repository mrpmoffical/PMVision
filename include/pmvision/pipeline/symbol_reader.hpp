// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/geometry/alignment_grid_refiner.hpp"
#include "pmvision/geometry/module_sampler.hpp"
#include "pmvision/geometry/sampling_grid.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"
#include "pmvision/geometry/symbol_edge_locator.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"
#include "pmvision/tracking/motion_types.hpp"

namespace pmvision {

struct SymbolReaderParams {
    /// Margin around the symbol (modules) included in the decode region:
    /// covers the quiet zone and the finder-centre uncertainty.
    float regionMarginModules = 5.0F;
    /// Search radii (modules) for the bottom-right alignment pattern, tried
    /// in order; the second covers strong perspective.
    float alignmentSearchModules = 4.0F;
    float alignmentWideSearchModules = 8.0F;
    /// Versions tried around the finder-spacing estimate (+-).
    std::int32_t versionSearchRadius = 2;
    /// Locate the alignment patterns of versions >= 7 and correct the grid.
    bool refineGrid = true;
};

/// Geometry of a successfully read symbol, in full-frame coordinates.
struct SymbolGeometry {
    GeometryObservation observation{}; ///< Anchors used (input to IShutterCompensator::estimateLineDelay).
    SamplingGrid grid{};               ///< Module -> frame map that decoded.
    Quad corners{};                    ///< Symbol outline (module 0 / dim), TL, TR, BR, BL.
    Point2f center{};
    float moduleSizePx = 0.0F;
    std::int32_t alignmentPatternsUsed = 0; ///< By the grid refiner (0 below version 7).
    BlurEstimate blur{};                    ///< Of the decode region.
    bool deblurred = false;
};

/// Reads one detected candidate: region preprocessing (with deblur), version
/// hypothesis, finder-edge corner measurement, bottom-right alignment search, shutter-compensated sampling
/// grid, alignment-lattice refinement, module sampling and ISO/IEC 18004
/// decode. All stages are injected (Strategy); the reader only sequences
/// them (Pipeline/Facade).
///
/// Version hypotheses: the finder-spacing estimate first, then +-1 .. +-r.
/// When the decoder reports VersionInfoUnreadable together with a decoded
/// version (version info read, but sampled at the wrong dimension), that
/// version is tried next.
///
/// Memory: per call ~70 KB of the arena (module matrix, confidence, decoder
/// scratch) plus the preprocessed region; nothing is heap-allocated.
class PMVISION_API QrSymbolReader {
public:
    QrSymbolReader(IPreprocessor& preprocessor, IAlignmentDetector& alignment, IShutterCompensator& compensator,
                   IModuleSampler& sampler, IQrDecoder& decoder, const SymbolReaderParams& params = {},
                   const GridRefinerParams& refinerParams = {}) noexcept;

    /// `geometry` is optional. On failure, `out` holds the last decoder
    /// diagnostics and the error of the most informative attempt is returned
    /// (decode stage errors rank above sampling and geometry errors).
    [[nodiscard]] Status read(const FrameView& frame, const QrCandidate& candidate, const MotionEstimate& motion,
                              const ShutterModel& shutter, ArenaAllocator& arena, QrDecodeResult& out,
                              SymbolGeometry* geometry = nullptr) noexcept;

    [[nodiscard]] const SymbolReaderParams& params() const noexcept { return params_; }

private:
    [[nodiscard]] Status attempt(const PreprocessedFrame& region, const QrCandidate& candidate, std::int32_t version,
                                 const MotionEstimate& motion, const ShutterModel& shutter, TimestampNs t0,
                                 Size2i frameSize, ModuleMatrix& modules, std::span<std::uint8_t> confidence,
                                 ArenaAllocator& arena, QrDecodeResult& out, SymbolGeometry& geometry) noexcept;

    IPreprocessor& preprocessor_;
    IAlignmentDetector& alignment_;
    IShutterCompensator& compensator_;
    IModuleSampler& sampler_;
    IQrDecoder& decoder_;
    AlignmentGridRefiner refiner_;
    SymbolEdgeLocator edges_;
    SymbolReaderParams params_;
};

} // namespace pmvision
