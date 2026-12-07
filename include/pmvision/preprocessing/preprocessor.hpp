// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

// ---------------------------------------------------------------------------
// Data types
// ---------------------------------------------------------------------------

/// Low-cost directional motion-blur measurement of a region.
struct BlurEstimate {
    float lengthPx = 0.0F;    ///< Estimated linear blur kernel length.
    float angleRad = 0.0F;    ///< Blur (motion) direction in [0, pi).
    float sharpness = 1.0F;   ///< Normalised gradient energy in [0, 1]; 1 = sharp.
    float anisotropy = 1.0F;  ///< Gradient energy ratio across / along motion (>= 1).
    bool  exceedsThreshold = false; ///< Deblurring is warranted.
};

enum class ThresholdMethod : std::uint8_t {
    BradleyRoth, ///< pixel < mean(window) * (1 - bias)   — one integral image.
    Sauvola      ///< T = m * (1 + k * (s / R - 1))        — integral + squared integral.
};

struct ThresholdParams {
    ThresholdMethod method = ThresholdMethod::BradleyRoth;
    /// Window side in pixels (odd). 0 = automatic (~ min(w, h) / 8).
    std::int32_t windowSize = 0;
    float bias = 0.15F;        ///< Bradley-Roth t. Lower (0.05) reads low-contrast labels; see Robustness tests.
    float sauvolaK = 0.2F;
    float sauvolaR = 128.0F;
    /// Minimum local contrast (max-min proxy via std-dev) below which a
    /// window is forced to "light", suppressing noise in flat regions.
    float minContrast = 8.0F;
    /// Bradley-Roth only: a pixel is also dark when it lies more than
    /// rangeFraction x (local intensity range) below the window mean. In
    /// high-contrast areas the classic bias term dominates (unchanged
    /// behaviour); in faint, low-range areas (dirty or washed-out labels) it
    /// lowers the offset so dark and light still separate. Local range =
    /// max - min over the 3x3 neighbourhood of tiles of window/4 px. The
    /// offset is never below minContrast, so flat noisy areas stay light.
    /// 0 disables.
    float rangeFraction = 0.25F;
};

struct BlurParams {
    float sharpnessThreshold = 0.35F; ///< Below this, deblurring triggers.
    float minLengthPx = 2.0F;         ///< Shorter kernels are ignored.
    float maxLengthPx = 24.0F;        ///< Longer kernels: deblurring is not attempted.
    std::int32_t sampleStride = 2;    ///< Sub-sampling of gradient statistics.
};

/// Output of IPreprocessor. All views point into the stage arena and stay
/// valid until that arena is reset (end of frame).
struct PreprocessedFrame {
    GrayView gray{};          ///< Luma (zero-copy for YUV sources), possibly deblurred.
    BinaryView binary{};      ///< 1 = dark module.
    IntegralView integral{};  ///< Summed-area table of `gray`, (w+1) x (h+1).
    BlurEstimate blur{};
    Rect roi{};               ///< Region of the source frame these views cover.
    bool deblurred = false;
};

// ---------------------------------------------------------------------------
// Interfaces
// ---------------------------------------------------------------------------

/// Produces an 8-bit luma view of a frame region. Zero-copy for formats with
/// a luma plane; packed RGB/BGR is converted into the arena (BT.601 weights).
class PMVISION_API ILumaExtractor {
public:
    virtual ~ILumaExtractor();
    ILumaExtractor(const ILumaExtractor&) = delete;
    ILumaExtractor& operator=(const ILumaExtractor&) = delete;
    ILumaExtractor(ILumaExtractor&&) = delete;
    ILumaExtractor& operator=(ILumaExtractor&&) = delete;

    [[nodiscard]] virtual Status extract(const FrameView& frame, const Rect& roi, ArenaAllocator& arena,
                                         GrayView& out) noexcept = 0;

protected:
    ILumaExtractor() = default;
};

/// Builds a summed-area table (SIMD-friendly row-sequential pass).
class PMVISION_API IIntegralImageBuilder {
public:
    virtual ~IIntegralImageBuilder();
    IIntegralImageBuilder(const IIntegralImageBuilder&) = delete;
    IIntegralImageBuilder& operator=(const IIntegralImageBuilder&) = delete;
    IIntegralImageBuilder(IIntegralImageBuilder&&) = delete;
    IIntegralImageBuilder& operator=(IIntegralImageBuilder&&) = delete;

    /// `dst` must be (src.width+1) x (src.height+1). `squared` is optional
    /// (empty view = not computed); required by Sauvola.
    [[nodiscard]] virtual Status build(GrayView src, MutableIntegralView dst,
                                       ImageView<std::uint64_t> squared) noexcept = 0;

protected:
    IIntegralImageBuilder() = default;
};

/// Local adaptive binarisation (Strategy: Bradley-Roth, Sauvola, ...).
class PMVISION_API IThresholder {
public:
    virtual ~IThresholder();
    IThresholder(const IThresholder&) = delete;
    IThresholder& operator=(const IThresholder&) = delete;
    IThresholder(IThresholder&&) = delete;
    IThresholder& operator=(IThresholder&&) = delete;

    /// `integral` must be the summed-area table of `src`. `dst` has src's size.
    [[nodiscard]] virtual Status binarize(GrayView src, IntegralView integral, MutableBinaryView dst,
                                          ArenaAllocator& scratch) noexcept = 0;
    [[nodiscard]] virtual const ThresholdParams& params() const noexcept = 0;

protected:
    IThresholder() = default;
};

/// Directional motion-blur metric. Must be cheap (sub-sampled gradients).
class PMVISION_API IBlurAnalyzer {
public:
    virtual ~IBlurAnalyzer();
    IBlurAnalyzer(const IBlurAnalyzer&) = delete;
    IBlurAnalyzer& operator=(const IBlurAnalyzer&) = delete;
    IBlurAnalyzer(IBlurAnalyzer&&) = delete;
    IBlurAnalyzer& operator=(IBlurAnalyzer&&) = delete;

    /// `motionHint` (px/frame, may be zero) from the tracker biases the
    /// direction search.
    [[nodiscard]] virtual BlurEstimate analyze(GrayView src, const Rect& roi, Point2f motionHint) noexcept = 0;
    [[nodiscard]] virtual const BlurParams& params() const noexcept = 0;

protected:
    IBlurAnalyzer() = default;
};

/// Lightweight directional sharpening / deconvolution, applied only when
/// BlurEstimate::exceedsThreshold.
class PMVISION_API IDeblurFilter {
public:
    virtual ~IDeblurFilter();
    IDeblurFilter(const IDeblurFilter&) = delete;
    IDeblurFilter& operator=(const IDeblurFilter&) = delete;
    IDeblurFilter(IDeblurFilter&&) = delete;
    IDeblurFilter& operator=(IDeblurFilter&&) = delete;

    [[nodiscard]] virtual Status apply(GrayView src, MutableGrayView dst, const BlurEstimate& blur,
                                       ArenaAllocator& scratch) noexcept = 0;

protected:
    IDeblurFilter() = default;
};

/// Facade composing luma extraction, blur analysis/compensation, integral
/// image and thresholding for one region of one frame.
class PMVISION_API IPreprocessor {
public:
    virtual ~IPreprocessor();
    IPreprocessor(const IPreprocessor&) = delete;
    IPreprocessor& operator=(const IPreprocessor&) = delete;
    IPreprocessor(IPreprocessor&&) = delete;
    IPreprocessor& operator=(IPreprocessor&&) = delete;

    [[nodiscard]] virtual Status process(const FrameView& frame, const Rect& roi, Point2f motionHint,
                                         ArenaAllocator& arena, PreprocessedFrame& out) noexcept = 0;

protected:
    IPreprocessor() = default;
};

} // namespace pmvision
