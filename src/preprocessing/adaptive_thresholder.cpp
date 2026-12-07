// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/adaptive_thresholder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/parallel.hpp"
#include "pmvision/core/simd.hpp"
#include "threshold_kernels.hpp"

namespace pmvision {

namespace {

/// Windows above 255 px would let float window sums exceed 2^24 (inexact).
constexpr std::int32_t kMaxWindow = 255;
constexpr std::int32_t kMinWindow = 3;

[[nodiscard]] bool paramsValid(const ThresholdParams& p) noexcept {
    return std::isfinite(p.bias) && p.bias >= 0.0F && p.bias < 1.0F && std::isfinite(p.sauvolaK) &&
           std::isfinite(p.sauvolaR) && p.sauvolaR > 0.0F && std::isfinite(p.minContrast) && p.minContrast >= 0.0F &&
           std::isfinite(p.rangeFraction) && p.rangeFraction >= 0.0F &&
           p.windowSize >= 0;
}

/// Per-tile intensity range (max - min), dilated over the 3x3 tile
/// neighbourhood so a window never sees a range smaller than its own.
struct TileRanges {
    std::int32_t tile = 0;
    std::int32_t cols = 0;
    std::int32_t rows = 0;
    std::uint8_t* range = nullptr; ///< rows x cols, dilated.
    /// Half the 10th-percentile tile range: the noise level of the flattest
    /// parts of the image (about 3.5 sigma of white noise).
    float noiseFloor = 0.0F;
};

[[nodiscard]] bool buildTileRanges(GrayView src, std::int32_t window, ArenaAllocator& scratch,
                                   IParallelExecutor* executor, TileRanges& out) noexcept {
    const std::int32_t w = src.width();
    const std::int32_t h = src.height();
    out.tile = std::clamp(window / 4, 8, 64) & ~7; // multiple of 8: SIMD groups never straddle tiles
    out.cols = (w + out.tile - 1) / out.tile;
    out.rows = (h + out.tile - 1) / out.tile;
    const auto n = static_cast<std::size_t>(out.cols) * static_cast<std::size_t>(out.rows);
    std::uint8_t* lo = scratch.allocate<std::uint8_t>(n).data();
    std::uint8_t* hi = scratch.allocate<std::uint8_t>(n).data();
    out.range = scratch.allocate<std::uint8_t>(n).data();
    if (lo == nullptr || hi == nullptr || out.range == nullptr) {
        return false;
    }
    const std::int32_t t = out.tile;
    // Vertical min/max per column over the tile's rows (element-wise, fully
    // vectorised), then one horizontal reduction per tile.
    constexpr std::int32_t kMaxColumns = 8192;
    parallelRanges(executor, out.rows, grainRows(t * w), [&](std::int32_t r0, std::int32_t r1) noexcept {
        std::array<std::uint8_t, kMaxColumns> colMin;
        std::array<std::uint8_t, kMaxColumns> colMax;
        const std::int32_t span = std::min(w, kMaxColumns);
        for (std::int32_t ty = r0; ty < r1; ++ty) {
            std::uint8_t* tl = lo + static_cast<std::size_t>(ty) * static_cast<std::size_t>(out.cols);
            std::uint8_t* th = hi + static_cast<std::size_t>(ty) * static_cast<std::size_t>(out.cols);
            const std::int32_t yBegin = ty * t;
            const std::int32_t yEnd = std::min(h, yBegin + t);
            {
                const std::uint8_t* row = src.row(yBegin).data();
                std::copy(row, row + span, colMin.data());
                std::copy(row, row + span, colMax.data());
            }
            for (std::int32_t y = yBegin + 1; y < yEnd; ++y) {
                const std::uint8_t* row = src.row(y).data();
                std::uint8_t* cmn = colMin.data();
                std::uint8_t* cmx = colMax.data();
                for (std::int32_t x = 0; x < span; ++x) {
                    cmn[x] = std::min(cmn[x], row[x]);
                    cmx[x] = std::max(cmx[x], row[x]);
                }
            }
            for (std::int32_t tx = 0; tx < out.cols; ++tx) {
                std::uint8_t mn = 255;
                std::uint8_t mx = 0;
                const std::int32_t xEnd = std::min(w, (tx + 1) * t);
                for (std::int32_t x = tx * t; x < xEnd; ++x) {
                    if (x < span) {
                        mn = std::min(mn, colMin[static_cast<std::size_t>(x)]);
                        mx = std::max(mx, colMax[static_cast<std::size_t>(x)]);
                    } else { // beyond kMaxColumns: direct (rare: > 8K wide)
                        for (std::int32_t y = yBegin; y < yEnd; ++y) {
                            mn = std::min(mn, src.row(y)[static_cast<std::size_t>(x)]);
                            mx = std::max(mx, src.row(y)[static_cast<std::size_t>(x)]);
                        }
                    }
                }
                tl[tx] = mn;
                th[tx] = mx;
            }
        }
    });
    for (std::int32_t ty = 0; ty < out.rows; ++ty) {
        for (std::int32_t tx = 0; tx < out.cols; ++tx) {
            std::uint8_t mn = 255;
            std::uint8_t mx = 0;
            for (std::int32_t dy = std::max(0, ty - 1); dy <= std::min(out.rows - 1, ty + 1); ++dy) {
                for (std::int32_t dx = std::max(0, tx - 1); dx <= std::min(out.cols - 1, tx + 1); ++dx) {
                    const auto k = static_cast<std::size_t>(dy) * static_cast<std::size_t>(out.cols) +
                                   static_cast<std::size_t>(dx);
                    mn = std::min(mn, lo[k]);
                    mx = std::max(mx, hi[k]);
                }
            }
            out.range[static_cast<std::size_t>(ty) * static_cast<std::size_t>(out.cols) + static_cast<std::size_t>(tx)] =
                static_cast<std::uint8_t>(mx - mn);
        }
    }
    // Noise floor from the undilated tile ranges.
    std::array<std::uint32_t, 256> hist{};
    for (std::size_t i = 0; i < n; ++i) {
        ++hist[static_cast<std::size_t>(hi[i] - lo[i])];
    }
    const std::size_t target = n / 10U;
    std::size_t acc = 0;
    for (std::size_t v = 0; v < hist.size(); ++v) {
        acc += hist[v];
        if (acc > target) {
            out.noiseFloor = 0.5F * static_cast<float>(v);
            break;
        }
    }
    return true;
}

using SegmentKernel = void (*)(const detail::BradleySegment&) noexcept;

[[nodiscard]] SegmentKernel selectKernel() noexcept {
#if defined(PMVISION_HAVE_AVX2_KERNELS)
    if (simd::activeLevel() == simd::SimdLevel::Avx2) {
        return &detail::bradleySegmentAvx2;
    }
#endif
#if defined(PMVISION_HAVE_NEON_KERNELS)
    if (simd::activeLevel() == simd::SimdLevel::Neon) {
        return &detail::bradleySegmentNeon;
    }
#endif
    return &detail::bradleySegmentScalar;
}

[[nodiscard]] Status binarizeBradley(GrayView src, IntegralView ii, MutableBinaryView dst, std::int32_t window,
                                     const ThresholdParams& p, ArenaAllocator& scratch,
                                     IParallelExecutor* executor) noexcept {
    const std::int32_t w = src.width();
    const std::int32_t h = src.height();
    const std::int32_t r = window / 2;
    const ScopedArenaRewind rewind(scratch);
    TileRanges tiles;
    const bool ranged = p.rangeFraction > 0.0F;
    if (ranged && !buildTileRanges(src, window, scratch, executor, tiles)) {
        return ErrorCode::OutOfMemory;
    }
    const SegmentKernel kernel = selectKernel();

    // Per-column range offsets, one row per tile row (+inf row when the
    // range term is off), so each kernel call covers a whole clipping regime.
    const std::int32_t offsetRows = ranged ? tiles.rows : 1;
    const std::span<float> offsets =
        scratch.allocate<float>(static_cast<std::size_t>(offsetRows) * static_cast<std::size_t>(w), 32);
    if (offsets.empty()) {
        return ErrorCode::OutOfMemory;
    }
    for (std::int32_t ty = 0; ty < offsetRows; ++ty) {
        float* o = offsets.data() + static_cast<std::size_t>(ty) * static_cast<std::size_t>(w);
        if (!ranged) {
            std::fill(o, o + w, std::numeric_limits<float>::infinity());
            continue;
        }
        const std::uint8_t* rr = tiles.range + static_cast<std::size_t>(ty) * static_cast<std::size_t>(tiles.cols);
        for (std::int32_t tx = 0; tx < tiles.cols; ++tx) {
            // Never closer to the mean than minContrast nor than half the
            // image's noise range: sensor noise in flat areas must not turn
            // into dark speckles.
            const float v = std::max({p.minContrast, tiles.noiseFloor,
                                      p.rangeFraction * static_cast<float>(rr[tx])});
            std::fill(o + tx * tiles.tile, o + std::min(w, (tx + 1) * tiles.tile), v);
        }
    }

    // Clipping regimes: x < r (window clipped left), r <= x < w - r, x >= w - r.
    const std::int32_t leftEnd = std::min(r, w);
    const std::int32_t rightBegin = std::max(leftEnd, w - r);

    parallelRanges(executor, h, grainRows(w), [&](std::int32_t y0, std::int32_t y1) noexcept {
        for (std::int32_t y = y0; y < y1; ++y) {
            const std::int32_t wy1 = std::max(0, y - r);
            const std::int32_t wy2 = std::min(h, y + r + 1);
            detail::BradleySegment seg;
            seg.src = src.row(y).data();
            seg.top = ii.row(wy1).data();
            seg.bottom = ii.row(wy2).data();
            seg.dst = dst.row(y).data();
            seg.radius = r;
            seg.width = w;
            seg.rows = static_cast<float>(wy2 - wy1);
            seg.scale = 1.0F - p.bias;
            seg.halfContrast = p.minContrast * 0.5F;
            seg.rangeOffset = offsets.data() + (ranged ? static_cast<std::size_t>(y / tiles.tile) * static_cast<std::size_t>(w) : 0U);
            const std::int32_t bounds[4] = {0, leftEnd, rightBegin, w};
            for (int k = 0; k < 3; ++k) {
                seg.xBegin = bounds[k];
                seg.xEnd = bounds[k + 1];
                if (seg.xBegin >= seg.xEnd) {
                    continue;
                }
                seg.loFixed = seg.xBegin - r < 0;
                seg.hiFixed = seg.xEnd - 1 + r + 1 > w;
                if (seg.loFixed && seg.hiFixed) {
                    detail::bradleySegmentScalar(seg); // window wider than the image
                } else {
                    kernel(seg);
                }
            }
        }
    });
    return Status::ok();
}

void binarizeSauvola(GrayView src, IntegralView ii, ImageView<const std::uint64_t> sq, MutableBinaryView dst,
                     std::int32_t window, const ThresholdParams& p) noexcept {
    const std::int32_t w = src.width();
    const std::int32_t h = src.height();
    const std::int32_t r = window / 2;
    const double k = static_cast<double>(p.sauvolaK);
    const double invR = 1.0 / static_cast<double>(p.sauvolaR);
    const double halfContrast = static_cast<double>(p.minContrast) * 0.5;
    for (std::int32_t y = 0; y < h; ++y) {
        const std::int32_t y1 = std::max(0, y - r);
        const std::int32_t y2 = std::min(h, y + r + 1);
        const std::uint32_t* top = ii.row(y1).data();
        const std::uint32_t* bottom = ii.row(y2).data();
        const std::uint64_t* sqTop = sq.row(y1).data();
        const std::uint64_t* sqBottom = sq.row(y2).data();
        const std::uint8_t* s = src.row(y).data();
        std::uint8_t* d = dst.row(y).data();
        for (std::int32_t x = 0; x < w; ++x) {
            const std::int32_t x1 = std::max(0, x - r);
            const std::int32_t x2 = std::min(w, x + r + 1);
            const double n = static_cast<double>(y2 - y1) * static_cast<double>(x2 - x1);
            const double sum = static_cast<double>(bottom[x2] - bottom[x1] - top[x2] + top[x1]);
            const double sumSq = static_cast<double>(sqBottom[x2] - sqBottom[x1] - sqTop[x2] + sqTop[x1]);
            const double mean = sum / n;
            const double var = std::max(0.0, sumSq / n - mean * mean);
            const double threshold = mean * (1.0 + k * (std::sqrt(var) * invR - 1.0));
            const double pv = static_cast<double>(s[x]);
            d[x] = (pv < threshold && mean - pv >= halfContrast) ? 1U : 0U;
        }
    }
}

} // namespace

AdaptiveThresholder::AdaptiveThresholder(const ThresholdParams& params, IParallelExecutor* executor) noexcept
    : params_(params), executor_(executor) {}
AdaptiveThresholder::~AdaptiveThresholder() = default;

std::int32_t AdaptiveThresholder::effectiveWindow(std::int32_t width, std::int32_t height) const noexcept {
    std::int32_t win = params_.windowSize;
    if (win <= 0) {
        // ~1/6 of the larger side: wide enough that a finder pattern's 3x3
        // centre is darker than its window mean at every scale the detector
        // targets, small enough to follow illumination gradients.
        win = std::max(width, height) / 6;
    }
    win = std::clamp(win, kMinWindow, kMaxWindow);
    if ((win & 1) == 0) {
        win = win == kMaxWindow ? win - 1 : win + 1;
    }
    return win;
}

Status AdaptiveThresholder::binarize(GrayView src, IntegralView integral, MutableBinaryView dst,
                                     ArenaAllocator& scratch) noexcept {
    if (src.empty() || dst.empty() || integral.empty() || !paramsValid(params_)) {
        return ErrorCode::InvalidArgument;
    }
    if (dst.width() != src.width() || dst.height() != src.height() || integral.width() != src.width() + 1 ||
        integral.height() != src.height() + 1) {
        return ErrorCode::InvalidArgument;
    }
    const std::int32_t window = effectiveWindow(src.width(), src.height());
    if (params_.method == ThresholdMethod::BradleyRoth) {
        return binarizeBradley(src, integral, dst, window, params_, scratch, executor_);
    }

    const ScopedArenaRewind rewind(scratch);
    const ImageView<std::uint64_t> sq = scratch.allocateImage<std::uint64_t>(src.width() + 1, src.height() + 1);
    if (sq.empty()) {
        return ErrorCode::OutOfMemory;
    }
    for (std::int32_t x = 0; x <= src.width(); ++x) {
        sq.at(x, 0) = 0;
    }
    for (std::int32_t y = 0; y < src.height(); ++y) {
        const std::uint8_t* s = src.row(y).data();
        const std::uint64_t* prev = sq.row(y).data();
        std::uint64_t* cur = sq.row(y + 1).data();
        cur[0] = 0;
        std::uint64_t run = 0;
        for (std::int32_t x = 0; x < src.width(); ++x) {
            const std::uint64_t v = s[x];
            run += v * v;
            cur[x + 1] = run + prev[x + 1];
        }
    }
    binarizeSauvola(src, integral, sq, dst, window, params_);
    return Status::ok();
}

} // namespace pmvision
