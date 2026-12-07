// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/blur_analyzer.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <numbers>

#include "pmvision/core/parallel.hpp"

namespace pmvision {

namespace {

constexpr std::int32_t kMinRegion = 12;
constexpr float kMinContrast = 24.0F;
/// Projected gradients below this fraction of the contrast are always ignored.
constexpr double kNoiseFraction = 0.02;
/// ... and so are gradients below this multiple of the measured noise sigma.
constexpr double kNoiseSigmas = 3.0;
/// |gradient| histogram: bins of 1/kBinScale grey levels; the last bin is open.
constexpr double kBinScale = 4.0;
constexpr std::size_t kBins = 512;

struct Accum {
    double sumAbs = 0.0;
    double sumSq = 0.0;
};

/// |gradient| histogram (counts only). Bins are 1/kBinScale grey levels
/// wide, so Σ|g| and Σg² are taken from the bin centres: the error is at most
/// half a bin (0.125 grey levels) per sample, far below the edge gradients
/// that determine L, and it removes all floating-point accumulation from the
/// per-sample loop.
struct GradientHistogram {
    std::array<std::uint32_t, kBins> count{};
    std::uint64_t total = 0;

    [[nodiscard]] static double centre(std::size_t b) noexcept {
        return (static_cast<double>(b) + 0.5) / kBinScale;
    }

    /// Median |g| (bin resolution).
    [[nodiscard]] double median() const noexcept {
        const std::uint64_t half = total / 2U;
        std::uint64_t acc = 0;
        for (std::size_t b = 0; b < kBins; ++b) {
            acc += count[b];
            if (acc > half) {
                return centre(b);
            }
        }
        return static_cast<double>(kBins) / kBinScale;
    }

    /// Sums over all bins whose lower edge is at or above `threshold`.
    [[nodiscard]] Accum above(double threshold) const noexcept {
        Accum a;
        const auto first = std::min(static_cast<std::size_t>(std::ceil(threshold * kBinScale)), kBins - 1);
        for (std::size_t b = first; b < kBins; ++b) {
            const double c = centre(b);
            const auto n = static_cast<double>(count[b]);
            a.sumAbs += n * c;
            a.sumSq += n * c * c;
        }
        return a;
    }
};

/// Bin of a projected gradient; `g2` is twice the gradient (integer central
/// differences are not halved until here).
[[nodiscard]] inline std::size_t binOf(float g2) noexcept {
    const float a = std::fabs(g2) * static_cast<float>(kBinScale * 0.5);
    return a >= static_cast<float>(kBins - 1) ? kBins - 1 : static_cast<std::size_t>(a);
}

/// Above this many gradient samples the stride grows: the statistics need
/// tens of thousands of edge samples, not millions.
constexpr double kMaxSamples = 262144.0;

[[nodiscard]] double spreadLength(const Accum& a, double contrast) noexcept {
    if (a.sumSq <= 0.0) {
        return 0.0;
    }
    return contrast * a.sumAbs / a.sumSq;
}

[[nodiscard]] float normaliseAngle(double a) noexcept {
    double r = std::fmod(a, std::numbers::pi);
    if (r < 0.0) {
        r += std::numbers::pi;
    }
    return static_cast<float>(r);
}

} // namespace

BlurAnalyzer::BlurAnalyzer(const BlurParams& params, IParallelExecutor* executor) noexcept
    : params_(params), executor_(executor) {}
BlurAnalyzer::~BlurAnalyzer() = default;

BlurEstimate BlurAnalyzer::analyze(GrayView src, const Rect& roi, Point2f motionHint) noexcept {
    BlurEstimate est;
    // One-pixel margin for central differences.
    const Rect region = (roi.empty() ? src.bounds() : roi).intersect(Rect{1, 1, src.width() - 2, src.height() - 2});
    if (src.empty() || region.width < kMinRegion || region.height < kMinRegion) {
        return est;
    }
    const double area = static_cast<double>(region.width) * static_cast<double>(region.height);
    const std::int32_t stride =
        std::max(std::max(1, params_.sampleStride), static_cast<std::int32_t>(std::ceil(std::sqrt(area / kMaxSamples))));

    // Pass 1: edge contrast C. Global percentiles fail when the code covers
    // a small part of the region, so C is the 90th percentile of the
    // intensity range of 32x32 blocks that contain structure: blocks large
    // enough to hold both dark and light plateaus (finder cores survive
    // blur of several modules).
    constexpr std::int32_t kBlock = 32;
    std::array<std::uint32_t, 256> rangeHist{};
    std::uint32_t activeBlocks = 0;
    for (std::int32_t by = region.y; by < region.bottom(); by += kBlock) {
        const std::int32_t ey = std::min(by + kBlock, region.bottom());
        for (std::int32_t bx = region.x; bx < region.right(); bx += kBlock) {
            const std::int32_t ex = std::min(bx + kBlock, region.right());
            std::uint8_t lo = 255;
            std::uint8_t hi = 0;
            for (std::int32_t y = by; y < ey; y += stride) {
                const std::uint8_t* row = src.row(y).data();
                for (std::int32_t x = bx; x < ex; x += stride) {
                    lo = std::min(lo, row[x]);
                    hi = std::max(hi, row[x]);
                }
            }
            const auto range = static_cast<std::uint32_t>(hi - lo);
            if (static_cast<float>(range) >= kMinContrast) {
                ++rangeHist[range];
                ++activeBlocks;
            }
        }
    }
    if (activeBlocks == 0) {
        return est; // flat region: no measurable edges
    }
    const std::uint32_t target = activeBlocks - activeBlocks / 10U;
    std::uint32_t acc = 0;
    std::int32_t p90 = 0;
    for (std::int32_t v = 0; v < 256; ++v) {
        acc += rangeHist[static_cast<std::size_t>(v)];
        if (acc >= target) {
            p90 = v;
            break;
        }
    }
    const auto contrast = static_cast<float>(p90);

    // Pass 2: structure tensor (only when no motion hint is available).
    // Integer central differences d = 2g; exact int64 sums.
    double axis = 0.0;
    const float hintNorm = motionHint.norm();
    const std::int32_t rowsTotal = (region.height + stride - 1) / stride;
    // A sample (central differences, tensor or histogram update) costs about
    // four times a thresholded pixel, so a quarter of the pixel grain.
    const std::int32_t sampleGrain = std::max(1, grainRows(region.width / stride) / 4);
    if (hintNorm > 1e-3F) {
        axis = std::atan2(static_cast<double>(motionHint.y), static_cast<double>(motionHint.x));
    } else {
        std::atomic<std::int64_t> sxx{0};
        std::atomic<std::int64_t> syy{0};
        std::atomic<std::int64_t> sxy{0};
        parallelRanges(executor_, rowsTotal, sampleGrain, [&](std::int32_t r0, std::int32_t r1) noexcept {
            std::int64_t jxx = 0;
            std::int64_t jyy = 0;
            std::int64_t jxy = 0;
            for (std::int32_t ri = r0; ri < r1; ++ri) {
                const std::int32_t y = region.y + ri * stride;
                const std::uint8_t* up = src.row(y - 1).data();
                const std::uint8_t* row = src.row(y).data();
                const std::uint8_t* down = src.row(y + 1).data();
                for (std::int32_t x = region.x; x < region.right(); x += stride) {
                    const std::int32_t dx = static_cast<std::int32_t>(row[x + 1]) - static_cast<std::int32_t>(row[x - 1]);
                    const std::int32_t dy = static_cast<std::int32_t>(down[x]) - static_cast<std::int32_t>(up[x]);
                    jxx += dx * dx;
                    jyy += dy * dy;
                    jxy += dx * dy;
                }
            }
            sxx.fetch_add(jxx, std::memory_order_relaxed);
            syy.fetch_add(jyy, std::memory_order_relaxed);
            sxy.fetch_add(jxy, std::memory_order_relaxed);
        });
        // Major eigenvector = dominant gradient direction; motion blur
        // removes gradient energy along the motion, so the motion axis is
        // the minor eigenvector (perpendicular).
        const double major = 0.5 * std::atan2(2.0 * static_cast<double>(sxy.load()),
                                              static_cast<double>(sxx.load()) - static_cast<double>(syy.load()));
        axis = major + 0.5 * std::numbers::pi;
    }
    const auto ca = static_cast<float>(std::cos(axis));
    const auto sa = static_cast<float>(std::sin(axis));

    // Pass 3: edge-spread length along and across the motion axis.
    // Sensor noise in large flat areas would otherwise dominate the sums and
    // inflate L, so gradients are gated by max(2 % of C, 3 sigma). Sigma
    // comes from the median |gradient| across the motion axis: that direction
    // is not smeared, so most samples sit on plateaus and the median measures
    // noise (median |N(0, s)| = 0.6745 s).
    std::array<std::atomic<std::uint32_t>, kBins> alongShared{};
    std::array<std::atomic<std::uint32_t>, kBins> acrossShared{};
    std::atomic<std::uint64_t> samples{0};
    parallelRanges(executor_, rowsTotal, sampleGrain, [&](std::int32_t r0, std::int32_t r1) noexcept {
        std::array<std::uint32_t, kBins> along{};
        std::array<std::uint32_t, kBins> across{};
        std::uint64_t n = 0;
        for (std::int32_t ri = r0; ri < r1; ++ri) {
            const std::int32_t y = region.y + ri * stride;
            const std::uint8_t* up = src.row(y - 1).data();
            const std::uint8_t* row = src.row(y).data();
            const std::uint8_t* down = src.row(y + 1).data();
            for (std::int32_t x = region.x; x < region.right(); x += stride) {
                const auto dx = static_cast<float>(static_cast<std::int32_t>(row[x + 1]) - static_cast<std::int32_t>(row[x - 1]));
                const auto dy = static_cast<float>(static_cast<std::int32_t>(down[x]) - static_cast<std::int32_t>(up[x]));
                ++along[binOf(dx * ca + dy * sa)];
                ++across[binOf(dy * ca - dx * sa)];
                ++n;
            }
        }
        for (std::size_t b = 0; b < kBins; ++b) {
            if (along[b] != 0) {
                alongShared[b].fetch_add(along[b], std::memory_order_relaxed);
            }
            if (across[b] != 0) {
                acrossShared[b].fetch_add(across[b], std::memory_order_relaxed);
            }
        }
        samples.fetch_add(n, std::memory_order_relaxed);
    });
    GradientHistogram alongHist;
    GradientHistogram acrossHist;
    for (std::size_t b = 0; b < kBins; ++b) {
        alongHist.count[b] = alongShared[b].load(std::memory_order_relaxed);
        acrossHist.count[b] = acrossShared[b].load(std::memory_order_relaxed);
    }
    alongHist.total = samples.load(std::memory_order_relaxed);
    acrossHist.total = alongHist.total;
    const double noiseSigma = acrossHist.median() / 0.6745;
    const double gate = std::max(kNoiseFraction * static_cast<double>(contrast), kNoiseSigmas * noiseSigma);
    const Accum along = alongHist.above(gate);
    const Accum across = acrossHist.above(gate);
    const double lAlong = spreadLength(along, static_cast<double>(contrast));
    const double lAcross = spreadLength(across, static_cast<double>(contrast));
    if (lAlong <= 0.0 || lAcross <= 0.0) {
        return est;
    }
    est.angleRad = normaliseAngle(axis);
    // Kernel widths compose like standard deviations (variances add under
    // convolution), so the motion component is the quadrature difference.
    est.lengthPx = static_cast<float>(std::sqrt(std::max(0.0, lAlong * lAlong - lAcross * lAcross)));
    est.anisotropy = static_cast<float>(lAlong / lAcross);
    // A perfectly sharp step measures L = 2 with central differences.
    est.sharpness = static_cast<float>(std::clamp(2.0 / lAlong, 0.0, 1.0));
    est.exceedsThreshold = est.lengthPx >= params_.minLengthPx && est.lengthPx <= params_.maxLengthPx &&
                           est.sharpness <= params_.sharpnessThreshold;
    return est;
}

} // namespace pmvision
