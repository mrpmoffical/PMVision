// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/grid_module_sampler.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "pmvision/decoding/qr_types.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kCells = static_cast<std::size_t>(kMaxDimension) * static_cast<std::size_t>(kMaxDimension);
constexpr std::size_t kIntegralSide = static_cast<std::size_t>(kMaxDimension) + 1U;

/// Bilinear sample with pixel centres at integer coordinates; coordinates
/// are clamped to the image (callers track out-of-image positions).
[[nodiscard]] float bilinear(GrayView g, Point2f p) noexcept {
    const float maxX = static_cast<float>(g.width() - 1);
    const float maxY = static_cast<float>(g.height() - 1);
    const float x = std::clamp(p.x, 0.0F, maxX);
    const float y = std::clamp(p.y, 0.0F, maxY);
    const auto x0 = static_cast<std::int32_t>(x);
    const auto y0 = static_cast<std::int32_t>(y);
    const std::int32_t x1 = std::min(x0 + 1, g.width() - 1);
    const std::int32_t y1 = std::min(y0 + 1, g.height() - 1);
    const float fx = x - static_cast<float>(x0);
    const float fy = y - static_cast<float>(y0);
    const float a = static_cast<float>(g.at(x0, y0));
    const float b = static_cast<float>(g.at(x1, y0));
    const float c = static_cast<float>(g.at(x0, y1));
    const float d = static_cast<float>(g.at(x1, y1));
    const float top = a + (b - a) * fx;
    const float bottom = c + (d - c) * fx;
    return top + (bottom - top) * fy;
}

/// bilinear() for a point with 0 <= x < w-1 and 0 <= y < h-1: no clamping,
/// identical arithmetic (bit-identical result).
[[nodiscard]] inline float bilinearInterior(GrayView g, Point2f p) noexcept {
    const auto x0 = static_cast<std::int32_t>(p.x);
    const auto y0 = static_cast<std::int32_t>(p.y);
    const float fx = p.x - static_cast<float>(x0);
    const float fy = p.y - static_cast<float>(y0);
    const std::uint8_t* const r0 = g.row(y0).data() + x0;
    const std::uint8_t* const r1 = g.row(y0 + 1).data() + x0;
    const auto a = static_cast<float>(r0[0]);
    const auto b = static_cast<float>(r0[1]);
    const auto c = static_cast<float>(r1[0]);
    const auto d = static_cast<float>(r1[1]);
    const float top = a + (b - a) * fx;
    const float bottom = c + (d - c) * fx;
    return top + (bottom - top) * fy;
}

[[nodiscard]] bool insideImage(GrayView g, Point2f p) noexcept {
    return p.x >= -0.5F && p.y >= -0.5F && p.x <= static_cast<float>(g.width()) - 0.5F &&
           p.y <= static_cast<float>(g.height()) - 0.5F && std::isfinite(p.x) && std::isfinite(p.y);
}

struct OtsuResult {
    float threshold = 0.0F;
    float darkMean = 0.0F;
    float lightMean = 0.0F;
};

/// Otsu on a 256-bin histogram of module intensities.
[[nodiscard]] OtsuResult otsu(const std::array<std::uint32_t, 256>& hist) noexcept {
    double total = 0.0;
    double sumAll = 0.0;
    for (std::size_t i = 0; i < hist.size(); ++i) {
        total += static_cast<double>(hist[i]);
        sumAll += static_cast<double>(i) * static_cast<double>(hist[i]);
    }
    double wDark = 0.0;
    double sumDark = 0.0;
    double bestVar = -1.0;
    OtsuResult best{};
    for (std::size_t t = 0; t < hist.size() - 1U; ++t) {
        wDark += static_cast<double>(hist[t]);
        sumDark += static_cast<double>(t) * static_cast<double>(hist[t]);
        const double wLight = total - wDark;
        if (wDark <= 0.0 || wLight <= 0.0) {
            continue;
        }
        const double mDark = sumDark / wDark;
        const double mLight = (sumAll - sumDark) / wLight;
        const double between = wDark * wLight * (mLight - mDark) * (mLight - mDark);
        if (between > bestVar) {
            bestVar = between;
            best.darkMean = static_cast<float>(mDark);
            best.lightMean = static_cast<float>(mLight);
        }
    }
    // The between-class variance is flat across an empty gap of the
    // histogram (clean two-level signal); the midpoint of the class means is
    // the unbiased cut in that case and coincides with Otsu otherwise.
    best.threshold = 0.5F * (best.darkMean + best.lightMean);
    return best;
}

} // namespace

GridModuleSampler::GridModuleSampler(const GridSamplerParams& params)
    : params_(params),
      samples_(std::make_unique<float[]>(kCells)),
      integral_(std::make_unique<double[]>(kIntegralSide * kIntegralSide)),
      inside_(std::make_unique<std::uint8_t[]>(kCells)) {}

GridModuleSampler::~GridModuleSampler() = default;

Status GridModuleSampler::sample(GrayView gray, const SamplingGrid& grid, ModuleMatrix& out,
                                 std::span<std::uint8_t> confidence) noexcept {
    const std::int32_t dim = grid.dimension();
    if (gray.empty() || dim < dimensionForVersion(kMinVersion) || dim > kMaxDimension ||
        versionForDimension(dim) == 0) {
        return ErrorCode::InvalidArgument;
    }
    const bool wantConfidence = !confidence.empty();
    if (wantConfidence && confidence.size() < kCells) {
        return ErrorCode::InvalidArgument;
    }

    // 1. Five-tap module intensities. The map is evaluated once per module
    // corner ((dim + 1)^2 calls, two rows at a time); centre and tap axes of
    // each module follow from its four corners. For the bilinear correction
    // field this is exact; for the projective base the deviation of the
    // corner average from the mapped centre is second order in the module
    // size (< 0.01 px at the perspective this library accepts).
    const float off = params_.tapOffsetModules;
    const auto interiorMaxX = static_cast<float>(gray.width() - 1);
    const auto interiorMaxY = static_cast<float>(gray.height() - 1);
    std::array<std::uint32_t, 256> hist{};
    std::int32_t outside = 0;
    std::array<Point2f, static_cast<std::size_t>(kMaxDimension) + 1U> rowA{};
    std::array<Point2f, static_cast<std::size_t>(kMaxDimension) + 1U> rowB{};
    for (std::int32_t x = 0; x <= dim; ++x) {
        rowA[static_cast<std::size_t>(x)] = grid.map(static_cast<float>(x), 0.0F);
    }
    for (std::int32_t y = 0; y < dim; ++y) {
        for (std::int32_t x = 0; x <= dim; ++x) {
            rowB[static_cast<std::size_t>(x)] = grid.map(static_cast<float>(x), static_cast<float>(y + 1));
        }
        for (std::int32_t x = 0; x < dim; ++x) {
            const auto xi = static_cast<std::size_t>(x);
            const Point2f p00 = rowA[xi];
            const Point2f p10 = rowA[xi + 1U];
            const Point2f p01 = rowB[xi];
            const Point2f p11 = rowB[xi + 1U];
            const Point2f c = (p00 + p10 + p01 + p11) * 0.25F;
            const Point2f ex = ((p10 - p00) + (p11 - p01)) * (0.5F * off);
            const Point2f ey = ((p01 - p00) + (p11 - p10)) * (0.5F * off);
            const auto idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(kMaxDimension) + xi;
            const bool in = insideImage(gray, c);
            inside_[idx] = in ? 1U : 0U;
            if (!in) {
                ++outside;
                samples_[idx] = 0.0F;
                continue;
            }
            // The five taps span c +/- (|ex| + |ey|) per axis; interior
            // modules (nearly all) skip the per-tap clamping.
            const float rx = std::abs(ex.x) + std::abs(ey.x);
            const float ry = std::abs(ex.y) + std::abs(ey.y);
            float sum = 0.0F;
            if (c.x - rx >= 0.0F && c.x + rx < interiorMaxX && c.y - ry >= 0.0F && c.y + ry < interiorMaxY) {
                sum = bilinearInterior(gray, c) + bilinearInterior(gray, c - ex) + bilinearInterior(gray, c + ex) +
                      bilinearInterior(gray, c - ey) + bilinearInterior(gray, c + ey);
            } else {
                sum = bilinear(gray, c) + bilinear(gray, c - ex) + bilinear(gray, c + ex) + bilinear(gray, c - ey) +
                      bilinear(gray, c + ey);
            }
            const float mean = sum * 0.2F;
            samples_[idx] = mean;
            ++hist[static_cast<std::size_t>(std::clamp(static_cast<std::int32_t>(mean + 0.5F), 0, 255))];
        }
        rowA = rowB;
    }
    const std::int32_t cells = dim * dim;
    if (static_cast<float>(outside) > params_.maxOutsideFraction * static_cast<float>(cells)) {
        return ErrorCode::GeometryDegenerate;
    }

    // 2. Global Otsu split.
    const OtsuResult global = otsu(hist);
    const float contrast = global.lightMean - global.darkMean;
    if (!(contrast >= params_.minContrast)) {
        return ErrorCode::NotFound;
    }
    double globalSum = 0.0;
    std::int32_t globalCount = 0;

    // 3. Summed-area table of module intensities; out-of-image modules (at
    // most maxOutsideFraction) enter it with the global mean.
    for (std::int32_t y = 0; y < dim; ++y) {
        for (std::int32_t x = 0; x < dim; ++x) {
            const auto idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(kMaxDimension) +
                             static_cast<std::size_t>(x);
            if (inside_[idx] != 0U) {
                globalSum += static_cast<double>(samples_[idx]);
                ++globalCount;
            }
        }
    }
    const double globalMean = globalSum / static_cast<double>(std::max(globalCount, 1));
    const auto side = static_cast<std::size_t>(dim) + 1U;
    for (std::size_t x = 0; x < side; ++x) {
        integral_[x] = 0.0;
    }
    for (std::int32_t y = 0; y < dim; ++y) {
        double rowSum = 0.0;
        const auto yy = static_cast<std::size_t>(y) + 1U;
        integral_[yy * side] = 0.0;
        for (std::int32_t x = 0; x < dim; ++x) {
            const auto idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(kMaxDimension) +
                             static_cast<std::size_t>(x);
            rowSum += inside_[idx] != 0U ? static_cast<double>(samples_[idx]) : globalMean;
            const auto xx = static_cast<std::size_t>(x) + 1U;
            integral_[yy * side + xx] = integral_[(yy - 1U) * side + xx] + rowSum;
        }
    }

    // 4. Classify with the illumination-scaled threshold.
    std::int32_t window = params_.localWindowModules > 0 ? params_.localWindowModules : std::max(15, dim / 3);
    window = std::min(window | 1, dim);
    const std::int32_t half = window / 2;
    const auto threshold = static_cast<double>(global.threshold);
    const auto halfContrast = 0.5 * static_cast<double>(contrast);
    // gain = localMean / globalMean = localSum * gainScale (one division per
    // symbol instead of two per module).
    const double gainScale = globalMean > 0.0 ? 1.0 / (static_cast<double>(window * window) * globalMean) : 0.0;
    out.reset(dim);
    for (std::int32_t y = 0; y < dim; ++y) {
        const std::int32_t y0 = std::clamp(y - half, 0, dim - window);
        const auto r0 = static_cast<std::size_t>(y0);
        const auto r1 = static_cast<std::size_t>(y0 + window);
        for (std::int32_t x = 0; x < dim; ++x) {
            const std::int32_t x0 = std::clamp(x - half, 0, dim - window);
            const auto c0 = static_cast<std::size_t>(x0);
            const auto c1 = static_cast<std::size_t>(x0 + window);
            const double localSum =
                integral_[r1 * side + c1] - integral_[r0 * side + c1] - integral_[r1 * side + c0] + integral_[r0 * side + c0];
            const double gain = globalMean > 0.0 ? localSum * gainScale : 1.0;
            const double t = threshold * gain;
            const auto idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(kMaxDimension) +
                             static_cast<std::size_t>(x);
            const bool in = inside_[idx] != 0U;
            const double s = in ? static_cast<double>(samples_[idx]) : t;
            out.set(x, y, s < t);
            if (wantConfidence) {
                const double denom = std::max(halfContrast * gain, 1.0);
                const double conf = in ? std::abs(s - t) / denom * 255.0 : 0.0;
                confidence[idx] = static_cast<std::uint8_t>(std::clamp(conf, 0.0, 255.0));
            }
        }
    }
    lastContrast_ = contrast;
    return Status::ok();
}

} // namespace pmvision
