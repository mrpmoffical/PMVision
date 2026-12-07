// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/alignment_grid_refiner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "pmvision/decoding/qr_spec.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kMaxPoints = 49 + 3;

struct Correspondence {
    Point2f module{};
    Point2f residual{};
};

/// Degree-1 moving least squares at `p`: fits r(m) ~ a + B (m - p) with
/// Gaussian weights and returns a. Unlike a weighted mean, a local plane
/// reproduces linear trends exactly and extrapolates them to the symbol
/// border (outside the hull of the alignment patterns), which is where
/// radial lens distortion is largest. Falls back to the weighted mean when
/// the weighted points are (nearly) collinear.
[[nodiscard]] Point2f movingLeastSquares(const std::array<Correspondence, kMaxPoints>& pts, std::size_t count,
                                         Point2f p, float inv2s2) noexcept {
    double s0 = 0.0;
    double sx = 0.0;
    double sy = 0.0;
    double sxx = 0.0;
    double sxy = 0.0;
    double syy = 0.0;
    double rx0 = 0.0;
    double rxx = 0.0;
    double rxy = 0.0;
    double ry0 = 0.0;
    double ryx = 0.0;
    double ryy = 0.0;
    for (std::size_t k = 0; k < count; ++k) {
        const Point2f d = pts[k].module - p;
        const double w = std::exp(-static_cast<double>(d.squaredNorm() * inv2s2));
        const double dx = static_cast<double>(d.x);
        const double dy = static_cast<double>(d.y);
        const double ex = static_cast<double>(pts[k].residual.x);
        const double ey = static_cast<double>(pts[k].residual.y);
        s0 += w;
        sx += w * dx;
        sy += w * dy;
        sxx += w * dx * dx;
        sxy += w * dx * dy;
        syy += w * dy * dy;
        rx0 += w * ex;
        rxx += w * ex * dx;
        rxy += w * ex * dy;
        ry0 += w * ey;
        ryx += w * ey * dx;
        ryy += w * ey * dy;
    }
    if (s0 <= 1e-12) {
        return {};
    }
    // Normal matrix [[s0 sx sy] [sx sxx sxy] [sy sxy syy]]; the intercept is
    // the first component of its inverse applied to the right-hand sides.
    const double c00 = sxx * syy - sxy * sxy;
    const double c01 = -(sx * syy - sxy * sy);
    const double c02 = sx * sxy - sxx * sy;
    const double det = s0 * c00 + sx * c01 + sy * c02;
    // Relative conditioning check (scale-free).
    const double scale = s0 * (sxx + syy) * (sxx + syy) + 1e-300;
    if (std::abs(det) < 1e-6 * scale) {
        return {static_cast<float>(rx0 / s0), static_cast<float>(ry0 / s0)};
    }
    const double ax = (c00 * rx0 + c01 * rxx + c02 * rxy) / det;
    const double ay = (c00 * ry0 + c01 * ryx + c02 * ryy) / det;
    return {static_cast<float>(ax), static_cast<float>(ay)};
}

} // namespace

AlignmentGridRefiner::AlignmentGridRefiner(IAlignmentDetector& detector, const GridRefinerParams& params) noexcept
    : detector_(detector), params_(params) {}

Result<std::int32_t> AlignmentGridRefiner::refine(BinaryView binary, GrayView gray,
                                                  const GeometryObservation& observation, SamplingGrid& grid) noexcept {
    const std::int32_t version = observation.version;
    if (!isValidVersion(version) || grid.dimension() != dimensionForVersion(version)) {
        return ErrorCode::InvalidArgument;
    }
    if (version < 7) {
        return 0;
    }
    const std::int32_t dim = grid.dimension();
    const spec::AlignmentCoordinates coords = spec::alignmentCoordinates(version);
    std::array<Correspondence, kMaxPoints> pts{};
    std::size_t count = 0;
    std::int32_t found = 0;
    for (const std::int32_t cy : coords) {
        for (const std::int32_t cx : coords) {
            if (!spec::isAlignmentCenter(version, cx, cy)) {
                continue;
            }
            const Point2f m{static_cast<float>(cx) + 0.5F, static_cast<float>(cy) + 0.5F};
            const Point2f predicted = grid.map(m.x, m.y);
            const float moduleSize =
                0.5F * (distance(grid.map(m.x + 1.0F, m.y), predicted) + distance(grid.map(m.x, m.y + 1.0F), predicted));
            if (!(moduleSize > 0.5F) || !std::isfinite(moduleSize)) {
                continue;
            }
            const Result<AlignmentPattern> a =
                detector_.locate(binary, gray, predicted, moduleSize, params_.searchRadiusModules);
            if (!a) {
                continue;
            }
            const Point2f r = a->center - predicted;
            if (std::sqrt(r.squaredNorm()) > params_.maxResidualModules * moduleSize) {
                continue;
            }
            pts[count++] = Correspondence{m, r};
            ++found;
        }
    }
    if (found < params_.minPatterns) {
        return 0;
    }
    // Finder anchors (residual of the current map at the measured centres).
    const auto fdim = static_cast<float>(dim);
    const Point2f finderModules[3] = {{3.5F, 3.5F}, {fdim - 3.5F, 3.5F}, {3.5F, fdim - 3.5F}};
    const Point2f finderImage[3] = {observation.candidate.topLeft.center, observation.candidate.topRight.center,
                                    observation.candidate.bottomLeft.center};
    for (std::size_t i = 0; i < 3; ++i) {
        pts[count++] = Correspondence{finderModules[i], finderImage[i] - grid.map(finderModules[i].x, finderModules[i].y)};
    }

    // New lattice: same base, finer nodes; old correction carried over.
    const SamplingGrid old = grid;
    const std::int32_t nodes = std::clamp(dim / 8 + 2, std::max(old.latticeNodes(), 5), SamplingGrid::kMaxLatticeNodes);
    grid.reset(old.base(), dim, nodes);
    const float spacing = coords.size() > 1 ? static_cast<float>(coords[1] - coords[0]) : fdim;
    // sigma = 0.6 alignment spacings: about four patterns carry each node,
    // enough for the local plane, local enough to follow radial distortion.
    const float sigma = 0.6F * spacing;
    const float inv2s2 = 1.0F / (2.0F * sigma * sigma);
    for (std::int32_t j = 0; j < nodes; ++j) {
        for (std::int32_t i = 0; i < nodes; ++i) {
            const Point2f p = grid.nodeModulePosition(i, j);
            const Point2f oldCorrection = old.map(p.x, p.y) - old.base().map(p);
            const Point2f delta = movingLeastSquares(pts, count, p, inv2s2);
            grid.setCorrection(i, j, oldCorrection + delta);
        }
    }
    return found;
}

} // namespace pmvision
