// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/symbol_edge_locator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "pmvision/decoding/qr_types.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kMaxEdgePoints = 64;
constexpr std::int32_t kProfileSteps = 41;

struct EdgePoints {
    std::array<Point2f, kMaxEdgePoints> p{};
    std::size_t n = 0;
    void add(Point2f q) noexcept {
        if (n < p.size()) {
            p[n++] = q;
        }
    }
};

/// Line  n . x = c  with unit normal n.
struct Line {
    Point2f n{};
    float c = 0.0F;
};

/// Affine module -> image model through the three finder centres.
struct Affine {
    Point2f tl{};
    Point2f u{};
    Point2f v{};
    [[nodiscard]] Point2f map(float mu, float mv) const noexcept { return tl + u * (mu - 3.5F) + v * (mv - 3.5F); }
};

[[nodiscard]] bool sampleBilinear(GrayView g, Point2f p, float& out) noexcept {
    if (!(p.x >= 0.0F && p.y >= 0.0F && p.x <= static_cast<float>(g.width() - 1) &&
          p.y <= static_cast<float>(g.height() - 1))) {
        return false;
    }
    const auto x0 = static_cast<std::int32_t>(p.x);
    const auto y0 = static_cast<std::int32_t>(p.y);
    const std::int32_t x1 = std::min(x0 + 1, g.width() - 1);
    const std::int32_t y1 = std::min(y0 + 1, g.height() - 1);
    const float fx = p.x - static_cast<float>(x0);
    const float fy = p.y - static_cast<float>(y0);
    const float a = static_cast<float>(g.at(x0, y0));
    const float b = static_cast<float>(g.at(x1, y0));
    const float c = static_cast<float>(g.at(x0, y1));
    const float d = static_cast<float>(g.at(x1, y1));
    const float top = a + (b - a) * fx;
    out = top + (c + (d - c) * fx - top) * fy;
    return true;
}

/// Measures the dark -> light transition crossing `base` along `outward`
/// (image vector of one module). The finder's outer ring is dark on the
/// inside and the quiet zone light on the outside, so the edge is the
/// largest intensity rise in the window; its position is the half-level
/// crossing between the ring and quiet-zone levels.
[[nodiscard]] bool measureEdge(GrayView g, Point2f base, Point2f outward, float window, float minStep,
                               Point2f& edge) noexcept {
    std::array<float, kProfileSteps> prof{};
    const float step = 2.0F * window / static_cast<float>(kProfileSteps - 1);
    for (std::int32_t i = 0; i < kProfileSteps; ++i) {
        const float t = -window + step * static_cast<float>(i);
        if (!sampleBilinear(g, base + outward * t, prof[static_cast<std::size_t>(i)])) {
            return false;
        }
    }
    // Largest rise over ~0.3 module.
    const auto span = std::max<std::int32_t>(1, static_cast<std::int32_t>(std::lround(0.3F / step)));
    std::int32_t best = -1;
    float bestRise = 0.0F;
    for (std::int32_t i = 0; i + span < kProfileSteps; ++i) {
        const float rise = prof[static_cast<std::size_t>(i + span)] - prof[static_cast<std::size_t>(i)];
        if (rise > bestRise) {
            bestRise = rise;
            best = i;
        }
    }
    if (best < 0) {
        return false;
    }
    // Plateau levels half a module inside and outside the steepest rise.
    const auto half = static_cast<std::int32_t>(std::lround(0.5F / step));
    const std::int32_t centre = best + span / 2;
    const std::int32_t in = std::max(0, centre - half);
    const std::int32_t out = std::min(kProfileSteps - 1, centre + half);
    const float dark = prof[static_cast<std::size_t>(in)];
    const float light = prof[static_cast<std::size_t>(out)];
    if (light - dark < minStep) {
        return false;
    }
    const float mid = 0.5F * (dark + light);
    for (std::int32_t i = in; i < out; ++i) {
        const float a = prof[static_cast<std::size_t>(i)];
        const float b = prof[static_cast<std::size_t>(i + 1)];
        if (a <= mid && b > mid) {
            const float f = (mid - a) / (b - a);
            const float t = -window + step * (static_cast<float>(i) + f);
            edge = base + outward * t;
            return true;
        }
    }
    return false;
}

/// Total-least-squares line through points [0, n).
[[nodiscard]] bool fitLine(const EdgePoints& pts, Line& line) noexcept {
    if (pts.n < 4) {
        return false;
    }
    double mx = 0.0;
    double my = 0.0;
    for (std::size_t i = 0; i < pts.n; ++i) {
        mx += static_cast<double>(pts.p[i].x);
        my += static_cast<double>(pts.p[i].y);
    }
    mx /= static_cast<double>(pts.n);
    my /= static_cast<double>(pts.n);
    double sxx = 0.0;
    double syy = 0.0;
    double sxy = 0.0;
    for (std::size_t i = 0; i < pts.n; ++i) {
        const double dx = static_cast<double>(pts.p[i].x) - mx;
        const double dy = static_cast<double>(pts.p[i].y) - my;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    // Normal = eigenvector of the smallest eigenvalue of the scatter matrix.
    const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy); // direction of the line
    const double nx = -std::sin(theta);
    const double ny = std::cos(theta);
    line.n = {static_cast<float>(nx), static_cast<float>(ny)};
    line.c = static_cast<float>(nx * mx + ny * my);
    return true;
}

[[nodiscard]] bool robustFit(EdgePoints& pts, float maxResidualPx, Line& line) noexcept {
    if (!fitLine(pts, line)) {
        return false;
    }
    EdgePoints kept;
    for (std::size_t i = 0; i < pts.n; ++i) {
        if (std::abs(line.n.dot(pts.p[i]) - line.c) <= maxResidualPx) {
            kept.add(pts.p[i]);
        }
    }
    if (kept.n < 4 || kept.n * 3 < pts.n * 2) {
        return false;
    }
    pts = kept;
    return fitLine(pts, line);
}

[[nodiscard]] bool intersect(const Line& a, const Line& b, Point2f& p) noexcept {
    const float det = a.n.x * b.n.y - a.n.y * b.n.x;
    if (std::abs(det) < 1e-3F) {
        return false;
    }
    p = {(a.c * b.n.y - a.n.y * b.c) / det, (a.n.x * b.c - a.c * b.n.x) / det};
    return true;
}

} // namespace

SymbolEdgeLocator::SymbolEdgeLocator(const EdgeLocatorParams& params) noexcept : params_(params) {}

Result<Quad> SymbolEdgeLocator::locate(GrayView gray, const QrCandidate& c, std::int32_t version) const noexcept {
    if (gray.empty() || !isValidVersion(version)) {
        return ErrorCode::InvalidArgument;
    }
    const auto dim = static_cast<float>(dimensionForVersion(version));
    const float span = dim - 7.0F;
    Affine a;
    a.tl = c.topLeft.center;
    a.u = (c.topRight.center - c.topLeft.center) * (1.0F / span);
    a.v = (c.bottomLeft.center - c.topLeft.center) * (1.0F / span);
    if (a.u.cross(a.v) <= 0.0F) {
        return ErrorCode::GeometryDegenerate;
    }

    const std::int32_t samples = std::clamp(params_.samplesPerSide, 4, 24);
    // Sample along the inner 6 of the 7 modules (corners are rounded by blur).
    auto along = [&](std::int32_t i) noexcept {
        return 0.5F + 6.0F * static_cast<float>(i) / static_cast<float>(samples - 1);
    };

    // Side of a finder: origin (module), direction along the side, outward
    // normal (module space).
    struct Side {
        float ox;
        float oy;
        float ax;
        float ay;
        float nx;
        float ny;
    };
    EdgePoints top;
    EdgePoints left;
    EdgePoints right;
    EdgePoints bottom;
    auto collect = [&](const Side& s, EdgePoints& out) noexcept {
        for (std::int32_t i = 0; i < samples; ++i) {
            const float t = along(i);
            const Point2f base = a.map(s.ox + s.ax * t, s.oy + s.ay * t);
            const Point2f outward = a.u * s.nx + a.v * s.ny;
            Point2f e{};
            if (measureEdge(gray, base, outward, params_.searchModules, params_.minStep, e)) {
                out.add(e);
            }
        }
    };
    const float d = dim;
    collect({0.0F, 0.0F, 1.0F, 0.0F, 0.0F, -1.0F}, top);        // TL finder, top
    collect({d - 7.0F, 0.0F, 1.0F, 0.0F, 0.0F, -1.0F}, top);    // TR finder, top
    collect({0.0F, 0.0F, 0.0F, 1.0F, -1.0F, 0.0F}, left);       // TL finder, left
    collect({0.0F, d - 7.0F, 0.0F, 1.0F, -1.0F, 0.0F}, left);   // BL finder, left
    collect({d, 0.0F, 0.0F, 1.0F, 1.0F, 0.0F}, right);          // TR finder, right
    collect({0.0F, d, 1.0F, 0.0F, 0.0F, 1.0F}, bottom);         // BL finder, bottom

    const float modulePx = 0.5F * (a.u.norm() + a.v.norm());
    const float maxRes = params_.maxResidualModules * modulePx;
    Line lt;
    Line ll;
    Line lr;
    Line lb;
    if (!robustFit(top, maxRes, lt) || !robustFit(left, maxRes, ll) || !robustFit(right, maxRes, lr) ||
        !robustFit(bottom, maxRes, lb)) {
        return ErrorCode::NotFound;
    }
    Quad q;
    if (!intersect(lt, ll, q.corners[0]) || !intersect(lt, lr, q.corners[1]) || !intersect(lr, lb, q.corners[2]) ||
        !intersect(ll, lb, q.corners[3])) {
        return ErrorCode::GeometryDegenerate;
    }
    // Plausibility: the measured corners stay near the affine prediction (a
    // strong perspective moves the bottom-right corner by a fraction of the
    // symbol size only) and the quad is convex with consistent orientation.
    const Point2f predicted[4] = {a.map(0.0F, 0.0F), a.map(d, 0.0F), a.map(d, d), a.map(0.0F, d)};
    const float tolerance = 0.25F * d * modulePx;
    for (std::size_t i = 0; i < 4; ++i) {
        if (!(distance(q.corners[i], predicted[i]) < tolerance)) {
            return ErrorCode::GeometryDegenerate;
        }
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const Point2f e0 = q.corners[(i + 1) % 4] - q.corners[i];
        const Point2f e1 = q.corners[(i + 2) % 4] - q.corners[(i + 1) % 4];
        if (e0.cross(e1) <= 0.0F) {
            return ErrorCode::GeometryDegenerate;
        }
    }
    return q;
}

} // namespace pmvision
