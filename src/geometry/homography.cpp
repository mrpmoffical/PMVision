// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/homography.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace pmvision {

namespace {

constexpr double kDegenerateEps = 1e-12;

[[nodiscard]] constexpr double d(float v) noexcept { return static_cast<double>(v); }

/// Twice the signed area of triangle (a, b, c).
[[nodiscard]] double triangleArea2(Point2f a, Point2f b, Point2f c) noexcept {
    return (d(b.x) - d(a.x)) * (d(c.y) - d(a.y)) - (d(b.y) - d(a.y)) * (d(c.x) - d(a.x));
}

/// True if any three of the four points are (numerically) collinear.
[[nodiscard]] bool hasCollinearTriple(const Point2f (&p)[4]) noexcept {
    double scale = 0.0;
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            const double dx = d(p[i].x) - d(p[j].x);
            const double dy = d(p[i].y) - d(p[j].y);
            scale = std::max(scale, dx * dx + dy * dy);
        }
    }
    if (!(scale > 0.0)) {
        return true;
    }
    const double eps = 1e-9 * scale;
    return std::abs(triangleArea2(p[0], p[1], p[2])) <= eps || std::abs(triangleArea2(p[0], p[1], p[3])) <= eps ||
           std::abs(triangleArea2(p[0], p[2], p[3])) <= eps || std::abs(triangleArea2(p[1], p[2], p[3])) <= eps;
}

/// Hartley normalisation: centroid to origin, mean distance sqrt(2).
[[nodiscard]] Mat3d normalisationTransform(const Point2f (&p)[4]) noexcept {
    double cx = 0.0;
    double cy = 0.0;
    for (const Point2f& q : p) {
        cx += d(q.x);
        cy += d(q.y);
    }
    cx /= 4.0;
    cy /= 4.0;
    double meanDist = 0.0;
    for (const Point2f& q : p) {
        meanDist += std::hypot(d(q.x) - cx, d(q.y) - cy);
    }
    meanDist /= 4.0;
    const double s = meanDist > 0.0 ? std::sqrt(2.0) / meanDist : 1.0;
    return Mat3d{s, 0.0, -s * cx, 0.0, s, -s * cy, 0.0, 0.0, 1.0};
}

[[nodiscard]] Point2f apply(const Mat3d& m, double x, double y) noexcept {
    const double w = m(2, 0) * x + m(2, 1) * y + m(2, 2);
    if (std::abs(w) < kDegenerateEps) {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        return {nan, nan};
    }
    return {static_cast<float>((m(0, 0) * x + m(0, 1) * y + m(0, 2)) / w),
            static_cast<float>((m(1, 0) * x + m(1, 1) * y + m(1, 2)) / w)};
}

[[nodiscard]] bool normaliseScale(Mat3d& m) noexcept {
    const double h22 = m(2, 2);
    if (std::abs(h22) < kDegenerateEps || !std::isfinite(h22)) {
        return false;
    }
    m *= 1.0 / h22;
    return true;
}

} // namespace

Result<Homography> Homography::fromCorrespondences(const Point2f (&src)[4], const Point2f (&dst)[4]) noexcept {
    if (hasCollinearTriple(src) || hasCollinearTriple(dst)) {
        return ErrorCode::GeometryDegenerate;
    }
    const Mat3d ts = normalisationTransform(src);
    const Mat3d td = normalisationTransform(dst);

    Matrix<double, 8, 8> a{};
    Matrix<double, 8, 1> b{};
    for (std::size_t i = 0; i < 4; ++i) {
        const Point2f s = apply(ts, d(src[i].x), d(src[i].y));
        const Point2f t = apply(td, d(dst[i].x), d(dst[i].y));
        const double x = d(s.x);
        const double y = d(s.y);
        const double u = d(t.x);
        const double v = d(t.y);
        const std::size_t r0 = 2 * i;
        const std::size_t r1 = r0 + 1;
        a(r0, 0) = x;  a(r0, 1) = y;  a(r0, 2) = 1.0;
        a(r0, 6) = -x * u;  a(r0, 7) = -y * u;
        b(r0, 0) = u;
        a(r1, 3) = x;  a(r1, 4) = y;  a(r1, 5) = 1.0;
        a(r1, 6) = -x * v;  a(r1, 7) = -y * v;
        b(r1, 0) = v;
    }
    Matrix<double, 8, 1> h{};
    if (!solveLinear(a, b, h, 1e-14)) {
        return ErrorCode::GeometryDegenerate;
    }
    const Mat3d hn{h(0, 0), h(1, 0), h(2, 0), h(3, 0), h(4, 0), h(5, 0), h(6, 0), h(7, 0), 1.0};
    Mat3d tdInv{};
    if (!invert(td, tdInv)) {
        return ErrorCode::GeometryDegenerate;
    }
    Mat3d full = tdInv * hn * ts;
    if (!normaliseScale(full)) {
        return ErrorCode::GeometryDegenerate;
    }
    const Homography result{full};
    if (result.isDegenerate()) {
        return ErrorCode::GeometryDegenerate;
    }
    return result;
}

namespace {

/// Hartley normalisation for an arbitrary point set.
[[nodiscard]] Mat3d normalisationTransform(std::span<const Point2f> p) noexcept {
    double cx = 0.0;
    double cy = 0.0;
    for (const Point2f& q : p) {
        cx += d(q.x);
        cy += d(q.y);
    }
    const auto n = static_cast<double>(p.size());
    cx /= n;
    cy /= n;
    double meanDist = 0.0;
    for (const Point2f& q : p) {
        meanDist += std::hypot(d(q.x) - cx, d(q.y) - cy);
    }
    meanDist /= n;
    const double s = meanDist > 0.0 ? std::sqrt(2.0) / meanDist : 1.0;
    return Mat3d{s, 0.0, -s * cx, 0.0, s, -s * cy, 0.0, 0.0, 1.0};
}

} // namespace

Result<Homography> Homography::fromLeastSquares(std::span<const Point2f> src, std::span<const Point2f> dst) noexcept {
    if (src.size() != dst.size() || src.size() < 4) {
        return ErrorCode::InvalidArgument;
    }
    const Mat3d ts = normalisationTransform(src);
    const Mat3d td = normalisationTransform(dst);
    // Normal equations A^T A h = A^T b accumulated row pair by row pair.
    Matrix<double, 8, 8> ata{};
    Matrix<double, 8, 1> atb{};
    for (std::size_t i = 0; i < src.size(); ++i) {
        const Point2f s = apply(ts, d(src[i].x), d(src[i].y));
        const Point2f t = apply(td, d(dst[i].x), d(dst[i].y));
        const double x = d(s.x);
        const double y = d(s.y);
        const double u = d(t.x);
        const double v = d(t.y);
        const std::array<double, 8> r0{x, y, 1.0, 0.0, 0.0, 0.0, -x * u, -y * u};
        const std::array<double, 8> r1{0.0, 0.0, 0.0, x, y, 1.0, -x * v, -y * v};
        for (std::size_t r = 0; r < 8; ++r) {
            for (std::size_t c = 0; c < 8; ++c) {
                ata(r, c) += r0[r] * r0[c] + r1[r] * r1[c];
            }
            atb(r, 0) += r0[r] * u + r1[r] * v;
        }
    }
    Matrix<double, 8, 1> h{};
    if (!solveLinear(ata, atb, h, 1e-14)) {
        return ErrorCode::GeometryDegenerate;
    }
    const Mat3d hn{h(0, 0), h(1, 0), h(2, 0), h(3, 0), h(4, 0), h(5, 0), h(6, 0), h(7, 0), 1.0};
    Mat3d tdInv{};
    if (!invert(td, tdInv)) {
        return ErrorCode::GeometryDegenerate;
    }
    Mat3d full = tdInv * hn * ts;
    if (!normaliseScale(full)) {
        return ErrorCode::GeometryDegenerate;
    }
    const Homography result{full};
    if (result.isDegenerate()) {
        return ErrorCode::GeometryDegenerate;
    }
    return result;
}

Result<Homography> Homography::fromSquareToQuad(float size, const Quad& quad) noexcept {
    if (!(size > 0.0F)) {
        return ErrorCode::InvalidArgument;
    }
    const Point2f square[4] = {{0.0F, 0.0F}, {size, 0.0F}, {size, size}, {0.0F, size}};
    const Point2f corners[4] = {quad.corners[0], quad.corners[1], quad.corners[2], quad.corners[3]};
    return fromCorrespondences(square, corners);
}

Point2f Homography::map(Point2f p) const noexcept { return apply(h_, d(p.x), d(p.y)); }

Result<Homography> Homography::inverse() const noexcept {
    Mat3d inv{};
    if (!invert(h_, inv)) {
        return ErrorCode::GeometryDegenerate;
    }
    if (!normaliseScale(inv)) {
        return ErrorCode::GeometryDegenerate;
    }
    return Homography{inv};
}

Homography Homography::compose(const Homography& other) const noexcept {
    Mat3d m = h_ * other.h_;
    if (!normaliseScale(m)) {
        return Homography{h_ * other.h_};
    }
    return Homography{m};
}

bool Homography::isDegenerate() const noexcept {
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            if (!std::isfinite(h_(r, c))) {
                return true;
            }
        }
    }
    double norm = 0.0;
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            norm = std::max(norm, std::abs(h_(r, c)));
        }
    }
    return std::abs(determinant(h_)) <= kDegenerateEps * norm * norm * norm;
}

} // namespace pmvision
