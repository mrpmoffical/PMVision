// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <span>

#include "pmvision/core/matrix.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Planar projective transform (3x3, h22 normalised to 1), double precision
/// internally. Maps module (code) space -> image space by convention.
class PMVISION_API Homography {
public:
    /// Identity transform.
    constexpr Homography() noexcept : h_(Mat3d::identity()) {}
    constexpr explicit Homography(const Mat3d& h) noexcept : h_(h) {}

    /// Exact 4-point DLT (8x8 linear system, partial pivoting).
    /// Returns GeometryDegenerate if three points are collinear.
    [[nodiscard]] static Result<Homography> fromCorrespondences(const Point2f (&src)[4],
                                                                const Point2f (&dst)[4]) noexcept;

    /// Least-squares DLT over n >= 4 correspondences (Hartley-normalised
    /// normal equations, h22 = 1). With n == 4 equals fromCorrespondences.
    /// Returns GeometryDegenerate if the points do not determine H.
    [[nodiscard]] static Result<Homography> fromLeastSquares(std::span<const Point2f> src,
                                                             std::span<const Point2f> dst) noexcept;

    /// Square [0,size]x[0,size] -> quad.
    [[nodiscard]] static Result<Homography> fromSquareToQuad(float size, const Quad& quad) noexcept;

    [[nodiscard]] Point2f map(Point2f p) const noexcept;
    [[nodiscard]] Result<Homography> inverse() const noexcept;
    /// this ∘ other (apply `other` first).
    [[nodiscard]] Homography compose(const Homography& other) const noexcept;

    [[nodiscard]] const Mat3d& matrix() const noexcept { return h_; }

    /// Projective transforms with |det| tiny or mapping to infinity inside the
    /// unit square are flagged degenerate.
    [[nodiscard]] bool isDegenerate() const noexcept;

private:
    Mat3d h_;
};

} // namespace pmvision
