// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <cmath>

#include "pmvision/core/matrix.hpp"
#include "pmvision/geometry/homography.hpp"
#include "pmvision/geometry/sampling_grid.hpp"

#include "test_framework.hpp"

using namespace pmvision;

namespace {
constexpr bool constexprSolveWorks() {
    const Matrix<double, 2, 2> a{2.0, 1.0, 1.0, 3.0};
    const Matrix<double, 2, 1> b{3.0, 5.0};
    Matrix<double, 2, 1> x{};
    if (!solveLinear(a, b, x)) {
        return false;
    }
    return detail::constexprAbs(x(0, 0) - 0.8) < 1e-12 && detail::constexprAbs(x(1, 0) - 1.4) < 1e-12;
}
static_assert(constexprSolveWorks(), "solveLinear must be usable at compile time");
static_assert(determinant(Mat3d::identity()) == 1.0);
} // namespace

QRV_TEST(Matrix, MultiplyTransposeInverse) {
    const Mat3d a{4.0, 7.0, 2.0, 3.0, 6.0, 1.0, 2.0, 5.0, 3.0};
    Mat3d inv{};
    QRV_REQUIRE(invert(a, inv));
    const Mat3d id = a * inv;
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            QRV_CHECK_NEAR(id(r, c), r == c ? 1.0 : 0.0, 1e-12);
        }
    }
    QRV_CHECK_EQ(a.transposed()(0, 1), 3.0);
    const Matrix<double, 2, 3> m{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
    const Matrix<double, 2, 2> mmT = m * m.transposed();
    QRV_CHECK_EQ(mmT(0, 0), 14.0);
    QRV_CHECK_EQ(mmT(0, 1), 32.0);
    QRV_CHECK_EQ(mmT(1, 1), 77.0);
}

QRV_TEST(Matrix, SingularDetected) {
    const Mat3d s{1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 0.0, 1.0, 1.0};
    Mat3d inv{};
    QRV_CHECK(!invert(s, inv));
}

QRV_TEST(Homography, FourPointRoundTrip) {
    const Point2f src[4] = {{0, 0}, {21, 0}, {21, 21}, {0, 21}};
    const Point2f dst[4] = {{102.5F, 80.0F}, {340.0F, 95.0F}, {330.0F, 320.0F}, {90.0F, 300.0F}};
    const auto h = Homography::fromCorrespondences(src, dst);
    QRV_REQUIRE(h.hasValue());
    for (int i = 0; i < 4; ++i) {
        const Point2f p = h->map(src[i]);
        QRV_CHECK_NEAR(p.x, dst[i].x, 1e-3);
        QRV_CHECK_NEAR(p.y, dst[i].y, 1e-3);
    }
    const auto inv = h->inverse();
    QRV_REQUIRE(inv.hasValue());
    const Point2f back = inv->map(h->map({10.5F, 7.25F}));
    QRV_CHECK_NEAR(back.x, 10.5, 1e-3);
    QRV_CHECK_NEAR(back.y, 7.25, 1e-3);
    const Homography id = h->compose(*inv);
    const Point2f q = id.map({3.0F, 4.0F});
    QRV_CHECK_NEAR(q.x, 3.0, 1e-3);
    QRV_CHECK_NEAR(q.y, 4.0, 1e-3);
}

QRV_TEST(Homography, CollinearRejected) {
    const Point2f src[4] = {{0, 0}, {1, 1}, {2, 2}, {0, 5}};
    const Point2f dst[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    QRV_CHECK(Homography::fromCorrespondences(src, dst).error() == ErrorCode::GeometryDegenerate);
}

QRV_TEST(SamplingGrid, PlainHomographyAndCorrection) {
    Quad quad;
    quad.corners[0] = {100, 100};
    quad.corners[1] = {310, 100};
    quad.corners[2] = {310, 310};
    quad.corners[3] = {100, 310};
    const auto h = Homography::fromSquareToQuad(21.0F, quad);
    QRV_REQUIRE(h.hasValue());
    SamplingGrid grid;
    grid.reset(*h, 21, 5);
    QRV_CHECK(!grid.hasCorrection());
    const Point2f c = grid.moduleCenter(0, 0);
    QRV_CHECK_NEAR(c.x, 105.0, 1e-3);
    QRV_CHECK_NEAR(c.y, 105.0, 1e-3);

    // Uniform shift on every node -> every sample shifts identically.
    for (std::int32_t j = 0; j < 5; ++j) {
        for (std::int32_t i = 0; i < 5; ++i) {
            grid.setCorrection(i, j, {2.0F, -1.0F});
        }
    }
    QRV_CHECK(grid.hasCorrection());
    const Point2f s = grid.moduleCenter(13, 7);
    QRV_CHECK_NEAR(s.x, 100.0 + 13.5 * 10.0 + 2.0, 1e-3);
    QRV_CHECK_NEAR(s.y, 100.0 + 7.5 * 10.0 - 1.0, 1e-3);

    // Row-dependent shear (rolling-shutter-like): bilinear interpolation along v.
    grid.reset(*h, 21, 2);
    grid.setCorrection(0, 1, {4.0F, 0.0F});
    grid.setCorrection(1, 1, {4.0F, 0.0F});
    const Point2f mid = grid.map(0.0F, 10.5F);
    QRV_CHECK_NEAR(mid.x, 100.0 + 2.0, 1e-3);
}
