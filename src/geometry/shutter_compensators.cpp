// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/shutter_compensators.hpp"

#include <algorithm>
#include <cmath>

#include "pmvision/core/matrix.hpp"
#include "pmvision/decoding/qr_types.hpp"

namespace pmvision {

namespace {

constexpr double kNsToSeconds = 1e-9;

[[nodiscard]] Point2f symbolCentre(const GeometryObservation& o) noexcept {
    // Midpoint of the TR-BL diagonal: the symbol centre under an affine model.
    return (o.candidate.topRight.center + o.candidate.bottomLeft.center) * 0.5F;
}

/// Image velocity of point p (px/s): translation + rotation + scale rate about c.
[[nodiscard]] Point2f pointVelocity(const MotionEstimate& m, Point2f p, Point2f c) noexcept {
    const Point2f d = p - c;
    return m.velocityPxPerSec + Point2f{-d.y, d.x} * m.angularVelocityRadPerSec + d * m.scaleRatePerSec;
}

/// Displacement of p caused by its readout delay relative to refLine.
[[nodiscard]] Point2f readoutDisplacement(const ShutterModel& shutter, const MotionEstimate& m, Point2f p, Point2f c,
                                          float refLine) noexcept {
    const double dt = shutter.lineDelayNs() * (static_cast<double>(shutter.lineIndex(p)) - static_cast<double>(refLine)) * kNsToSeconds;
    const Point2f v = pointVelocity(m, p, c);
    return {static_cast<float>(static_cast<double>(v.x) * dt), static_cast<float>(static_cast<double>(v.y) * dt)};
}

[[nodiscard]] Result<Homography> anchorHomography(const SymbolAnchors& a) noexcept {
    return Homography::fromCorrespondences(a.module, a.image);
}

} // namespace

SymbolAnchors symbolAnchors(const GeometryObservation& o) noexcept {
    const auto dim = static_cast<float>(dimensionForVersion(o.version));
    SymbolAnchors a;
    a.module[0] = {3.5F, 3.5F};
    a.module[1] = {dim - 3.5F, 3.5F};
    a.module[2] = {3.5F, dim - 3.5F};
    a.image[0] = o.candidate.topLeft.center;
    a.image[1] = o.candidate.topRight.center;
    a.image[2] = o.candidate.bottomLeft.center;
    if (o.version >= 2 && o.alignment.found) {
        a.module[3] = {dim - 6.5F, dim - 6.5F};
        a.image[3] = o.alignment.center;
    } else if (o.cornersFound) {
        a.module[3] = {dim, dim};
        a.image[3] = o.corners.corners[2];
    } else {
        a.module[3] = {dim - 3.5F, dim - 3.5F};
        a.image[3] = a.image[1] + a.image[2] - a.image[0];
    }
    return a;
}

// ---------------------------------------------------------------------------
// Global
// ---------------------------------------------------------------------------

GlobalShutterCompensator::~GlobalShutterCompensator() = default;

Status GlobalShutterCompensator::buildGrid(const GeometryObservation& observation, const MotionEstimate& /*motion*/,
                                           const ShutterModel& /*shutter*/, SamplingGrid& out) noexcept {
    if (!isValidVersion(observation.version)) {
        return ErrorCode::InvalidArgument;
    }
    const Result<Homography> h = anchorHomography(symbolAnchors(observation));
    if (!h) {
        return h.status();
    }
    out.reset(*h, dimensionForVersion(observation.version), 2);
    return Status::ok();
}

Result<LineDelayObservation> GlobalShutterCompensator::estimateLineDelay(const GeometryObservation& /*observation*/,
                                                                         const MotionEstimate& /*motion*/,
                                                                         const ShutterModel& /*shutter*/) noexcept {
    return ErrorCode::NotFound;
}

// ---------------------------------------------------------------------------
// Rolling
// ---------------------------------------------------------------------------

RollingShutterCompensator::RollingShutterCompensator(const RollingShutterParams& params) noexcept : params_(params) {}
RollingShutterCompensator::~RollingShutterCompensator() = default;

Status RollingShutterCompensator::buildGrid(const GeometryObservation& observation, const MotionEstimate& motion,
                                            const ShutterModel& shutter, SamplingGrid& out) noexcept {
    if (!isValidVersion(observation.version)) {
        return ErrorCode::InvalidArgument;
    }
    if (!shutter.isRolling() || !motion.valid || shutter.lineDelayNs() <= 0.0) {
        return global_.buildGrid(observation, motion, shutter, out);
    }
    const Point2f c = symbolCentre(observation);
    const float refLine = shutter.lineIndex(c);

    // Anchors moved to the capture time of the symbol centre.
    SymbolAnchors a = symbolAnchors(observation);
    for (Point2f& p : a.image) {
        p = p - readoutDisplacement(shutter, motion, p, c, refLine);
    }
    const Result<Homography> h0 = anchorHomography(a);
    if (!h0) {
        return h0.status();
    }
    const std::int32_t dim = dimensionForVersion(observation.version);
    const std::int32_t nodes = params_.latticeNodes > 0
                                   ? std::clamp(params_.latticeNodes, 3, SamplingGrid::kMaxLatticeNodes)
                                   : std::clamp(dim / 10 + 3, 3, SamplingGrid::kMaxLatticeNodes);
    out.reset(*h0, dim, nodes);
    for (std::int32_t j = 0; j < nodes; ++j) {
        for (std::int32_t i = 0; i < nodes; ++i) {
            const Point2f m = out.nodeModulePosition(i, j);
            const Point2f q0 = h0->map(m);
            // The observed position q satisfies q = q0 + D(q): the readout line
            // depends on where the point is observed. Fixed-point iteration
            // converges because |v| * dt_row << 1 px per line.
            Point2f q = q0;
            for (int it = 0; it < 4; ++it) {
                q = q0 + readoutDisplacement(shutter, motion, q, c, refLine);
            }
            out.setCorrection(i, j, q - q0);
        }
    }
    return Status::ok();
}

Result<LineDelayObservation> RollingShutterCompensator::estimateLineDelay(const GeometryObservation& observation,
                                                                          const MotionEstimate& motion,
                                                                          const ShutterModel& shutter) noexcept {
    if (!isValidVersion(observation.version) || !motion.valid) {
        return ErrorCode::NotFound;
    }
    const SymbolAnchors a = symbolAnchors(observation);
    const std::size_t n = ((observation.version >= 2 && observation.alignment.found) || observation.cornersFound) ? 4 : 3;
    const Point2f c = symbolCentre(observation);
    const float refLine = shutter.lineIndex(c);

    // Unknowns (a, b, tx, ty, k): x = a mx - b my + tx + k wx,  y = b mx + a my + ty + k wy,
    // w = v(p) * (l(p) - l_ref) in px per ns of line delay.
    Matrix<double, 5, 5> ata{};
    Matrix<double, 5, 1> atb{};
    for (std::size_t i = 0; i < n; ++i) {
        const Point2f p = a.image[i];
        const Point2f m = a.module[i];
        const Point2f v = pointVelocity(motion, p, c);
        const double lines = static_cast<double>(shutter.lineIndex(p)) - static_cast<double>(refLine);
        const double wx = static_cast<double>(v.x) * lines * kNsToSeconds;
        const double wy = static_cast<double>(v.y) * lines * kNsToSeconds;
        const double mx = static_cast<double>(m.x);
        const double my = static_cast<double>(m.y);
        const double rx[5] = {mx, -my, 1.0, 0.0, wx};
        const double ry[5] = {my, mx, 0.0, 1.0, wy};
        for (std::size_t r = 0; r < 5; ++r) {
            for (std::size_t col = 0; col < 5; ++col) {
                ata(r, col) += rx[r] * rx[col] + ry[r] * ry[col];
            }
            atb(r, 0) += rx[r] * static_cast<double>(p.x) + ry[r] * static_cast<double>(p.y);
        }
    }
    Matrix<double, 5, 5> cov{};
    if (!invert(ata, cov)) {
        return ErrorCode::NotFound;
    }
    const Matrix<double, 5, 1> x = cov * atb;
    const double sigma = static_cast<double>(params_.anchorSigmaPx);
    const double varK = cov(4, 4) * sigma * sigma;
    if (!(varK > 0.0) || !std::isfinite(varK) || varK > params_.maxLineDelaySigmaNs * params_.maxLineDelaySigmaNs) {
        return ErrorCode::NotFound;
    }
    LineDelayObservation obs;
    obs.lineDelayNs = x(4, 0);
    obs.weight = std::min(1.0, 1.0e6 / varK);
    return obs;
}

} // namespace pmvision
