// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/geometry/sampling_grid.hpp"

#include <algorithm>
#include <cmath>

namespace pmvision {

namespace {
[[nodiscard]] std::size_t nodeIndex(std::int32_t i, std::int32_t j) noexcept {
    return static_cast<std::size_t>(j) * static_cast<std::size_t>(SamplingGrid::kMaxLatticeNodes) +
           static_cast<std::size_t>(i);
}
} // namespace

void SamplingGrid::reset(const Homography& base, std::int32_t dimension, std::int32_t latticeNodes) noexcept {
    base_ = base;
    dimension_ = dimension > 0 ? dimension : 0;
    latticeNodes_ = std::clamp(latticeNodes, 2, kMaxLatticeNodes);
    cellModules_ = static_cast<float>(dimension_) / static_cast<float>(latticeNodes_ - 1);
    correction_.fill(Point2f{});
    hasCorrection_ = false;
}

Point2f SamplingGrid::nodeModulePosition(std::int32_t i, std::int32_t j) const noexcept {
    return {static_cast<float>(i) * cellModules_, static_cast<float>(j) * cellModules_};
}

void SamplingGrid::setCorrection(std::int32_t i, std::int32_t j, Point2f displacementPx) noexcept {
    if (i < 0 || j < 0 || i >= latticeNodes_ || j >= latticeNodes_) {
        return;
    }
    correction_[nodeIndex(i, j)] = displacementPx;
    if (displacementPx.x != 0.0F || displacementPx.y != 0.0F) {
        hasCorrection_ = true;
    }
}

Point2f SamplingGrid::correction(std::int32_t i, std::int32_t j) const noexcept {
    if (i < 0 || j < 0 || i >= latticeNodes_ || j >= latticeNodes_) {
        return {};
    }
    return correction_[nodeIndex(i, j)];
}

void SamplingGrid::translate(Point2f offset) noexcept {
    const Mat3d t{1.0, 0.0, static_cast<double>(offset.x), 0.0, 1.0, static_cast<double>(offset.y), 0.0, 0.0, 1.0};
    base_ = Homography{t}.compose(base_);
}

Point2f SamplingGrid::map(float u, float v) const noexcept {
    const Point2f p = base_.map({u, v});
    if (!hasCorrection_ || !(cellModules_ > 0.0F)) {
        return p;
    }
    const float maxCell = static_cast<float>(latticeNodes_ - 1);
    const float gx = std::clamp(u / cellModules_, 0.0F, maxCell);
    const float gy = std::clamp(v / cellModules_, 0.0F, maxCell);
    const std::int32_t i0 = std::min(static_cast<std::int32_t>(gx), latticeNodes_ - 2);
    const std::int32_t j0 = std::min(static_cast<std::int32_t>(gy), latticeNodes_ - 2);
    const float fx = gx - static_cast<float>(i0);
    const float fy = gy - static_cast<float>(j0);

    const Point2f d00 = correction_[nodeIndex(i0, j0)];
    const Point2f d10 = correction_[nodeIndex(i0 + 1, j0)];
    const Point2f d01 = correction_[nodeIndex(i0, j0 + 1)];
    const Point2f d11 = correction_[nodeIndex(i0 + 1, j0 + 1)];
    const Point2f top = d00 * (1.0F - fx) + d10 * fx;
    const Point2f bottom = d01 * (1.0F - fx) + d11 * fx;
    return p + top * (1.0F - fy) + bottom * fy;
}

} // namespace pmvision
