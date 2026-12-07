// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "pmvision/core/types.hpp"
#include "pmvision/geometry/homography.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Non-linear module-space -> image-space sampling map:
///
///     p_img(u, v) = H(u, v) + D(u, v)
///
/// H is the projective base (exact for global shutter). D is a smooth
/// correction field stored on a coarse lattice of control nodes and
/// bilinearly interpolated; the shutter compensator fills it with the
/// rolling-shutter displacement (line-delay x velocity, re-solved per band)
/// and any residual lens distortion. With D == 0 the grid is a plain
/// homography. Trivially copyable; ~2.4 KB.
class PMVISION_API SamplingGrid {
public:
    static constexpr std::int32_t kMaxLatticeNodes = 17; ///< Per side: <= 16 cells.

    SamplingGrid() noexcept = default;

    /// `dimension` = modules per side (17 + 4 * version). `latticeNodes` in
    /// [2, kMaxLatticeNodes]; the correction field is zeroed.
    void reset(const Homography& base, std::int32_t dimension, std::int32_t latticeNodes) noexcept;

    [[nodiscard]] std::int32_t dimension() const noexcept { return dimension_; }
    [[nodiscard]] std::int32_t latticeNodes() const noexcept { return latticeNodes_; }
    [[nodiscard]] const Homography& base() const noexcept { return base_; }
    [[nodiscard]] bool hasCorrection() const noexcept { return hasCorrection_; }

    /// Module-space coordinate of lattice node (i, j).
    [[nodiscard]] Point2f nodeModulePosition(std::int32_t i, std::int32_t j) const noexcept;
    /// Sets the correction displacement (pixels) of node (i, j).
    void setCorrection(std::int32_t i, std::int32_t j, Point2f displacementPx) noexcept;
    [[nodiscard]] Point2f correction(std::int32_t i, std::int32_t j) const noexcept;

    /// Shifts the whole map by `offset` pixels (map' = map + offset); used to
    /// move a frame-space grid into the coordinates of a cropped region.
    void translate(Point2f offset) noexcept;

    /// Image position of module-space point (u, v); module centres are at
    /// (col + 0.5, row + 0.5).
    [[nodiscard]] Point2f map(float u, float v) const noexcept;
    [[nodiscard]] Point2f moduleCenter(std::int32_t col, std::int32_t row) const noexcept {
        return map(static_cast<float>(col) + 0.5F, static_cast<float>(row) + 0.5F);
    }

private:
    Homography base_{};
    std::array<Point2f, static_cast<std::size_t>(kMaxLatticeNodes * kMaxLatticeNodes)> correction_{};
    std::int32_t dimension_ = 0;
    std::int32_t latticeNodes_ = 2;
    float cellModules_ = 0.0F;
    bool hasCorrection_ = false;
};

} // namespace pmvision
