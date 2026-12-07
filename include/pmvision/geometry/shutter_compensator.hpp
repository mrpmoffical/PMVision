// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/geometry/sampling_grid.hpp"
#include "pmvision/tracking/motion_types.hpp"

namespace pmvision {

/// Everything geometry knows about one candidate symbol in one frame.
struct GeometryObservation {
    QrCandidate candidate{};
    AlignmentPattern alignment{};   ///< found == false for version 1 or if not located.
    /// Outer symbol corners measured from the finder edges (TL, TR, BR, BL;
    /// SymbolEdgeLocator). Used as the fourth anchor when no alignment
    /// pattern is available.
    Quad corners{};
    bool cornersFound = false;
    std::int32_t version = 0;       ///< 1..40 (estimated or decoded from version info).
    TimestampNs frameT0 = 0;        ///< Readout start of the frame.
    Size2i frameSize{};
};

/// dt_row evidence extracted from finder-pattern shear vs. tracked velocity,
/// consumed by ShutterModel::observeLineDelay().
struct LineDelayObservation {
    double lineDelayNs = 0.0;
    double weight = 0.0;
};

/// Builds the row-delay-compensated sampling grid (Strategy:
/// GlobalShutterCompensator = plain homography, RollingShutterCompensator =
/// piecewise per-band solve using t(y) = t0 + dt_row * y and the motion
/// estimate).
class PMVISION_API IShutterCompensator {
public:
    virtual ~IShutterCompensator();
    IShutterCompensator(const IShutterCompensator&) = delete;
    IShutterCompensator& operator=(const IShutterCompensator&) = delete;
    IShutterCompensator(IShutterCompensator&&) = delete;
    IShutterCompensator& operator=(IShutterCompensator&&) = delete;

    [[nodiscard]] virtual Status buildGrid(const GeometryObservation& observation, const MotionEstimate& motion,
                                           const ShutterModel& shutter, SamplingGrid& out) noexcept = 0;

    /// Estimates dt_row from the deviation of the three finder centres (and
    /// alignment pattern) from a rigid projective layout, given the motion.
    /// Returns NotFound when motion is too small to be informative.
    [[nodiscard]] virtual Result<LineDelayObservation> estimateLineDelay(const GeometryObservation& observation,
                                                                         const MotionEstimate& motion,
                                                                         const ShutterModel& shutter) noexcept = 0;

protected:
    IShutterCompensator() = default;
};

} // namespace pmvision
