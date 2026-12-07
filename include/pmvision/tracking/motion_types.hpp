// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/types.hpp"

namespace pmvision {

/// Kinematic state of a tracked code (image space, pixels and seconds).
struct MotionEstimate {
    Point2f velocityPxPerSec{};
    Point2f accelerationPxPerSec2{};
    float angularVelocityRadPerSec = 0.0F;
    float scaleRatePerSec = 0.0F;  ///< d(moduleSize)/dt / moduleSize (approach/recede).
    bool valid = false;
};

/// Measurement fed to the tracker after a successful detection.
struct TrackObservation {
    Quad corners{};
    Point2f center{};
    float moduleSize = 0.0F;
    TimestampNs timestampNs = 0;  ///< Capture time of the code centre (row-delay corrected).
    float confidence = 1.0F;      ///< Scales measurement noise (low = noisier).
};

struct TrackState {
    Point2f position{};
    Point2f velocity{};           ///< px / s
    Point2f acceleration{};       ///< px / s^2
    float positionStdDevPx = 0.0F;///< sqrt of mean positional variance.
    float moduleSize = 0.0F;
    float codeExtentPx = 0.0F;    ///< Diagonal of the last observed quad.
    TimestampNs timestampNs = 0;
    std::uint32_t consecutiveMisses = 0;
    std::uint32_t age = 0;        ///< Number of updates since initialisation.
    bool locked = false;
};

/// ROI to scan first in the next frame.
struct PredictedRoi {
    Rect roi{};
    Point2f center{};
    float searchRadiusPx = 0.0F;
    float confidence = 0.0F;
    bool valid = false;
};

struct TrackerParams {
    float processNoiseJerk = 2.0e6F;     ///< Continuous white-jerk spectral density (px^2/s^5).
    float measurementNoisePx = 1.5F;     ///< Std-dev of measured centre.
    float roiSigmaMultiplier = 3.0F;     ///< ROI half-size = extent/2 + k * sigma.
    float roiMarginModules = 6.0F;       ///< Quiet zone + safety margin.
    std::uint32_t maxConsecutiveMisses = 3; ///< Lock lost after this many misses.
    std::int32_t minRoiSizePx = 64;
    /// Prior std-dev of velocity / acceleration at track start.
    float initialVelocityStdPxPerSec = 3000.0F;
    float initialAccelerationStdPxPerSec2 = 2.0e4F;
    /// White-jerk densities of the orientation (rad^2/s^5) and log-scale
    /// (1/s^5) filters behind MotionEstimate::angularVelocity / scaleRate.
    float processNoiseAngular = 200.0F;
    float processNoiseScale = 50.0F;
};

} // namespace pmvision
