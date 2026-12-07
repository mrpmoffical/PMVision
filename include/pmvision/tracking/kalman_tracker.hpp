// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>

#include "pmvision/export.hpp"
#include "pmvision/tracking/motion_tracker.hpp"

namespace pmvision {

/// Constant-acceleration Kalman filter for one tracked code.
///
/// Position: two independent 3-state filters (x and y), state [p, v, a],
/// continuous white-jerk process noise q (TrackerParams::processNoiseJerk):
///
///     F = [1 dt dt^2/2; 0 1 dt; 0 0 1]
///     Q = q [dt^5/20 dt^4/8 dt^3/6; dt^4/8 dt^3/3 dt^2/2; dt^3/6 dt^2/2 dt]
///
/// dt comes from the observation timestamps (variable frame rate and
/// dropped frames are handled exactly). The same filter runs on the code's
/// orientation (unwrapped TL->TR angle) and on log(module size), giving the
/// angular velocity and scale rate that the rolling-shutter compensator
/// needs. Measurement noise is TrackerParams::measurementNoisePx divided by
/// the observation confidence; the angle and log-scale noise follow from it
/// through the code extent.
///
/// The predicted ROI is centred on the predicted position and has half-size
///     extent / 2 + roiSigmaMultiplier * sigma + roiMarginModules * moduleSize,
/// at least minRoiSizePx / 2, clipped to the frame. sigma is the propagated
/// position std-dev, so the ROI widens with every missed frame.
///
/// Not thread-safe; owned by the detection stage. Allocation-free.
class PMVISION_API KalmanMotionTracker final : public IMotionTracker {
public:
    explicit KalmanMotionTracker(const TrackerParams& params = {}) noexcept;
    ~KalmanMotionTracker() override;

    void initialize(const TrackObservation& first) noexcept override;
    void reset() noexcept override;
    [[nodiscard]] PredictedRoi predict(TimestampNs timestampNs, Size2i frameSize) noexcept override;
    void update(const TrackObservation& observation) noexcept override;
    void markMissed(TimestampNs timestampNs) noexcept override;
    [[nodiscard]] TrackState state() const noexcept override;
    [[nodiscard]] MotionEstimate motion() const noexcept override;
    [[nodiscard]] bool isLocked() const noexcept override { return initialized_ && locked_; }
    [[nodiscard]] const TrackerParams& params() const noexcept override { return params_; }

    /// Predicted position at `timestampNs` without committing (no ROI logic).
    [[nodiscard]] Point2f predictPosition(TimestampNs timestampNs) const noexcept;

    /// One 3-state constant-acceleration filter (public for unit tests).
    struct Axis {
        std::array<double, 3> x{};
        std::array<std::array<double, 3>, 3> p{};
        void init(double position, double positionVar, double velocityVar, double accelerationVar) noexcept;
        void propagate(double dt, double q) noexcept;
        void correct(double z, double r) noexcept;
    };

private:
    void propagateAll(double dt) noexcept;

    TrackerParams params_;
    Axis px_{};
    Axis py_{};
    Axis angle_{};
    Axis logScale_{};
    TimestampNs lastTimestampNs_ = 0;
    float moduleSize_ = 0.0F;
    float extentPx_ = 0.0F;
    std::uint32_t misses_ = 0;
    std::uint32_t age_ = 0;
    bool initialized_ = false;
    bool locked_ = false;
};

} // namespace pmvision
