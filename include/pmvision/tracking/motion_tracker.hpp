// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/tracking/motion_types.hpp"

namespace pmvision {

/// Per-code kinematic tracker driving the Predictive ROI. The reference
/// implementation (Phase 5) is a constant-acceleration Kalman filter with
/// state [x, y, vx, vy, ax, ay] and time-variable dt from frame timestamps.
///
/// Lifecycle per frame:  predict(t)  ->  scan predicted ROI  ->
///   update(obs) on success  |  markMissed(t) on failure.
/// After TrackerParams::maxConsecutiveMisses misses isLocked() turns false and
/// the pipeline falls back to a full-frame pyramid scan immediately.
class PMVISION_API IMotionTracker {
public:
    virtual ~IMotionTracker();
    IMotionTracker(const IMotionTracker&) = delete;
    IMotionTracker& operator=(const IMotionTracker&) = delete;
    IMotionTracker(IMotionTracker&&) = delete;
    IMotionTracker& operator=(IMotionTracker&&) = delete;

    virtual void initialize(const TrackObservation& first) noexcept = 0;
    virtual void reset() noexcept = 0;

    /// Propagates the state to `timestampNs` and returns the ROI to scan
    /// first. Does not commit the propagation (idempotent for equal times).
    [[nodiscard]] virtual PredictedRoi predict(TimestampNs timestampNs, Size2i frameSize) noexcept = 0;
    virtual void update(const TrackObservation& observation) noexcept = 0;
    virtual void markMissed(TimestampNs timestampNs) noexcept = 0;

    [[nodiscard]] virtual TrackState state() const noexcept = 0;
    [[nodiscard]] virtual MotionEstimate motion() const noexcept = 0;
    [[nodiscard]] virtual bool isLocked() const noexcept = 0;
    [[nodiscard]] virtual const TrackerParams& params() const noexcept = 0;

protected:
    IMotionTracker() = default;
};

} // namespace pmvision
