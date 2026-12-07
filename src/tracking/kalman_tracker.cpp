// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/tracking/kalman_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace pmvision {

namespace {

constexpr double kNsToSeconds = 1e-9;

[[nodiscard]] double wrapAngle(double a) noexcept {
    while (a > std::numbers::pi) {
        a -= 2.0 * std::numbers::pi;
    }
    while (a < -std::numbers::pi) {
        a += 2.0 * std::numbers::pi;
    }
    return a;
}

[[nodiscard]] float quadExtent(const Quad& q) noexcept {
    return std::max(distance(q.corners[0], q.corners[2]), distance(q.corners[1], q.corners[3]));
}

[[nodiscard]] double quadAngle(const TrackObservation& o) noexcept {
    const Point2f d = o.corners.corners[1] - o.corners.corners[0];
    return std::atan2(static_cast<double>(d.y), static_cast<double>(d.x));
}

} // namespace

// ---------------------------------------------------------------------------
// Axis
// ---------------------------------------------------------------------------

void KalmanMotionTracker::Axis::init(double position, double positionVar, double velocityVar,
                                     double accelerationVar) noexcept {
    x = {position, 0.0, 0.0};
    p = {};
    p[0][0] = positionVar;
    p[1][1] = velocityVar;
    p[2][2] = accelerationVar;
}

void KalmanMotionTracker::Axis::propagate(double dt, double q) noexcept {
    if (!(dt > 0.0)) {
        return;
    }
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double f[3][3] = {{1.0, dt, 0.5 * dt2}, {0.0, 1.0, dt}, {0.0, 0.0, 1.0}};
    x = {x[0] + dt * x[1] + 0.5 * dt2 * x[2], x[1] + dt * x[2], x[2]};
    // P = F P F^T + Q
    double fp[3][3]{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += f[i][k] * p[static_cast<std::size_t>(k)][static_cast<std::size_t>(j)];
            }
            fp[i][j] = s;
        }
    }
    const double qm[3][3] = {{dt3 * dt2 / 20.0, dt2 * dt2 / 8.0, dt3 / 6.0},
                             {dt2 * dt2 / 8.0, dt3 / 3.0, dt2 / 2.0},
                             {dt3 / 6.0, dt2 / 2.0, dt}};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            double s = 0.0;
            for (int k = 0; k < 3; ++k) {
                s += fp[i][k] * f[j][k];
            }
            p[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = s + q * qm[i][j];
        }
    }
}

void KalmanMotionTracker::Axis::correct(double z, double r) noexcept {
    const double s = p[0][0] + r;
    if (!(s > 0.0)) {
        return;
    }
    const double k[3] = {p[0][0] / s, p[1][0] / s, p[2][0] / s};
    const double innovation = z - x[0];
    for (std::size_t i = 0; i < 3; ++i) {
        x[i] += k[i] * innovation;
    }
    // Joseph-free form is adequate here (scalar update, well-conditioned);
    // symmetry is restored explicitly.
    const std::array<double, 3> row0 = p[0];
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            p[i][j] -= k[i] * row0[j];
        }
    }
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = i + 1; j < 3; ++j) {
            const double m = 0.5 * (p[i][j] + p[j][i]);
            p[i][j] = m;
            p[j][i] = m;
        }
    }
}

// ---------------------------------------------------------------------------
// Tracker
// ---------------------------------------------------------------------------

KalmanMotionTracker::KalmanMotionTracker(const TrackerParams& params) noexcept : params_(params) {}
KalmanMotionTracker::~KalmanMotionTracker() = default;

void KalmanMotionTracker::initialize(const TrackObservation& first) noexcept {
    const double conf = std::clamp(static_cast<double>(first.confidence), 0.05, 1.0);
    const double sigma = static_cast<double>(params_.measurementNoisePx) / conf;
    const double r = sigma * sigma;
    const double vv = static_cast<double>(params_.initialVelocityStdPxPerSec) *
                      static_cast<double>(params_.initialVelocityStdPxPerSec);
    const double aa = static_cast<double>(params_.initialAccelerationStdPxPerSec2) *
                      static_cast<double>(params_.initialAccelerationStdPxPerSec2);
    px_.init(static_cast<double>(first.center.x), r, vv, aa);
    py_.init(static_cast<double>(first.center.y), r, vv, aa);
    extentPx_ = std::max(quadExtent(first.corners), 1.0F);
    moduleSize_ = first.moduleSize;
    const double rel = sigma / static_cast<double>(extentPx_);
    angle_.init(quadAngle(first), rel * rel, 4.0 * 4.0, 50.0 * 50.0);
    logScale_.init(std::log(std::max(static_cast<double>(first.moduleSize), 1e-3)), rel * rel, 2.0 * 2.0,
                   20.0 * 20.0);
    lastTimestampNs_ = first.timestampNs;
    misses_ = 0;
    age_ = 1;
    initialized_ = true;
    locked_ = true;
}

void KalmanMotionTracker::reset() noexcept {
    initialized_ = false;
    locked_ = false;
    misses_ = 0;
    age_ = 0;
}

void KalmanMotionTracker::propagateAll(double dt) noexcept {
    px_.propagate(dt, static_cast<double>(params_.processNoiseJerk));
    py_.propagate(dt, static_cast<double>(params_.processNoiseJerk));
    angle_.propagate(dt, static_cast<double>(params_.processNoiseAngular));
    logScale_.propagate(dt, static_cast<double>(params_.processNoiseScale));
}

Point2f KalmanMotionTracker::predictPosition(TimestampNs timestampNs) const noexcept {
    if (!initialized_) {
        return {};
    }
    Axis x = px_;
    Axis y = py_;
    const double dt = static_cast<double>(timestampNs - lastTimestampNs_) * kNsToSeconds;
    x.propagate(dt, 0.0);
    y.propagate(dt, 0.0);
    return {static_cast<float>(x.x[0]), static_cast<float>(y.x[0])};
}

PredictedRoi KalmanMotionTracker::predict(TimestampNs timestampNs, Size2i frameSize) noexcept {
    PredictedRoi out;
    if (!initialized_) {
        return out;
    }
    Axis x = px_;
    Axis y = py_;
    const double dt = static_cast<double>(timestampNs - lastTimestampNs_) * kNsToSeconds;
    x.propagate(dt, static_cast<double>(params_.processNoiseJerk));
    y.propagate(dt, static_cast<double>(params_.processNoiseJerk));
    const double sigma = std::sqrt(0.5 * (x.p[0][0] + y.p[0][0]));
    out.center = {static_cast<float>(x.x[0]), static_cast<float>(y.x[0])};
    const double half = std::max(0.5 * static_cast<double>(extentPx_) +
                                     static_cast<double>(params_.roiSigmaMultiplier) * sigma +
                                     static_cast<double>(params_.roiMarginModules) * static_cast<double>(moduleSize_),
                                 0.5 * static_cast<double>(params_.minRoiSizePx));
    out.searchRadiusPx = static_cast<float>(half);
    const double cx = static_cast<double>(out.center.x);
    const double cy = static_cast<double>(out.center.y);
    const auto x0 = static_cast<std::int32_t>(std::floor(cx - half));
    const auto y0 = static_cast<std::int32_t>(std::floor(cy - half));
    const auto x1 = static_cast<std::int32_t>(std::ceil(cx + half));
    const auto y1 = static_cast<std::int32_t>(std::ceil(cy + half));
    if (!std::isfinite(cx) || !std::isfinite(cy)) {
        return out;
    }
    out.roi = Rect{x0, y0, x1 - x0, y1 - y0}.intersect(Rect{0, 0, frameSize.width, frameSize.height});
    out.confidence = locked_ ? 1.0F / static_cast<float>(1U + misses_) : 0.0F;
    out.valid = locked_ && !out.roi.empty();
    return out;
}

void KalmanMotionTracker::update(const TrackObservation& o) noexcept {
    if (!initialized_) {
        initialize(o);
        return;
    }
    // Out-of-order observations are applied without propagation.
    const double dt = std::max(0.0, static_cast<double>(o.timestampNs - lastTimestampNs_) * kNsToSeconds);
    propagateAll(dt);
    if (o.timestampNs > lastTimestampNs_) {
        lastTimestampNs_ = o.timestampNs;
    }
    const double conf = std::clamp(static_cast<double>(o.confidence), 0.05, 1.0);
    const double sigma = static_cast<double>(params_.measurementNoisePx) / conf;
    const double r = sigma * sigma;
    px_.correct(static_cast<double>(o.center.x), r);
    py_.correct(static_cast<double>(o.center.y), r);

    extentPx_ = std::max(quadExtent(o.corners), 1.0F);
    const double rel = sigma / static_cast<double>(extentPx_);
    // Unwrap the measured angle around the prediction (QR symbols have no
    // 90-degree ambiguity here: the corner order comes from the finders).
    const double measured = angle_.x[0] + wrapAngle(quadAngle(o) - angle_.x[0]);
    angle_.correct(measured, rel * rel);
    if (o.moduleSize > 0.0F) {
        logScale_.correct(std::log(static_cast<double>(o.moduleSize)), rel * rel);
        moduleSize_ = o.moduleSize;
    }
    misses_ = 0;
    ++age_;
    locked_ = true;
}

void KalmanMotionTracker::markMissed(TimestampNs timestampNs) noexcept {
    if (!initialized_) {
        return;
    }
    if (timestampNs > lastTimestampNs_) {
        propagateAll(static_cast<double>(timestampNs - lastTimestampNs_) * kNsToSeconds);
        lastTimestampNs_ = timestampNs;
    }
    ++misses_;
    if (misses_ > params_.maxConsecutiveMisses) {
        locked_ = false;
    }
}

TrackState KalmanMotionTracker::state() const noexcept {
    TrackState s;
    if (!initialized_) {
        return s;
    }
    s.position = {static_cast<float>(px_.x[0]), static_cast<float>(py_.x[0])};
    s.velocity = {static_cast<float>(px_.x[1]), static_cast<float>(py_.x[1])};
    s.acceleration = {static_cast<float>(px_.x[2]), static_cast<float>(py_.x[2])};
    s.positionStdDevPx = static_cast<float>(std::sqrt(0.5 * (px_.p[0][0] + py_.p[0][0])));
    s.moduleSize = moduleSize_;
    s.codeExtentPx = extentPx_;
    s.timestampNs = lastTimestampNs_;
    s.consecutiveMisses = misses_;
    s.age = age_;
    s.locked = isLocked();
    return s;
}

MotionEstimate KalmanMotionTracker::motion() const noexcept {
    MotionEstimate m;
    if (!initialized_) {
        return m;
    }
    m.velocityPxPerSec = {static_cast<float>(px_.x[1]), static_cast<float>(py_.x[1])};
    m.accelerationPxPerSec2 = {static_cast<float>(px_.x[2]), static_cast<float>(py_.x[2])};
    m.angularVelocityRadPerSec = static_cast<float>(angle_.x[1]);
    m.scaleRatePerSec = static_cast<float>(logScale_.x[1]);
    // A velocity needs at least two observations.
    m.valid = age_ >= 2;
    return m;
}

} // namespace pmvision
