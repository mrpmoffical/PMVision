// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 5 tracker tests: constant-acceleration Kalman filter convergence,
// orientation / scale-rate estimation, ROI prediction, miss handling.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pmvision/tracking/kalman_tracker.hpp"

#include "test_framework.hpp"

using namespace pmvision;

namespace {

constexpr double kSecondNs = 1e9;

/// Deterministic noise in [-a, a] (sum of two uniforms).
class Noise {
public:
    explicit Noise(std::uint64_t seed) noexcept : s_(seed) {}
    float operator()(float a) noexcept {
        return a * (uniform() + uniform() - 1.0F);
    }

private:
    float uniform() noexcept {
        s_ = s_ * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<float>(s_ >> 40U) / static_cast<float>(1U << 24U);
    }
    std::uint64_t s_;
};

/// Square code of side `side` px centred at `c`, rotated by `angle`.
TrackObservation squareObservation(Point2f c, float side, float angle, float moduleSize, TimestampNs t) {
    TrackObservation o;
    const float h = 0.5F * side;
    const float cs = std::cos(angle);
    const float sn = std::sin(angle);
    const Point2f local[4] = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
    for (std::size_t i = 0; i < 4; ++i) {
        o.corners.corners[i] = c + Point2f{cs * local[i].x - sn * local[i].y, sn * local[i].x + cs * local[i].y};
    }
    o.center = c;
    o.moduleSize = moduleSize;
    o.timestampNs = t;
    return o;
}

} // namespace

QRV_TEST(KalmanTracker, ConvergesOnConstantAccelerationWithJitteredFrameTimes) {
    TrackerParams p;
    p.measurementNoisePx = 0.5F;
    KalmanMotionTracker tracker(p);
    Noise noise(5);
    const Point2f p0{100.0F, 400.0F};
    const Point2f v0{1800.0F, -300.0F};
    const Point2f a0{-900.0F, 400.0F};
    auto truth = [&](double t) {
        const auto tf = static_cast<float>(t);
        return p0 + v0 * tf + a0 * (0.5F * tf * tf);
    };
    double t = 0.0;
    for (int k = 0; k < 40; ++k) {
        // 60 fps with +-3 ms jitter and every 7th frame dropped.
        t += (k % 7 == 6 ? 2.0 : 1.0) / 60.0 + static_cast<double>(noise(0.003F));
        const Point2f c = truth(t) + Point2f{noise(0.8F), noise(0.8F)};
        tracker.update(squareObservation(c, 120.0F, 0.0F, 4.0F, static_cast<TimestampNs>(t * kSecondNs)));
    }
    const MotionEstimate m = tracker.motion();
    QRV_REQUIRE(m.valid);
    const auto tf = static_cast<float>(t);
    const Point2f vTrue = v0 + a0 * tf;
    const float vErr = distance(m.velocityPxPerSec, vTrue);
    const float aErr = distance(m.accelerationPxPerSec2, a0);
    // Prediction one frame ahead.
    const double tn = t + 1.0 / 60.0;
    const float pErr = distance(tracker.predictPosition(static_cast<TimestampNs>(tn * kSecondNs)), truth(tn));
    std::printf("    [info] velocity error %.1f px/s (|v| %.0f), acceleration error %.0f px/s^2, "
                "1-frame prediction error %.2f px\n",
                static_cast<double>(vErr), static_cast<double>(vTrue.norm()), static_cast<double>(aErr),
                static_cast<double>(pErr));
    QRV_CHECK(vErr < 0.03F * vTrue.norm());
    QRV_CHECK(aErr < 0.35F * a0.norm());
    QRV_CHECK(pErr < 1.0F);
    const TrackState s = tracker.state();
    QRV_CHECK(s.locked);
    QRV_CHECK(s.age == 40U);
    QRV_CHECK(s.positionStdDevPx < 1.0F);
}

QRV_TEST(KalmanTracker, EstimatesAngularVelocityAndScaleRate) {
    KalmanMotionTracker tracker;
    Noise noise(9);
    const float omega = -3.0F; // rad/s, crossing the +-pi wrap
    const float scaleRate = 0.8F;
    double t = 0.0;
    for (int k = 0; k < 60; ++k) {
        t += 1.0 / 60.0;
        const auto tf = static_cast<float>(t);
        const float angle = 3.0F + omega * tf;
        const float module = 4.0F * std::exp(scaleRate * tf);
        const Point2f c{640.0F + noise(0.3F), 360.0F + noise(0.3F)};
        tracker.update(squareObservation(c, module * 29.0F, angle, module, static_cast<TimestampNs>(t * kSecondNs)));
    }
    const MotionEstimate m = tracker.motion();
    std::printf("    [info] angular velocity %.3f rad/s (true %.1f), scale rate %.3f /s (true %.1f)\n",
                static_cast<double>(m.angularVelocityRadPerSec), static_cast<double>(omega),
                static_cast<double>(m.scaleRatePerSec), static_cast<double>(scaleRate));
    QRV_CHECK(std::abs(m.angularVelocityRadPerSec - omega) < 0.05F * std::abs(omega));
    QRV_CHECK(std::abs(m.scaleRatePerSec - scaleRate) < 0.05F * scaleRate);
}

QRV_TEST(KalmanTracker, RoiContainsCodeAndWidensWhileMissing) {
    TrackerParams p;
    p.maxConsecutiveMisses = 3;
    KalmanMotionTracker tracker(p);
    const Size2i frame{1920, 1080};
    const Point2f v{2400.0F, 0.0F};
    double t = 0.0;
    Point2f c{200.0F, 540.0F};
    for (int k = 0; k < 10; ++k) {
        t += 1.0 / 30.0;
        c = Point2f{200.0F, 540.0F} + v * static_cast<float>(t);
        tracker.update(squareObservation(c, 150.0F, 0.1F, 5.0F, static_cast<TimestampNs>(t * kSecondNs)));
    }
    const double tn = t + 1.0 / 30.0;
    const Point2f next = Point2f{200.0F, 540.0F} + v * static_cast<float>(tn);
    const PredictedRoi roi = tracker.predict(static_cast<TimestampNs>(tn * kSecondNs), frame);
    QRV_REQUIRE(roi.valid);
    // The whole code (and its quiet zone) lies inside the ROI.
    QRV_CHECK(roi.roi.contains({static_cast<std::int32_t>(next.x - 100.0F), static_cast<std::int32_t>(next.y - 100.0F)}));
    QRV_CHECK(roi.roi.contains({static_cast<std::int32_t>(next.x + 100.0F), static_cast<std::int32_t>(next.y + 100.0F)}));
    QRV_CHECK(distance(roi.center, next) < 1.0F);
    // ROI is far smaller than the frame (the point of tracking).
    QRV_CHECK(roi.roi.area() < static_cast<std::int64_t>(frame.width) * frame.height / 10);
    // predict() does not commit.
    const PredictedRoi again = tracker.predict(static_cast<TimestampNs>(tn * kSecondNs), frame);
    QRV_CHECK(again.roi == roi.roi);

    float lastRadius = roi.searchRadiusPx;
    for (std::uint32_t miss = 1; miss <= 4; ++miss) {
        const double tm = t + static_cast<double>(miss) / 30.0;
        tracker.markMissed(static_cast<TimestampNs>(tm * kSecondNs));
        const PredictedRoi r = tracker.predict(static_cast<TimestampNs>((tm + 1.0 / 30.0) * kSecondNs), frame);
        QRV_CHECK(r.searchRadiusPx >= lastRadius);
        lastRadius = r.searchRadiusPx;
        QRV_CHECK_EQ(tracker.isLocked(), miss <= 3);
    }
    QRV_CHECK(!tracker.predict(static_cast<TimestampNs>((t + 0.2) * kSecondNs), frame).valid);
    tracker.reset();
    QRV_CHECK(!tracker.isLocked());
    QRV_CHECK(!tracker.motion().valid);
}

QRV_TEST(KalmanTracker, ToleratesOutOfOrderAndDuplicateTimestamps) {
    KalmanMotionTracker tracker;
    tracker.update(squareObservation({100.0F, 100.0F}, 80.0F, 0.0F, 3.0F, 1'000'000'000));
    tracker.update(squareObservation({110.0F, 100.0F}, 80.0F, 0.0F, 3.0F, 1'010'000'000));
    tracker.update(squareObservation({105.0F, 100.0F}, 80.0F, 0.0F, 3.0F, 1'005'000'000)); // late
    tracker.update(squareObservation({112.0F, 100.0F}, 80.0F, 0.0F, 3.0F, 1'010'000'000)); // duplicate time
    const TrackState s = tracker.state();
    QRV_CHECK(std::isfinite(s.position.x) && std::isfinite(s.velocity.x));
    QRV_CHECK(s.positionStdDevPx > 0.0F && s.positionStdDevPx < 5.0F);
    QRV_CHECK(tracker.predict(1'020'000'000, {640, 480}).valid);
}
