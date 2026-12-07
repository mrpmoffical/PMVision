// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Synthetic QR imagery for tests and benchmarks: function-pattern-correct
// symbols (finders, timing, alignment, dark module) with random data modules,
// rendered through an arbitrary projective transform with supersampling, plus
// linear motion blur, illumination gradients and noise. Test-only code: uses
// std::vector freely.

#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

#include "pmvision/core/image_view.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"
#include "pmvision/tracking/motion_types.hpp"
#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/geometry/homography.hpp"

namespace pmvision::test {

struct GrayImage {
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::vector<std::uint8_t> pixels;

    GrayImage() = default;
    GrayImage(std::int32_t w, std::int32_t h, std::uint8_t fill);
    [[nodiscard]] GrayView view() const noexcept { return {pixels.data(), width, height, width}; }
    [[nodiscard]] MutableGrayView mutableView() noexcept { return {pixels.data(), width, height, width}; }
};

/// Symbol with correct function patterns and seeded random data modules.
[[nodiscard]] ModuleMatrix makeSymbol(std::int32_t version, std::uint64_t seed);

/// Module-space -> image-space transform for a symbol of `dimension` modules
/// centred at `center`, `modulePx` pixels per module, rotated by
/// `rotationRad`; `keystone` > 0 shrinks the right edge (perspective).
[[nodiscard]] Homography placement(std::int32_t dimension, Point2f center, float modulePx, float rotationRad,
                                   float keystone = 0.0F);

/// Draws the symbol (supersampled `ss` x `ss`) over the existing image.
void renderSymbol(GrayImage& image, const ModuleMatrix& modules, const Homography& moduleToImage,
                  std::uint8_t dark = 30, std::uint8_t light = 220, std::int32_t ss = 4);

/// Draws the symbol through an arbitrary per-pixel inverse map (image ->
/// module coordinates), e.g. lens distortion or rolling-shutter readout.
/// Only pixels inside `region` are written; outside the symbol they are light.
void renderSymbolMapped(GrayImage& image, const ModuleMatrix& modules,
                        const std::function<Point2f(Point2f)>& imageToModule, Rect region, std::uint8_t dark = 30,
                        std::uint8_t light = 220, std::int32_t ss = 4);
/// Linear (box) motion blur of `length` pixels along `angleRad`.
[[nodiscard]] GrayImage motionBlur(const GrayImage& src, float length, float angleRad);

/// Additive Gaussian-like noise (sum of uniforms), deterministic.
void addNoise(GrayImage& image, float sigma, std::uint64_t seed);

/// Multiplies intensities by a horizontal ramp from `left` to `right`.
void applyIllumination(GrayImage& image, float left, float right);

/// Image position of finder centre 0 = top-left, 1 = top-right, 2 = bottom-left.
[[nodiscard]] Point2f finderCenter(const Homography& h, std::int32_t dimension, std::int32_t which);

/// Fraction of modules whose binary value at the module centre matches.
[[nodiscard]] double moduleAccuracy(BinaryView binary, const ModuleMatrix& modules, const Homography& moduleToImage,
                                    Point2i offset = {});

/// Rigid symbol pose with rotation and scale changing over time, observed by
/// a rolling-shutter sensor whose line y is read at (y - yRef) * dt.
struct RollingScene {
    Point2f center{};          ///< Symbol centre at the reference time.
    float modulePx = 5.0F;
    float angle = 0.0F;
    Point2f velocity{};        ///< px/s
    float angularVelocity = 0.0F; ///< rad/s
    float scaleRate = 0.0F;    ///< 1/s
    double lineDelayS = 0.0;
    float refLine = 0.0F;
    std::int32_t dim = 21;

    [[nodiscard]] Point2f imageToModule(Point2f p) const {
        const double tau = (static_cast<double>(p.y) - static_cast<double>(refLine)) * lineDelayS;
        const auto t = static_cast<float>(tau);
        const Point2f c = center + velocity * t;
        const float th = angle + angularVelocity * t;
        const float scale = modulePx * std::exp(scaleRate * t);
        const Point2f d = p - c;
        const float cs = std::cos(th);
        const float sn = std::sin(th);
        const float half = 0.5F * static_cast<float>(dim);
        return {(cs * d.x + sn * d.y) / scale + half, (-sn * d.x + cs * d.y) / scale + half};
    }
    /// Observed image position of module-space point m (solves for the line).
    [[nodiscard]] Point2f moduleToImage(Point2f m) const {
        float y = center.y;
        Point2f p{};
        for (int it = 0; it < 30; ++it) {
            const double tau = (static_cast<double>(y) - static_cast<double>(refLine)) * lineDelayS;
            const auto t = static_cast<float>(tau);
            const Point2f c = center + velocity * t;
            const float th = angle + angularVelocity * t;
            const float scale = modulePx * std::exp(scaleRate * t);
            const float half = 0.5F * static_cast<float>(dim);
            const Point2f d{(m.x - half) * scale, (m.y - half) * scale};
            const float cs = std::cos(th);
            const float sn = std::sin(th);
            p = c + Point2f{cs * d.x - sn * d.y, sn * d.x + cs * d.y};
            y = p.y;
        }
        return p;
    }
    [[nodiscard]] GeometryObservation observation(std::int32_t version) const {
        GeometryObservation o{};
        const auto fd = static_cast<float>(dim);
        o.version = version;
        o.candidate.topLeft.center = moduleToImage({3.5F, 3.5F});
        o.candidate.topRight.center = moduleToImage({fd - 3.5F, 3.5F});
        o.candidate.bottomLeft.center = moduleToImage({3.5F, fd - 3.5F});
        o.candidate.moduleSize = modulePx;
        o.candidate.estimatedVersion = version;
        if (version >= 2) {
            o.alignment.center = moduleToImage({fd - 6.5F, fd - 6.5F});
            o.alignment.moduleSize = modulePx;
            o.alignment.found = true;
        }
        return o;
    }
    [[nodiscard]] MotionEstimate motion() const {
        MotionEstimate m;
        m.velocityPxPerSec = velocity;
        m.angularVelocityRadPerSec = angularVelocity;
        m.scaleRatePerSec = scaleRate;
        m.valid = true;
        return m;
    }
};

} // namespace pmvision::test
