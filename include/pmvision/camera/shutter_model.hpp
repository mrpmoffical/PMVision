// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string_view>

#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

enum class ShutterMode : std::uint8_t {
    GlobalShutter,  ///< All rows exposed simultaneously: one homography is exact.
    RollingShutter, ///< Row y read at t(y) = t0 + dt_row * y.
    AutoDetect      ///< Decided online from finder-pattern skew vs. tracked velocity.
};

/// Physical order in which sensor lines are read. Sensors mounted rotated
/// (common on phones) read columns in image space.
enum class ReadoutDirection : std::uint8_t {
    TopToBottom,
    BottomToTop,
    LeftToRight,
    RightToLeft
};

struct ShutterConfig {
    ShutterMode mode = ShutterMode::AutoDetect;
    ReadoutDirection direction = ReadoutDirection::TopToBottom;
    /// Line readout delay dt_row in nanoseconds. For RollingShutter this is
    /// the calibrated value; for AutoDetect it is a prior (0 = no prior).
    double lineDelayNs = 0.0;

    // --- AutoDetect tuning ---------------------------------------------------
    /// Total readout skew (dt_row * lines) above which the sensor is treated
    /// as rolling. Default 1 ms: below that, shear at typical speeds is < 1 module.
    double rollingDecisionReadoutNs = 1.0e6;
    /// Accumulated evidence weight required before AutoDetect commits.
    double minEvidenceWeight = 8.0;
    /// Exponential forgetting factor applied to old evidence, in (0, 1].
    double evidenceDecay = 0.98;
};

/// Rolling/global shutter timing model:  t(line) = t0 + dt_row * line.
///
/// Provides per-pixel capture times and motion-induced displacements that the
/// geometry stage (IShutterCompensator) turns into a row-delay-corrected,
/// piecewise sampling grid. In AutoDetect mode the model refines dt_row from
/// observations supplied by the geometry/tracking stages.
///
/// Not thread-safe; owned by the detection/decoding stage. All methods are
/// O(1) and noexcept.
class PMVISION_API ShutterModel {
public:
    ShutterModel() noexcept = default;
    ShutterModel(const ShutterConfig& config, Size2i sensorSize) noexcept;

    [[nodiscard]] static Status validate(const ShutterConfig& config) noexcept;

    /// dt_row derived from a datasheet total readout time.
    [[nodiscard]] static double lineDelayFromReadout(DurationNs totalReadoutNs, std::int32_t lineCount) noexcept;

    [[nodiscard]] const ShutterConfig& config() const noexcept { return config_; }
    [[nodiscard]] ShutterMode configuredMode() const noexcept { return config_.mode; }
    /// GlobalShutter or RollingShutter (AutoDetect resolved with current evidence).
    [[nodiscard]] ShutterMode effectiveMode() const noexcept;
    [[nodiscard]] bool isRolling() const noexcept { return effectiveMode() == ShutterMode::RollingShutter; }

    /// Effective dt_row (0 when effectively global).
    [[nodiscard]] double lineDelayNs() const noexcept;
    /// Number of readout lines (rows or columns depending on direction).
    [[nodiscard]] std::int32_t lineCount() const noexcept;
    /// Total time between first and last line readout.
    [[nodiscard]] double frameReadoutNs() const noexcept;

    /// Fractional readout line index of an image point.
    [[nodiscard]] float lineIndex(Point2f p) const noexcept;
    /// Readout time offset of an image point relative to t0.
    [[nodiscard]] double timeOffsetNs(Point2f p) const noexcept;
    /// Absolute capture time of an image point given frame t0.
    [[nodiscard]] TimestampNs captureTimeNs(TimestampNs frameT0, Point2f p) const noexcept;

    /// Apparent displacement of point `p` caused by readout delay, relative
    /// to `referenceLine`, for an object moving at `velocityPxPerSec`
    /// (constant-velocity model): d = v * dt_row * (line(p) - referenceLine).
    [[nodiscard]] Point2f motionDisplacement(Point2f p, Point2f velocityPxPerSec, float referenceLine) const noexcept;

    /// AutoDetect evidence: an independent estimate of dt_row (ns) with a
    /// non-negative weight (e.g. inverse variance from finder-pattern shear).
    void observeLineDelay(double lineDelayEstimateNs, double weight) noexcept;
    [[nodiscard]] double evidenceWeight() const noexcept { return evidenceWeight_; }
    [[nodiscard]] double estimatedLineDelayNs() const noexcept;
    void resetEvidence() noexcept;

private:
    ShutterConfig config_{};
    Size2i sensorSize_{};
    double weightedSum_ = 0.0;
    double evidenceWeight_ = 0.0;
};

[[nodiscard]] PMVISION_API std::string_view toString(ShutterMode mode) noexcept;

} // namespace pmvision
