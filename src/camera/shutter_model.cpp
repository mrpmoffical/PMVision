// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/shutter_model.hpp"

#include <cmath>

namespace pmvision {

namespace {
constexpr double kNsToSeconds = 1.0e-9;

[[nodiscard]] bool finiteNonNegative(double v) noexcept { return std::isfinite(v) && v >= 0.0; }
} // namespace

ShutterModel::ShutterModel(const ShutterConfig& config, Size2i sensorSize) noexcept
    : config_(config), sensorSize_(sensorSize) {}

Status ShutterModel::validate(const ShutterConfig& config) noexcept {
    if (!finiteNonNegative(config.lineDelayNs)) {
        return ErrorCode::InvalidArgument;
    }
    if (config.mode == ShutterMode::RollingShutter && config.lineDelayNs <= 0.0) {
        return ErrorCode::InvalidArgument;
    }
    if (!(config.rollingDecisionReadoutNs > 0.0) || !std::isfinite(config.rollingDecisionReadoutNs)) {
        return ErrorCode::InvalidArgument;
    }
    if (!(config.minEvidenceWeight > 0.0) || !std::isfinite(config.minEvidenceWeight)) {
        return ErrorCode::InvalidArgument;
    }
    if (!(config.evidenceDecay > 0.0 && config.evidenceDecay <= 1.0)) {
        return ErrorCode::InvalidArgument;
    }
    return Status::ok();
}

double ShutterModel::lineDelayFromReadout(DurationNs totalReadoutNs, std::int32_t lineCount) noexcept {
    if (lineCount <= 1 || totalReadoutNs <= 0) {
        return 0.0;
    }
    return static_cast<double>(totalReadoutNs) / static_cast<double>(lineCount - 1);
}

std::int32_t ShutterModel::lineCount() const noexcept {
    switch (config_.direction) {
        case ReadoutDirection::TopToBottom:
        case ReadoutDirection::BottomToTop: return sensorSize_.height;
        case ReadoutDirection::LeftToRight:
        case ReadoutDirection::RightToLeft: return sensorSize_.width;
    }
    return sensorSize_.height;
}

double ShutterModel::estimatedLineDelayNs() const noexcept {
    const double prior = finiteNonNegative(config_.lineDelayNs) ? config_.lineDelayNs : 0.0;
    // The prior counts as half of the evidence needed to commit.
    const double priorWeight = prior > 0.0 ? 0.5 * config_.minEvidenceWeight : 0.0;
    const double totalWeight = priorWeight + evidenceWeight_;
    if (totalWeight <= 0.0) {
        return 0.0;
    }
    return (prior * priorWeight + weightedSum_) / totalWeight;
}

ShutterMode ShutterModel::effectiveMode() const noexcept {
    switch (config_.mode) {
        case ShutterMode::GlobalShutter: return ShutterMode::GlobalShutter;
        case ShutterMode::RollingShutter: return ShutterMode::RollingShutter;
        case ShutterMode::AutoDetect: break;
    }
    const bool enoughEvidence = evidenceWeight_ >= config_.minEvidenceWeight || config_.lineDelayNs > 0.0;
    if (!enoughEvidence) {
        return ShutterMode::GlobalShutter;
    }
    const double lines = static_cast<double>(lineCount() > 1 ? lineCount() - 1 : 0);
    return estimatedLineDelayNs() * lines >= config_.rollingDecisionReadoutNs ? ShutterMode::RollingShutter
                                                                               : ShutterMode::GlobalShutter;
}

double ShutterModel::lineDelayNs() const noexcept {
    switch (effectiveMode()) {
        case ShutterMode::GlobalShutter: return 0.0;
        case ShutterMode::RollingShutter:
            return config_.mode == ShutterMode::RollingShutter ? config_.lineDelayNs : estimatedLineDelayNs();
        case ShutterMode::AutoDetect: break;
    }
    return 0.0;
}

double ShutterModel::frameReadoutNs() const noexcept {
    const std::int32_t lines = lineCount();
    return lines > 1 ? lineDelayNs() * static_cast<double>(lines - 1) : 0.0;
}

float ShutterModel::lineIndex(Point2f p) const noexcept {
    switch (config_.direction) {
        case ReadoutDirection::TopToBottom: return p.y;
        case ReadoutDirection::BottomToTop: return static_cast<float>(sensorSize_.height - 1) - p.y;
        case ReadoutDirection::LeftToRight: return p.x;
        case ReadoutDirection::RightToLeft: return static_cast<float>(sensorSize_.width - 1) - p.x;
    }
    return p.y;
}

double ShutterModel::timeOffsetNs(Point2f p) const noexcept {
    return lineDelayNs() * static_cast<double>(lineIndex(p));
}

TimestampNs ShutterModel::captureTimeNs(TimestampNs frameT0, Point2f p) const noexcept {
    return frameT0 + static_cast<TimestampNs>(std::llround(timeOffsetNs(p)));
}

Point2f ShutterModel::motionDisplacement(Point2f p, Point2f velocityPxPerSec, float referenceLine) const noexcept {
    const double dtSeconds =
        lineDelayNs() * (static_cast<double>(lineIndex(p)) - static_cast<double>(referenceLine)) * kNsToSeconds;
    return {static_cast<float>(static_cast<double>(velocityPxPerSec.x) * dtSeconds),
            static_cast<float>(static_cast<double>(velocityPxPerSec.y) * dtSeconds)};
}

void ShutterModel::observeLineDelay(double lineDelayEstimateNs, double weight) noexcept {
    if (!std::isfinite(lineDelayEstimateNs) || !std::isfinite(weight) || weight <= 0.0) {
        return;
    }
    // A negative estimate is noise around a global shutter: count it as zero delay.
    const double estimate = lineDelayEstimateNs < 0.0 ? 0.0 : lineDelayEstimateNs;
    weightedSum_ = weightedSum_ * config_.evidenceDecay + estimate * weight;
    evidenceWeight_ = evidenceWeight_ * config_.evidenceDecay + weight;
}

void ShutterModel::resetEvidence() noexcept {
    weightedSum_ = 0.0;
    evidenceWeight_ = 0.0;
}

std::string_view toString(ShutterMode mode) noexcept {
    switch (mode) {
        case ShutterMode::GlobalShutter:  return "GlobalShutter";
        case ShutterMode::RollingShutter: return "RollingShutter";
        case ShutterMode::AutoDetect:     return "AutoDetect";
    }
    return "Unknown";
}

} // namespace pmvision
