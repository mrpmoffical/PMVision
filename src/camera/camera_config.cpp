// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/camera_config.hpp"

#include <algorithm>
#include <cmath>

namespace pmvision {

void CameraConfig::setDeviceId(std::string_view id) noexcept {
    deviceId.fill('\0');
    const std::size_t n = std::min(id.size(), deviceId.size() - 1);
    std::copy_n(id.data(), n, deviceId.data());
}

std::string_view CameraConfig::deviceIdView() const noexcept {
    const auto end = std::find(deviceId.begin(), deviceId.end(), '\0');
    return {deviceId.data(), static_cast<std::size_t>(end - deviceId.begin())};
}

DurationNs CameraConfig::framePeriodNs() const noexcept {
    if (frameRate.numerator == 0 || frameRate.denominator == 0) {
        return 0;
    }
    return static_cast<DurationNs>(std::llround(1.0e9 * static_cast<double>(frameRate.denominator) /
                                                static_cast<double>(frameRate.numerator)));
}

Status CameraConfig::validate() const noexcept {
    if (static_cast<std::uint8_t>(format) >= static_cast<std::uint8_t>(PixelFormat::Count_)) {
        return ErrorCode::UnsupportedFormat;
    }
    if (resolution.empty() || frameRate.denominator == 0 || bufferCount == 0 || exposureNs < 0) {
        return ErrorCode::InvalidArgument;
    }
    if (const Status s = ShutterModel::validate(shutter); !s) {
        return s;
    }
    // A rolling readout cannot take longer than one frame period.
    const DurationNs period = framePeriodNs();
    if (shutter.mode == ShutterMode::RollingShutter && period > 0) {
        const bool vertical = shutter.direction == ReadoutDirection::TopToBottom ||
                              shutter.direction == ReadoutDirection::BottomToTop;
        const std::int32_t lines = vertical ? resolution.height : resolution.width;
        if (shutter.lineDelayNs * static_cast<double>(lines - 1) > static_cast<double>(period)) {
            return ErrorCode::InvalidArgument;
        }
    }
    if (intrinsics.valid && (!(intrinsics.fx > 0.0F) || !(intrinsics.fy > 0.0F))) {
        return ErrorCode::InvalidArgument;
    }
    return Status::ok();
}

std::string_view toString(SourceKind kind) noexcept {
    switch (kind) {
        case SourceKind::Memory:     return "Memory";
        case SourceKind::Usb:        return "Usb";
        case SourceKind::Csi:        return "Csi";
        case SourceKind::Network:    return "Network";
        case SourceKind::Industrial: return "Industrial";
        case SourceKind::Mobile:     return "Mobile";
    }
    return "Unknown";
}

} // namespace pmvision
