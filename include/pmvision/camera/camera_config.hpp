// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/pixel_format.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Transport family of a frame source. Purely descriptive: the core never
/// branches on it; adapters do.
enum class SourceKind : std::uint8_t {
    Memory,     ///< Caller-provided buffers / file playback / synthetic.
    Usb,        ///< UVC: V4L2 (Linux), Media Foundation / DirectShow (Windows), AVFoundation.
    Csi,        ///< MIPI CSI-2 (libcamera, Jetson Argus, ...).
    Network,    ///< IP / RTSP after external demux + decode.
    Industrial, ///< GenICam / GigE Vision / USB3 Vision.
    Mobile      ///< Android Camera2 / iOS AVCapture.
};

struct Rational {
    std::uint32_t numerator = 0;
    std::uint32_t denominator = 1;
    [[nodiscard]] constexpr double value() const noexcept {
        return denominator == 0 ? 0.0 : static_cast<double>(numerator) / static_cast<double>(denominator);
    }
};

/// Optional pinhole + radial distortion model (Brown-Conrady k1, k2).
struct LensIntrinsics {
    bool valid = false;
    float fx = 0.0F;
    float fy = 0.0F;
    float cx = 0.0F;
    float cy = 0.0F;
    float k1 = 0.0F;
    float k2 = 0.0F;
};

/// Static configuration of a camera stream.
struct PMVISION_API CameraConfig {
    static constexpr std::size_t kMaxDeviceIdLength = 128;

    SourceKind kind = SourceKind::Memory;
    /// Device path / URI / serial, NUL-terminated (fixed storage: no heap).
    std::array<char, kMaxDeviceIdLength> deviceId{};
    PixelFormat format = PixelFormat::Gray8;
    Size2i resolution{};
    Rational frameRate{30, 1};
    /// Number of driver buffers in flight. Bounds how many frames the
    /// pipeline may hold simultaneously before release().
    std::uint32_t bufferCount = 4;
    /// Requested manual exposure (integration) time. 0 = leave the device in
    /// automatic exposure. Adapters that cannot set it ignore it; short
    /// exposures are the main lever against motion blur on moving vehicles.
    DurationNs exposureNs = 0;
    ShutterConfig shutter{};
    LensIntrinsics intrinsics{};

    /// Copies `id` (truncating) into deviceId.
    void setDeviceId(std::string_view id) noexcept;
    [[nodiscard]] std::string_view deviceIdView() const noexcept;

    [[nodiscard]] Status validate() const noexcept;

    /// Nominal frame period in ns (0 if frame rate unknown).
    [[nodiscard]] DurationNs framePeriodNs() const noexcept;
};

[[nodiscard]] PMVISION_API std::string_view toString(SourceKind kind) noexcept;

} // namespace pmvision
