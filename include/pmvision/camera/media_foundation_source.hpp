// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

/// Windows Media Foundation capture adapter (UVC webcams, most USB2/USB3
/// industrial cameras that ship a UVC or AVStream driver, capture cards).
///
/// Only declared on Windows; the library is built with it when _WIN32 is
/// defined and links the system libraries mfplat, mf, mfreadwrite, mfuuid,
/// ole32 and strmiids. No third-party code is involved.

#if defined(_WIN32)

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "pmvision/camera/frame_source.hpp"
#include "pmvision/export.hpp"

#define PMVISION_HAS_MEDIA_FOUNDATION 1

namespace pmvision {

/// One video capture device as reported by Media Foundation.
struct CaptureDeviceInfo {
    std::uint32_t index = 0;
    std::string friendlyName; ///< UTF-8.
    std::string symbolicLink; ///< UTF-8, stable across reboots for the same port.
};

/// One native stream format of a device.
struct CaptureFormatInfo {
    Size2i resolution{};
    Rational frameRate{};
    std::string subtype; ///< "NV12", "YUY2", "MJPG", "L8", or the FOURCC.
};

/// IFrameSource over an IMFSourceReader in asynchronous mode.
///
/// Device selection (CameraConfig::deviceId):
///   ""            first device
///   "2"           device index from enumerateDevices()
///   "\\?\usb#..." exact symbolic link
///   anything else case-insensitive substring of the friendly name
///
/// Format negotiation: among the device's native types the one closest to
/// CameraConfig::resolution (0x0 = largest) and frameRate is chosen; ties
/// prefer L8 > NV12 > YUY2 > MJPG. The reader delivers L8 or NV12 (it
/// decodes/converts YUY2 and MJPG itself). Only the luma plane is used.
///
/// Memory: open() allocates max(bufferCount, 7) Gray8 frame slots. The
/// reader callback copies the luma plane of each sample into a free slot
/// (one memcpy per row, no allocation by this adapter; the copy is needed
/// because MF recycles sample memory as soon as the callback returns).
/// When no slot is free the oldest queued frame is overwritten, so the
/// stream never stalls behind a slow consumer. capabilities().zeroCopy is
/// therefore false and maxBuffersInFlight = slots - 2.
///
/// Timing: timestampNs is the MF sample time (100 ns units, QPC-based for
/// capture devices) converted to ns. Whether it marks exposure start or the
/// end of readout is driver-defined; rolling-shutter line delay should be
/// calibrated or estimated with ShutterMode::AutoDetect.
///
/// Exposure: CameraConfig::exposureNs > 0 switches the device to manual
/// exposure through IAMCameraControl (UVC exposure-time-absolute; the value
/// is rounded to the device's log2-second steps and clamped to its range).
/// The applied value is reported in FrameMetadata::exposureNs and by
/// appliedExposureNs(). In auto mode exposureNs is reported as 0 (unknown).
///
/// Threading: open/start/stop/close and the static queries initialise COM
/// (MTA) on the calling thread when needed; acquire() and release() do not
/// touch COM and are safe from the pipeline threads.
class PMVISION_API MediaFoundationFrameSource final : public IFrameSource {
public:
    MediaFoundationFrameSource();
    ~MediaFoundationFrameSource() override;

    [[nodiscard]] Status open(const CameraConfig& config) override;
    [[nodiscard]] Status start() override;
    void stop() noexcept override;
    void close() noexcept override;
    [[nodiscard]] Status acquire(FrameView& out, DurationNs timeoutNs) noexcept override;
    void release(std::uint64_t bufferToken) noexcept override;
    [[nodiscard]] const CameraConfig& config() const noexcept override;
    [[nodiscard]] FrameSourceCapabilities capabilities() const noexcept override;
    [[nodiscard]] std::string_view name() const noexcept override;

    /// Frames overwritten or discarded because every slot was busy.
    [[nodiscard]] std::uint64_t framesDropped() const noexcept;
    /// Frames delivered by the device since start().
    [[nodiscard]] std::uint64_t framesCaptured() const noexcept;
    /// Manual exposure actually applied (0 = automatic).
    [[nodiscard]] DurationNs appliedExposureNs() const noexcept;
    /// Native subtype selected by open() ("NV12", "MJPG", ...).
    [[nodiscard]] std::string_view nativeSubtype() const noexcept;
    /// Friendly name of the opened device.
    [[nodiscard]] std::string_view friendlyName() const noexcept;
    /// Cause of the last failure: the failing step, the HRESULT and, for
    /// common cases (privacy setting, camera in use, unplugged), a hint.
    /// Empty when nothing failed. Valid until the next open()/start().
    [[nodiscard]] std::string_view lastError() const noexcept;

    /// Lists the video capture devices. Cold path.
    [[nodiscard]] static Status enumerateDevices(std::vector<CaptureDeviceInfo>& out);
    /// Lists the native formats of the device selected by `deviceId`.
    [[nodiscard]] static Status enumerateFormats(std::string_view deviceId,
                                                 std::vector<CaptureFormatInfo>& out);

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};

} // namespace pmvision

#endif // _WIN32
