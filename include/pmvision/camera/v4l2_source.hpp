// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

/// Video4Linux2 capture adapter (Linux: USB/UVC cameras, MIPI CSI-2 sensors
/// exposed through V4L2 such as the Jetson VI capture nodes, capture cards).
///
/// Only declared on Linux. Uses the kernel UAPI header <linux/videodev2.h>
/// and POSIX open/ioctl/mmap/poll; no third-party code.

#if defined(__linux__)

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

#include "pmvision/camera/frame_source.hpp"
#include "pmvision/camera/raw_convert.hpp"
#include "pmvision/export.hpp"

#define PMVISION_HAS_V4L2 1

namespace pmvision {

/// The system calls V4l2FrameSource makes, behind an interface (Strategy)
/// so the whole buffer state machine can be exercised against a simulated
/// device in tests. Every call returns 0 / a pointer on success and a
/// negative errno value / nullptr on failure; the system implementation
/// retries EINTR.
class PMVISION_API IV4l2Device {
public:
    virtual ~IV4l2Device();
    IV4l2Device(const IV4l2Device&) = delete;
    IV4l2Device& operator=(const IV4l2Device&) = delete;
    IV4l2Device(IV4l2Device&&) = delete;
    IV4l2Device& operator=(IV4l2Device&&) = delete;

    /// Opens the node non-blocking (O_RDWR | O_NONBLOCK | O_CLOEXEC).
    [[nodiscard]] virtual int open(const char* path) noexcept = 0;
    virtual void close() noexcept = 0;
    [[nodiscard]] virtual int ioctl(unsigned long request, void* arg) noexcept = 0;
    /// mmap(PROT_READ | PROT_WRITE, MAP_SHARED) of a driver buffer.
    [[nodiscard]] virtual void* map(std::size_t length, std::int64_t offset) noexcept = 0;
    virtual void unmap(void* address, std::size_t length) noexcept = 0;
    /// poll(POLLIN): > 0 readable, 0 timed out, < 0 error. timeoutMs < 0 waits forever.
    [[nodiscard]] virtual int waitReadable(int timeoutMs) noexcept = 0;

protected:
    IV4l2Device() = default;
};

/// The real device: POSIX calls on a /dev/video* node.
[[nodiscard]] PMVISION_API std::unique_ptr<IV4l2Device> makeSystemV4l2Device();

/// Builds a V4L2 FOURCC code from four characters ("GREY", "YUYV", "RG10").
[[nodiscard]] constexpr std::uint32_t fourcc(std::string_view code) noexcept {
    if (code.size() != 4) {
        return 0;
    }
    return static_cast<std::uint32_t>(static_cast<unsigned char>(code[0])) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(code[1])) << 8U) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(code[2])) << 16U) |
           (static_cast<std::uint32_t>(static_cast<unsigned char>(code[3])) << 24U);
}

struct V4l2Options {
    /// Force a native format (fourcc("RG10"), ...). 0 = automatic choice.
    std::uint32_t preferredFourcc = 0;
    /// Right shift that reduces 16-bit containers to 8 bits. -1 = from the
    /// format (Y10/xx10: 2, Y12/xx12: 4, Y16/xx16: 8). Capture hardware that
    /// stores 10/12-bit samples MSB-aligned in 16 bits needs 8 here.
    std::int32_t sampleShift = -1;
};

/// IFrameSource over a V4L2 capture node with memory-mapped streaming I/O.
///
/// Device (CameraConfig::deviceId): "" = /dev/video0, "3" = /dev/video3,
/// anything else = a path (/dev/v4l/by-id/... names are stable per camera).
///
/// Format: the formats the node reports (VIDIOC_ENUM_FMT) are ranked
///   GREY > Y16/Y12/Y10 > NV12/NV21/YU12/YV12 > YUYV/UYVY/YVYU/VYUY >
///   8-bit Bayer > 10/12/16-bit Bayer
/// and the best one is set at CameraConfig::resolution (the driver may
/// adjust the size; config() reports what was applied). MJPEG/H.264 are not
/// accepted: decoding them would cost more than the whole QR pipeline.
///
/// Memory and copies:
///   * GREY and the 4:2:0 formats are zero-copy: FrameViews point into the
///     mmap'ed driver buffers (capabilities().zeroCopy = true).
///   * The other formats are converted to Gray8 in acquire(), into one
///     preallocated slot per driver buffer (raw_convert.hpp), so the
///     ownership protocol is the same; capabilities().zeroCopy = false.
///   No allocation after open().
///
/// Buffers: max(bufferCount, 6) are requested (the threaded pipeline holds
/// up to five frames; the driver may grant more or fewer, at least 2).
/// A buffer is queued back to the driver in release(); the pipeline holds at
/// most maxBuffersInFlight = buffers - 1, so the driver always owns one.
/// Tokens carry a start() generation: releases from before a restart are
/// ignored, and a second release of the same token is a no-op.
///
/// Timing: timestampNs is the driver timestamp when it is CLOCK_MONOTONIC
/// (the same clock as std::chrono::steady_clock on Linux), otherwise the
/// time of dequeue. If the driver marks it start-of-exposure, the applied
/// exposure time is added so the value approximates readout start;
/// end-of-frame timestamps are passed through unchanged. Sequence gaps and
/// frames flagged V4L2_BUF_FLAG_ERROR count as dropped (error frames are
/// re-queued, never delivered).
///
/// Exposure: CameraConfig::exposureNs > 0 sets V4L2_CID_EXPOSURE_AUTO to
/// manual and V4L2_CID_EXPOSURE_ABSOLUTE (100 us units, clamped to the
/// control's range, rounded to its step). If the node does not support it,
/// open() fails with UnsupportedFeature rather than silently running in
/// automatic exposure. Sensors driven through a vendor ISP stack (e.g.
/// Argus on Jetson) expose exposure through that stack, not through V4L2.
///
/// Threading: open/start/stop/close from a control thread; acquire() from
/// one capture thread; release() from any thread.
class PMVISION_API V4l2FrameSource final : public IFrameSource {
public:
    /// `device` null = makeSystemV4l2Device().
    explicit V4l2FrameSource(std::unique_ptr<IV4l2Device> device = nullptr, const V4l2Options& options = {});
    ~V4l2FrameSource() override;

    [[nodiscard]] Status open(const CameraConfig& config) override;
    [[nodiscard]] Status start() override;
    void stop() noexcept override;
    void close() noexcept override;
    [[nodiscard]] Status acquire(FrameView& out, DurationNs timeoutNs) noexcept override;
    void release(std::uint64_t bufferToken) noexcept override;
    [[nodiscard]] const CameraConfig& config() const noexcept override;
    [[nodiscard]] FrameSourceCapabilities capabilities() const noexcept override;
    [[nodiscard]] std::string_view name() const noexcept override;

    /// Frames dequeued since start() (including dropped ones).
    [[nodiscard]] std::uint64_t framesCaptured() const noexcept;
    /// Frames lost to sequence gaps or flagged corrupt by the driver.
    [[nodiscard]] std::uint64_t framesDropped() const noexcept;
    /// Manual exposure applied by open() (0 = automatic).
    [[nodiscard]] DurationNs appliedExposureNs() const noexcept;
    /// Native format chosen by open().
    [[nodiscard]] std::uint32_t nativeFourcc() const noexcept;
    /// Formats the node reported (valid after open()).
    [[nodiscard]] std::span<const std::uint32_t> supportedFourccs() const noexcept;
    /// Driver card name (VIDIOC_QUERYCAP), after open().
    [[nodiscard]] std::string_view cardName() const noexcept;
    /// Cause of the last open()/start() failure, with a hint for common
    /// cases (permissions, device busy, unsupported format). Empty if none.
    [[nodiscard]] std::string_view lastError() const noexcept;
    /// errno of the last failed dequeue/queue in acquire()/release() (0 = none).
    [[nodiscard]] int lastStreamErrno() const noexcept;

    struct Impl;

private:
    std::unique_ptr<Impl> impl_;
};

} // namespace pmvision

#endif // __linux__
