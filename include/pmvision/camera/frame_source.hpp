// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <memory>
#include <string_view>

#include "pmvision/camera/camera_config.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

struct FrameSourceCapabilities {
    bool zeroCopy = true;            ///< Frames point at driver memory.
    bool hardwareTimestamps = false; ///< timestampNs comes from the sensor clock.
    bool reportsExposure = false;    ///< exposureNs is filled.
    bool reportsLineDelay = false;   ///< Driver exposes dt_row (rolling shutter skew).
    std::uint32_t maxBuffersInFlight = 0;
};

/// Uniform camera abstraction (Strategy). Adapters for V4L2, DirectShow /
/// Media Foundation, libcamera, GenICam, RTSP decoders, Camera2/AVCapture or
/// in-memory playback implement this; the pipeline only sees FrameViews.
///
/// Buffer ownership protocol (zero copy):
///   1. acquire() hands out a FrameView into a driver buffer, tagged with
///      metadata().bufferToken.
///   2. The pipeline may keep at most capabilities().maxBuffersInFlight
///      frames before returning them.
///   3. release(token) returns the buffer to the driver. Every acquired
///      token is released exactly once, including frames dropped by the
///      latest-frame-wins policy.
///
/// Threading: open/start/stop/close are called from a control thread;
/// acquire() from exactly one capture thread; release() may be called from
/// any pipeline thread and must therefore be thread-safe.
class PMVISION_API IFrameSource {
public:
    virtual ~IFrameSource();

    IFrameSource(const IFrameSource&) = delete;
    IFrameSource& operator=(const IFrameSource&) = delete;
    IFrameSource(IFrameSource&&) = delete;
    IFrameSource& operator=(IFrameSource&&) = delete;

    /// Cold path: may allocate driver buffers.
    [[nodiscard]] virtual Status open(const CameraConfig& config) = 0;
    [[nodiscard]] virtual Status start() = 0;
    virtual void stop() noexcept = 0;
    virtual void close() noexcept = 0;

    /// Waits up to `timeoutNs` (0 = poll, <0 = infinite) for the next frame.
    /// Returns Timeout, EndOfStream or DeviceError on failure.
    [[nodiscard]] virtual Status acquire(FrameView& out, DurationNs timeoutNs) noexcept = 0;
    /// Thread-safe. Unknown tokens are ignored.
    virtual void release(std::uint64_t bufferToken) noexcept = 0;

    [[nodiscard]] virtual const CameraConfig& config() const noexcept = 0;
    [[nodiscard]] virtual FrameSourceCapabilities capabilities() const noexcept = 0;
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

protected:
    IFrameSource() = default;
};

/// RAII guard that releases a frame's buffer on scope exit unless dismissed.
class FrameLease {
public:
    FrameLease() noexcept = default;
    FrameLease(IFrameSource& source, std::uint64_t token) noexcept : source_(&source), token_(token) {}
    ~FrameLease() { reset(); }

    FrameLease(const FrameLease&) = delete;
    FrameLease& operator=(const FrameLease&) = delete;
    FrameLease(FrameLease&& o) noexcept : source_(o.source_), token_(o.token_) { o.source_ = nullptr; }
    FrameLease& operator=(FrameLease&& o) noexcept {
        if (this != &o) {
            reset();
            source_ = o.source_;
            token_ = o.token_;
            o.source_ = nullptr;
        }
        return *this;
    }

    /// Releases now (idempotent).
    void reset() noexcept {
        if (source_ != nullptr) {
            source_->release(token_);
            source_ = nullptr;
        }
    }
    /// Transfers responsibility for release to the caller.
    [[nodiscard]] std::uint64_t dismiss() noexcept {
        source_ = nullptr;
        return token_;
    }
    [[nodiscard]] bool active() const noexcept { return source_ != nullptr; }

private:
    IFrameSource* source_ = nullptr;
    std::uint64_t token_ = 0;
};

/// Factory (cold path) so applications and language bindings can create
/// sources by kind + URI without depending on concrete adapter headers.
class PMVISION_API IFrameSourceFactory {
public:
    virtual ~IFrameSourceFactory();

    IFrameSourceFactory(const IFrameSourceFactory&) = delete;
    IFrameSourceFactory& operator=(const IFrameSourceFactory&) = delete;
    IFrameSourceFactory(IFrameSourceFactory&&) = delete;
    IFrameSourceFactory& operator=(IFrameSourceFactory&&) = delete;

    [[nodiscard]] virtual bool supports(SourceKind kind) const noexcept = 0;
    [[nodiscard]] virtual std::unique_ptr<IFrameSource> create(SourceKind kind) = 0;

protected:
    IFrameSourceFactory() = default;
};

} // namespace pmvision
