// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <span>
#include <string_view>
#include <vector>

#include "pmvision/camera/frame_source.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// IFrameSource fed by the application: file playback, frames from a vendor
/// SDK that has no adapter yet, recorded sequences and tests.
///
/// open() allocates `config.bufferCount` frame buffers. A producer thread
/// copies frames in with submit() (blocking while every buffer is in use,
/// i.e. back-pressure instead of unbounded memory); the pipeline's capture
/// thread takes them with acquire() in submission order and returns them
/// with release(). finish() ends the stream: acquire() then reports
/// EndOfStream once the queue is empty.
///
/// The release protocol is checked: tokens carry a generation counter, a
/// repeated or unknown release is ignored and counted (invalidReleases()),
/// and outstanding() reports buffers acquired but not yet released.
///
/// Uses a mutex and condition variables: the producer side is not part of
/// the pipeline's lock-free hot path.
class PMVISION_API MemoryFrameSource final : public IFrameSource {
public:
    MemoryFrameSource() noexcept;
    ~MemoryFrameSource() override;

    [[nodiscard]] Status open(const CameraConfig& config) override;
    [[nodiscard]] Status start() override;
    void stop() noexcept override;
    void close() noexcept override;
    [[nodiscard]] Status acquire(FrameView& out, DurationNs timeoutNs) noexcept override;
    void release(std::uint64_t bufferToken) noexcept override;
    [[nodiscard]] const CameraConfig& config() const noexcept override { return config_; }
    [[nodiscard]] FrameSourceCapabilities capabilities() const noexcept override;
    [[nodiscard]] std::string_view name() const noexcept override { return "memory"; }

    /// Producer: copies one tightly packed frame (config().format and
    /// resolution) into a free buffer. Waits up to `timeoutNs` (<0 =
    /// infinite) for a buffer: Timeout when none became free, InvalidArgument
    /// on a size mismatch, NotStarted before open() or after finish().
    [[nodiscard]] Status submit(std::span<const std::uint8_t> pixels, TimestampNs timestampNs,
                                DurationNs exposureNs = 0, DurationNs timeoutNs = -1) noexcept;
    /// Producer: no more frames.
    void finish() noexcept;

    /// Bytes of one tightly packed frame of `config()`.
    [[nodiscard]] std::size_t frameBytes() const noexcept { return frameBytes_; }
    [[nodiscard]] std::uint32_t outstanding() const noexcept;
    [[nodiscard]] std::uint64_t invalidReleases() const noexcept {
        return invalidReleases_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] std::uint64_t framesSubmitted() const noexcept;

private:
    enum class SlotState : std::uint8_t { Free, Queued, Acquired };
    struct Slot {
        std::vector<std::uint8_t> pixels;
        FrameMetadata meta{};
        std::uint32_t generation = 0;
        SlotState state = SlotState::Free;
    };

    CameraConfig config_{};
    std::size_t frameBytes_ = 0;
    std::vector<Slot> slots_;
    std::vector<std::uint32_t> queue_; ///< Ring of slot indices in submission order.
    std::size_t queueHead_ = 0;
    std::size_t queueSize_ = 0;
    std::uint64_t submitted_ = 0;
    std::uint32_t acquiredCount_ = 0;
    bool open_ = false;
    bool finished_ = false;
    mutable std::mutex mutex_;
    std::condition_variable frameReady_;
    std::condition_variable slotFree_;
    std::atomic<std::uint64_t> invalidReleases_{0};
};

} // namespace pmvision
