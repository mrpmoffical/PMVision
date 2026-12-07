// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/memory_frame_source.hpp"

#include <chrono>
#include <cstring>

namespace pmvision {

namespace {

[[nodiscard]] std::size_t packedFrameBytes(PixelFormat f, Size2i s) noexcept {
    const auto w = static_cast<std::size_t>(s.width);
    const auto h = static_cast<std::size_t>(s.height);
    switch (f) {
    case PixelFormat::Gray8: return w * h;
    case PixelFormat::NV12:
    case PixelFormat::NV21:
    case PixelFormat::I420:
    case PixelFormat::YV12: return w * h + 2U * ((w + 1U) / 2U) * ((h + 1U) / 2U);
    case PixelFormat::RGB24:
    case PixelFormat::BGR24: return w * h * 3U;
    case PixelFormat::Count_: break;
    }
    return 0;
}

constexpr std::uint64_t kSlotBits = 16;

[[nodiscard]] std::uint64_t makeToken(std::uint32_t slot, std::uint32_t generation) noexcept {
    return (static_cast<std::uint64_t>(generation) << kSlotBits) | (static_cast<std::uint64_t>(slot) + 1U);
}

template <typename Pred>
bool waitFor(std::condition_variable& cv, std::unique_lock<std::mutex>& lock, DurationNs timeoutNs, Pred pred) {
    if (timeoutNs < 0) {
        cv.wait(lock, pred);
        return true;
    }
    return cv.wait_for(lock, std::chrono::nanoseconds(timeoutNs), pred);
}

} // namespace

MemoryFrameSource::MemoryFrameSource() noexcept = default;

MemoryFrameSource::~MemoryFrameSource() { close(); }

Status MemoryFrameSource::open(const CameraConfig& config) {
    if (const Status s = config.validate(); !s) {
        return s;
    }
    if (config.bufferCount > (1U << kSlotBits) - 2U) {
        return ErrorCode::InvalidArgument;
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    if (open_) {
        return ErrorCode::AlreadyStarted;
    }
    config_ = config;
    config_.kind = SourceKind::Memory;
    frameBytes_ = packedFrameBytes(config.format, config.resolution);
    slots_.clear();
    slots_.resize(config.bufferCount);
    for (Slot& s : slots_) {
        s.pixels.assign(frameBytes_, 0);
    }
    queue_.assign(config.bufferCount, 0);
    queueHead_ = 0;
    queueSize_ = 0;
    submitted_ = 0;
    acquiredCount_ = 0;
    finished_ = false;
    open_ = true;
    return Status::ok();
}

Status MemoryFrameSource::start() {
    const std::lock_guard<std::mutex> lock(mutex_);
    return open_ ? Status::ok() : Status{ErrorCode::NotStarted};
}

void MemoryFrameSource::stop() noexcept {
    frameReady_.notify_all();
    slotFree_.notify_all();
}

void MemoryFrameSource::close() noexcept {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        open_ = false;
        finished_ = true;
    }
    frameReady_.notify_all();
    slotFree_.notify_all();
}

FrameSourceCapabilities MemoryFrameSource::capabilities() const noexcept {
    FrameSourceCapabilities c;
    c.zeroCopy = true;
    c.hardwareTimestamps = false;
    c.reportsExposure = true;
    c.maxBuffersInFlight = config_.bufferCount;
    return c;
}

Status MemoryFrameSource::submit(std::span<const std::uint8_t> pixels, TimestampNs timestampNs,
                                 DurationNs exposureNs, DurationNs timeoutNs) noexcept {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!open_ || finished_) {
        return ErrorCode::NotStarted;
    }
    if (pixels.size() != frameBytes_) {
        return ErrorCode::InvalidArgument;
    }
    std::size_t freeSlot = slots_.size();
    const bool ok = waitFor(slotFree_, lock, timeoutNs, [&] {
        if (!open_ || finished_) {
            return true;
        }
        for (std::size_t i = 0; i < slots_.size(); ++i) {
            if (slots_[i].state == SlotState::Free) {
                freeSlot = i;
                return true;
            }
        }
        return false;
    });
    if (!open_ || finished_) {
        return ErrorCode::NotStarted;
    }
    if (!ok || freeSlot == slots_.size()) {
        return ErrorCode::Timeout;
    }
    Slot& slot = slots_[freeSlot];
    std::memcpy(slot.pixels.data(), pixels.data(), frameBytes_);
    slot.meta = FrameMetadata{};
    slot.meta.timestampNs = timestampNs;
    slot.meta.exposureNs = exposureNs;
    slot.meta.frameIndex = submitted_++;
    slot.state = SlotState::Queued;
    queue_[(queueHead_ + queueSize_) % queue_.size()] = static_cast<std::uint32_t>(freeSlot);
    ++queueSize_;
    lock.unlock();
    frameReady_.notify_one();
    return Status::ok();
}

void MemoryFrameSource::finish() noexcept {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        finished_ = true;
    }
    frameReady_.notify_all();
}

Status MemoryFrameSource::acquire(FrameView& out, DurationNs timeoutNs) noexcept {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!open_ && queueSize_ == 0) {
        return ErrorCode::NotStarted;
    }
    const bool ok = waitFor(frameReady_, lock, timeoutNs, [&] { return queueSize_ > 0 || finished_ || !open_; });
    if (queueSize_ == 0) {
        if (finished_) {
            return ErrorCode::EndOfStream;
        }
        return ok ? Status{ErrorCode::NotStarted} : Status{ErrorCode::Timeout};
    }
    const std::uint32_t index = queue_[queueHead_];
    queueHead_ = (queueHead_ + 1U) % queue_.size();
    --queueSize_;
    Slot& slot = slots_[index];
    slot.state = SlotState::Acquired;
    ++slot.generation;
    ++acquiredCount_;
    FrameMetadata meta = slot.meta;
    meta.bufferToken = makeToken(index, slot.generation);
    Result<FrameView> v = FrameView::fromContiguous(slot.pixels, config_.format, config_.resolution.width,
                                                    config_.resolution.height, 0, meta);
    if (!v) {
        slot.state = SlotState::Free;
        --acquiredCount_;
        return v.status();
    }
    out = *v;
    return Status::ok();
}

void MemoryFrameSource::release(std::uint64_t token) noexcept {
    const auto index = static_cast<std::size_t>((token & ((std::uint64_t{1} << kSlotBits) - 1U)) - 1U);
    const auto generation = static_cast<std::uint32_t>(token >> kSlotBits);
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (index >= slots_.size() || slots_[index].state != SlotState::Acquired ||
            slots_[index].generation != generation) {
            invalidReleases_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        slots_[index].state = SlotState::Free;
        --acquiredCount_;
    }
    slotFree_.notify_one();
}

std::uint32_t MemoryFrameSource::outstanding() const noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    return acquiredCount_;
}

std::uint64_t MemoryFrameSource::framesSubmitted() const noexcept {
    const std::lock_guard<std::mutex> lock(mutex_);
    return submitted_;
}

} // namespace pmvision
