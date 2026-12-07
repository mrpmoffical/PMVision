// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/pixel_format.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// One plane of a camera buffer. `stride` is in bytes.
struct PlaneView {
    std::span<const std::uint8_t> data{};
    std::int32_t stride = 0;
};

/// Per-frame capture metadata. Timing fields drive rolling-shutter
/// compensation and Kalman prediction, so they are first-class.
struct FrameMetadata {
    TimestampNs  timestampNs = 0;   ///< Readout start of the first sensor row (t0).
    DurationNs   exposureNs = 0;    ///< Integration time (0 = unknown). Used by the blur model.
    std::uint64_t frameIndex = 0;   ///< Monotonic per source.
    std::uint32_t sourceId = 0;     ///< Identifies the IFrameSource instance.
    std::uint64_t bufferToken = 0;  ///< Opaque handle returned to IFrameSource::release().
};

/// Zero-copy, non-owning view of a raw camera frame.
///
/// FrameView never copies or owns pixel memory: it is a set of spans into a
/// buffer owned by the IFrameSource (DMA buffer, V4L2 mmap, MediaCodec image,
/// GenICam payload...). The buffer stays valid until the pipeline calls
/// IFrameSource::release(metadata().bufferToken).
///
/// The type is trivially copyable (fits in a lock-free queue slot).
class PMVISION_API FrameView {
public:
    constexpr FrameView() noexcept = default;

    /// Single contiguous buffer. `stride` is the plane-0 stride in bytes
    /// (0 = tightly packed). Chroma planes of 4:2:0 formats are assumed to
    /// directly follow the luma plane with stride/2 (I420/YV12) or stride (NV12/NV21).
    [[nodiscard]] static Result<FrameView> fromContiguous(std::span<const std::uint8_t> buffer,
                                                          PixelFormat format,
                                                          std::int32_t width, std::int32_t height,
                                                          std::int32_t stride,
                                                          const FrameMetadata& meta) noexcept;

    /// Independently located planes (V4L2 MPLANE, Android Image planes, ...).
    [[nodiscard]] static Result<FrameView> fromPlanes(std::span<const PlaneView> planes,
                                                      PixelFormat format,
                                                      std::int32_t width, std::int32_t height,
                                                      const FrameMetadata& meta) noexcept;

    [[nodiscard]] constexpr PixelFormat format() const noexcept { return format_; }
    [[nodiscard]] constexpr std::int32_t width() const noexcept { return width_; }
    [[nodiscard]] constexpr std::int32_t height() const noexcept { return height_; }
    [[nodiscard]] constexpr Size2i size() const noexcept { return {width_, height_}; }
    [[nodiscard]] constexpr Rect bounds() const noexcept { return {0, 0, width_, height_}; }
    [[nodiscard]] constexpr std::size_t planeCount() const noexcept { return traitsOf(format_).planeCount; }
    [[nodiscard]] constexpr const PlaneView& plane(std::size_t i) const noexcept { return planes_[i]; }
    [[nodiscard]] constexpr const FrameMetadata& metadata() const noexcept { return meta_; }
    [[nodiscard]] constexpr bool empty() const noexcept { return width_ <= 0 || height_ <= 0; }

    /// True if luma() is available without any conversion.
    [[nodiscard]] constexpr bool hasZeroCopyLuma() const noexcept { return traitsOf(format_).hasLumaPlane; }

    /// Zero-copy luma plane for Gray8 / NV12 / NV21 / I420 / YV12.
    /// Returns an empty view for packed RGB formats; those are converted by
    /// IPreprocessor into arena memory.
    [[nodiscard]] GrayView luma() const noexcept;

    /// Re-checks every invariant (plane sizes vs strides). Cheap, O(planes).
    [[nodiscard]] Status validate() const noexcept;

private:
    std::array<PlaneView, kMaxPlanes> planes_{};
    FrameMetadata meta_{};
    std::int32_t width_ = 0;
    std::int32_t height_ = 0;
    PixelFormat format_ = PixelFormat::Gray8;
};

} // namespace pmvision
