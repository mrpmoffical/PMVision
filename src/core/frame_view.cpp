// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/frame_view.hpp"

#include <cstdint>
#include <type_traits>

namespace pmvision {

static_assert(std::is_trivially_copyable_v<FrameView>, "FrameView must stay trivially copyable (queue slot)");
static_assert(std::is_trivially_destructible_v<FrameView>);

namespace {

constexpr std::int32_t kMaxDimensionPx = 1 << 15; // 32768: keeps every size product inside int64 / size_t.

[[nodiscard]] bool validFormat(PixelFormat f) noexcept {
    return static_cast<std::uint8_t>(f) < static_cast<std::uint8_t>(PixelFormat::Count_);
}

/// Bytes a plane must span: stride * (rows - 1) + rowBytes (last row may be unpadded).
[[nodiscard]] std::size_t requiredPlaneBytes(std::int32_t stride, const PlaneGeometry& g) noexcept {
    return static_cast<std::size_t>(stride) * static_cast<std::size_t>(g.height - 1) +
           static_cast<std::size_t>(g.minRowBytes);
}

[[nodiscard]] Status checkDimensions(PixelFormat format, std::int32_t width, std::int32_t height) noexcept {
    if (!validFormat(format)) {
        return ErrorCode::UnsupportedFormat;
    }
    if (width <= 0 || height <= 0 || width > kMaxDimensionPx || height > kMaxDimensionPx) {
        return ErrorCode::InvalidArgument;
    }
    return Status::ok();
}

} // namespace

Result<FrameView> FrameView::fromContiguous(std::span<const std::uint8_t> buffer, PixelFormat format,
                                            std::int32_t width, std::int32_t height, std::int32_t stride,
                                            const FrameMetadata& meta) noexcept {
    if (const Status s = checkDimensions(format, width, height); !s) {
        return s;
    }
    const PixelFormatTraits traits = traitsOf(format);
    const PlaneGeometry g0 = planeGeometry(format, 0, width, height);
    const std::int32_t lumaStride = stride == 0 ? g0.minRowBytes : stride;
    if (lumaStride < g0.minRowBytes) {
        return ErrorCode::InvalidArgument;
    }

    std::array<PlaneView, kMaxPlanes> planes{};
    std::size_t offset = 0;
    for (std::size_t p = 0; p < traits.planeCount; ++p) {
        const PlaneGeometry g = planeGeometry(format, p, width, height);
        std::int32_t planeStride = lumaStride;
        if (p > 0) {
            planeStride = traits.interleavedChroma ? lumaStride : (lumaStride + 1) / 2;
            if (planeStride < g.minRowBytes) {
                planeStride = g.minRowBytes;
            }
        }
        const bool last = (p + 1 == traits.planeCount);
        const std::size_t span = last ? requiredPlaneBytes(planeStride, g)
                                      : static_cast<std::size_t>(planeStride) * static_cast<std::size_t>(g.height);
        if (offset > buffer.size() || buffer.size() - offset < span) {
            return ErrorCode::InvalidFrame;
        }
        planes[p] = PlaneView{buffer.subspan(offset, span), planeStride};
        offset += span;
    }
    return fromPlanes(std::span<const PlaneView>{planes.data(), traits.planeCount}, format, width, height, meta);
}

Result<FrameView> FrameView::fromPlanes(std::span<const PlaneView> planes, PixelFormat format,
                                        std::int32_t width, std::int32_t height,
                                        const FrameMetadata& meta) noexcept {
    if (const Status s = checkDimensions(format, width, height); !s) {
        return s;
    }
    const PixelFormatTraits traits = traitsOf(format);
    if (planes.size() != traits.planeCount) {
        return ErrorCode::InvalidArgument;
    }
    FrameView view;
    view.format_ = format;
    view.width_ = width;
    view.height_ = height;
    view.meta_ = meta;
    for (std::size_t p = 0; p < planes.size(); ++p) {
        view.planes_[p] = planes[p];
    }
    if (const Status s = view.validate(); !s) {
        return s;
    }
    return view;
}

GrayView FrameView::luma() const noexcept {
    if (empty() || !hasZeroCopyLuma()) {
        return {};
    }
    const PlaneView& p = planes_[0];
    return GrayView{p.data.data(), width_, height_, p.stride};
}

Status FrameView::validate() const noexcept {
    if (const Status s = checkDimensions(format_, width_, height_); !s) {
        return s;
    }
    const PixelFormatTraits traits = traitsOf(format_);
    for (std::size_t p = 0; p < traits.planeCount; ++p) {
        const PlaneGeometry g = planeGeometry(format_, p, width_, height_);
        const PlaneView& pv = planes_[p];
        if (pv.data.data() == nullptr || pv.stride < g.minRowBytes) {
            return ErrorCode::InvalidFrame;
        }
        if (pv.data.size() < requiredPlaneBytes(pv.stride, g)) {
            return ErrorCode::InvalidFrame;
        }
    }
    for (std::size_t p = traits.planeCount; p < kMaxPlanes; ++p) {
        if (!planes_[p].data.empty()) {
            return ErrorCode::InvalidFrame;
        }
    }
    return Status::ok();
}

} // namespace pmvision
