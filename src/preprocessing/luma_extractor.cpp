// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/luma_extractor.hpp"

#include <cstdint>

namespace pmvision {

LumaExtractor::~LumaExtractor() = default;

Status LumaExtractor::extract(const FrameView& frame, const Rect& roi, ArenaAllocator& arena, GrayView& out) noexcept {
    out = GrayView{};
    if (frame.empty()) {
        return ErrorCode::InvalidFrame;
    }
    const Rect r = roi.empty() ? frame.bounds() : roi.intersect(frame.bounds());
    if (r.empty()) {
        return ErrorCode::InvalidArgument;
    }
    if (frame.hasZeroCopyLuma()) {
        out = frame.luma().subView(r);
        return out.empty() ? Status{ErrorCode::InvalidFrame} : Status::ok();
    }

    const PixelFormat fmt = frame.format();
    if (fmt != PixelFormat::RGB24 && fmt != PixelFormat::BGR24) {
        return ErrorCode::UnsupportedFormat;
    }
    const MutableGrayView dst = arena.allocateImage<std::uint8_t>(r.width, r.height);
    if (dst.empty()) {
        return ErrorCode::OutOfMemory;
    }
    // BT.601 integer weights (sum 256).
    const std::uint32_t wr = fmt == PixelFormat::RGB24 ? 77U : 29U;
    const std::uint32_t wb = fmt == PixelFormat::RGB24 ? 29U : 77U;
    constexpr std::uint32_t wg = 150U;
    const PlaneView& plane = frame.plane(0);
    for (std::int32_t y = 0; y < r.height; ++y) {
        const std::uint8_t* src = plane.data.data() + static_cast<std::ptrdiff_t>(r.y + y) * plane.stride +
                                  static_cast<std::ptrdiff_t>(r.x) * 3;
        std::uint8_t* d = dst.row(y).data();
        for (std::int32_t x = 0; x < r.width; ++x) {
            const std::uint32_t c0 = src[0];
            const std::uint32_t c1 = src[1];
            const std::uint32_t c2 = src[2];
            d[x] = static_cast<std::uint8_t>((wr * c0 + wg * c1 + wb * c2 + 128U) >> 8U);
            src += 3;
        }
    }
    out = dst;
    return Status::ok();
}

} // namespace pmvision
