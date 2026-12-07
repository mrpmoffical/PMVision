// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <array>
#include <cstdint>
#include <vector>

#include "pmvision/core/frame_view.hpp"

#include "test_framework.hpp"

using namespace pmvision;

QRV_TEST(PixelFormat, PackedSizes) {
    static_assert(packedFrameSize(PixelFormat::Gray8, 640, 480) == 640U * 480U);
    static_assert(packedFrameSize(PixelFormat::NV12, 640, 480) == 640U * 480U * 3U / 2U);
    static_assert(packedFrameSize(PixelFormat::I420, 640, 480) == 640U * 480U * 3U / 2U);
    static_assert(packedFrameSize(PixelFormat::RGB24, 640, 480) == 640U * 480U * 3U);
    // Odd sizes: chroma is ceil(w/2) x ceil(h/2).
    static_assert(packedFrameSize(PixelFormat::I420, 3, 3) == 9U + 4U + 4U);
    QRV_CHECK(toString(PixelFormat::NV21) == "NV21");
}

QRV_TEST(FrameView, GrayZeroCopy) {
    std::vector<std::uint8_t> buf(64 * 4, 0);
    buf[64 * 2 + 5] = 200;
    FrameMetadata meta;
    meta.timestampNs = 123;
    const auto r = FrameView::fromContiguous(buf, PixelFormat::Gray8, 60, 4, 64, meta);
    QRV_REQUIRE(r.hasValue());
    const FrameView& f = *r;
    QRV_CHECK(f.validate().isOk());
    QRV_CHECK(f.hasZeroCopyLuma());
    const GrayView y = f.luma();
    QRV_CHECK(y.data() == buf.data()); // zero copy
    QRV_CHECK_EQ(y.stride(), 64);
    QRV_CHECK_EQ(y.at(5, 2), 200);
    QRV_CHECK_EQ(f.metadata().timestampNs, 123);
}

QRV_TEST(FrameView, Nv12PlanesAndLastRowUnpadded) {
    // 8x4 NV12, stride 16; last chroma row unpadded: 16*4 + 16*1 + 8 bytes.
    std::vector<std::uint8_t> buf(16 * 4 + 16 + 8, 0);
    const auto r = FrameView::fromContiguous(buf, PixelFormat::NV12, 8, 4, 16, FrameMetadata{});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->planeCount(), 2U);
    QRV_CHECK(r->plane(1).data.data() == buf.data() + 64);
    QRV_CHECK_EQ(r->plane(1).stride, 16);
}

QRV_TEST(FrameView, I420ThreePlanes) {
    std::vector<std::uint8_t> buf(packedFrameSize(PixelFormat::I420, 6, 4), 0);
    const auto r = FrameView::fromContiguous(buf, PixelFormat::I420, 6, 4, 0, FrameMetadata{});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->planeCount(), 3U);
    QRV_CHECK(r->plane(1).data.data() == buf.data() + 24);
    QRV_CHECK(r->plane(2).data.data() == buf.data() + 24 + 6);
    QRV_CHECK_EQ(r->plane(1).stride, 3);
}

QRV_TEST(FrameView, RejectsShortBuffersAndBadStrides) {
    std::vector<std::uint8_t> buf(100, 0);
    QRV_CHECK(FrameView::fromContiguous(buf, PixelFormat::Gray8, 20, 10, 0, {}).error() == ErrorCode::InvalidFrame);
    QRV_CHECK(FrameView::fromContiguous(buf, PixelFormat::Gray8, 10, 5, 5, {}).error() == ErrorCode::InvalidArgument);
    QRV_CHECK(FrameView::fromContiguous(buf, PixelFormat::Gray8, 0, 5, 0, {}).error() == ErrorCode::InvalidArgument);
    QRV_CHECK(FrameView::fromContiguous(buf, PixelFormat::Count_, 4, 4, 0, {}).error() ==
              ErrorCode::UnsupportedFormat);
}

QRV_TEST(FrameView, RgbHasNoZeroCopyLuma) {
    std::vector<std::uint8_t> buf(4 * 4 * 3, 0);
    const auto r = FrameView::fromContiguous(buf, PixelFormat::BGR24, 4, 4, 0, {});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK(!r->hasZeroCopyLuma());
    QRV_CHECK(r->luma().empty());
}

QRV_TEST(FrameView, FromPlanes) {
    std::vector<std::uint8_t> y(32 * 8, 0);
    std::vector<std::uint8_t> uv(32 * 4, 0);
    const std::array<PlaneView, 2> planes{PlaneView{y, 32}, PlaneView{uv, 32}};
    const auto r = FrameView::fromPlanes(planes, PixelFormat::NV21, 30, 8, {});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK(r->plane(1).data.data() == uv.data());
    const std::array<PlaneView, 1> wrongCount{PlaneView{y, 32}};
    QRV_CHECK(!FrameView::fromPlanes(wrongCount, PixelFormat::NV21, 30, 8, {}));
}

QRV_TEST(ImageView, SubViewSharesMemory) {
    std::array<std::uint8_t, 100> px{};
    const MutableGrayView v{px.data(), 10, 10, 10};
    const MutableGrayView s = v.subView(Rect{8, 8, 5, 5});
    QRV_CHECK_EQ(s.width(), 2);
    QRV_CHECK_EQ(s.height(), 2);
    s.at(1, 1) = 9;
    QRV_CHECK_EQ(px[99], 9);
    const GrayView c = s; // const conversion
    QRV_CHECK_EQ(c.row(1)[1], 9);
}
