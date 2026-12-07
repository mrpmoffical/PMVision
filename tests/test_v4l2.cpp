// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 7: raw sensor format converters (all platforms) and the V4L2 frame
// source (Linux) driven by a simulated device that implements the kernel's
// buffer state machine (REQBUFS / QUERYBUF / mmap / QBUF / DQBUF / STREAMON /
// STREAMOFF, controls, multi-planar nodes).

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "pmvision/camera/raw_convert.hpp"
#include "pmvision/camera/v4l2_source.hpp"
#include "pmvision/pipeline/component_factory.hpp"
#include "pmvision/pipeline/standard_pipeline.hpp"

#include "golden.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

#if defined(__linux__)
#include <linux/videodev2.h>
#include <cerrno>
#endif

using namespace pmvision;
using namespace pmvision::test;

// ---------------------------------------------------------------------------
// Converters
// ---------------------------------------------------------------------------

namespace {

/// Bayer mosaic of a gray image (every colour sees the same intensity),
/// `bytes` per sample, 16-bit samples scaled by << shift.
std::vector<std::uint8_t> mosaicOf(const GrayImage& g, std::int32_t bytes, std::int32_t shift) {
    std::vector<std::uint8_t> out(static_cast<std::size_t>(g.width * g.height * bytes));
    for (std::int32_t y = 0; y < g.height; ++y) {
        for (std::int32_t x = 0; x < g.width; ++x) {
            const std::uint8_t v = g.pixels[static_cast<std::size_t>(y * g.width + x)];
            const auto i = static_cast<std::size_t>((y * g.width + x) * bytes);
            if (bytes == 1) {
                out[i] = v;
            } else {
                const auto s = static_cast<std::uint16_t>(v << shift);
                out[i] = static_cast<std::uint8_t>(s & 0xFFU);
                out[i + 1] = static_cast<std::uint8_t>(s >> 8U);
            }
        }
    }
    return out;
}

} // namespace

QRV_TEST(RawConvert, PackedLumaYuyvAndUyvy) {
    constexpr std::int32_t kW = 6;
    constexpr std::int32_t kH = 2;
    std::vector<std::uint8_t> yuyv(static_cast<std::size_t>(kW * 2 * kH) + 8U, 0); // padded stride
    const std::int32_t stride = kW * 2 + 4;
    for (std::int32_t y = 0; y < kH; ++y) {
        for (std::int32_t x = 0; x < kW; ++x) {
            yuyv[static_cast<std::size_t>(y * stride + 2 * x)] = static_cast<std::uint8_t>(10 * x + y);
            yuyv[static_cast<std::size_t>(y * stride + 2 * x + 1)] = 128;
        }
    }
    std::vector<std::uint8_t> out(static_cast<std::size_t>(kW * kH));
    const MutableGrayView dst{out.data(), kW, kH, kW};
    QRV_REQUIRE(packedLumaToGray({yuyv.data(), kW, kH, stride}, 0, dst).isOk());
    for (std::int32_t y = 0; y < kH; ++y) {
        for (std::int32_t x = 0; x < kW; ++x) {
            QRV_CHECK_EQ(out[static_cast<std::size_t>(y * kW + x)], static_cast<std::uint8_t>(10 * x + y));
        }
    }
    QRV_REQUIRE(packedLumaToGray({yuyv.data(), kW, kH, stride}, 1, dst).isOk());
    QRV_CHECK_EQ(out[3], 128); // UYVY reads the other byte
    QRV_CHECK_EQ(packedLumaToGray({yuyv.data(), kW, kH, kW}, 0, dst).code(), ErrorCode::InvalidArgument);
    QRV_CHECK_EQ(packedLumaToGray({yuyv.data(), kW, kH, stride}, 2, dst).code(), ErrorCode::InvalidArgument);
}

QRV_TEST(RawConvert, Unpack16ShiftAndClamp) {
    const std::array<std::uint16_t, 4> samples{0, 1023, 4095, 512};
    std::array<std::uint8_t, 8> bytes{};
    for (std::size_t i = 0; i < samples.size(); ++i) {
        bytes[2 * i] = static_cast<std::uint8_t>(samples[i] & 0xFFU);
        bytes[2 * i + 1] = static_cast<std::uint8_t>(samples[i] >> 8U);
    }
    std::array<std::uint8_t, 4> out{};
    const MutableGrayView dst{out.data(), 4, 1, 4};
    QRV_REQUIRE(unpack16ToGray({bytes.data(), 4, 1, 8}, 2, dst).isOk()); // Y10
    QRV_CHECK_EQ(out[0], 0);
    QRV_CHECK_EQ(out[1], 255);
    QRV_CHECK_EQ(out[2], 255); // out-of-range sample clamps
    QRV_CHECK_EQ(out[3], 128);
    QRV_REQUIRE(unpack16ToGray({bytes.data(), 4, 1, 8}, 4, dst).isOk()); // Y12
    QRV_CHECK_EQ(out[2], 255);
    QRV_CHECK_EQ(out[1], 63);
    QRV_CHECK_EQ(unpack16ToGray({bytes.data(), 4, 1, 8}, 9, dst).code(), ErrorCode::InvalidArgument);
}

QRV_TEST(RawConvert, BayerFlatFieldAndStepEdgesAreExact) {
    // A gray scene seen through any CFA (equal channel responses) must come
    // back unchanged where the edges are axis-aligned: the interpolation
    // follows the edge, and the second-difference term cancels.
    GrayImage scene(40, 30, 0);
    for (std::int32_t y = 0; y < scene.height; ++y) {
        for (std::int32_t x = 0; x < scene.width; ++x) {
            std::uint8_t v = x < 17 ? 40 : 210;      // vertical edge
            v = y >= 20 ? static_cast<std::uint8_t>(v / 2) : v; // horizontal edge
            scene.pixels[static_cast<std::size_t>(y * scene.width + x)] = v;
        }
    }
    std::vector<std::uint8_t> out(scene.pixels.size());
    const MutableGrayView dst{out.data(), scene.width, scene.height, scene.width};
    for (const BayerPattern p : {BayerPattern::RGGB, BayerPattern::BGGR, BayerPattern::GRBG, BayerPattern::GBRG}) {
        const std::vector<std::uint8_t> raw8 = mosaicOf(scene, 1, 0);
        QRV_REQUIRE(bayerToGray({raw8.data(), scene.width, scene.height, scene.width}, p, 1, 0, dst).isOk());
        std::int32_t wrong = 0;
        for (std::int32_t y = 0; y < scene.height; ++y) {
            for (std::int32_t x = 0; x < scene.width; ++x) {
                const auto i = static_cast<std::size_t>(y * scene.width + x);
                // The corner where both edges meet is ambiguous for any
                // directional interpolator; everything else must be exact.
                const bool corner = std::abs(x - 17) <= 2 && std::abs(y - 20) <= 2;
                if (!corner && out[i] != scene.pixels[i]) {
                    ++wrong;
                }
            }
        }
        QRV_CHECK_EQ(wrong, 0);
        // RAW10 in 16-bit containers: same result away from the corner (at
        // the corner the extra precision may round differently).
        const std::vector<std::uint8_t> raw16 = mosaicOf(scene, 2, 2);
        std::vector<std::uint8_t> out16(scene.pixels.size());
        const MutableGrayView dst16{out16.data(), scene.width, scene.height, scene.width};
        QRV_REQUIRE(bayerToGray({raw16.data(), scene.width, scene.height, scene.width * 2}, p, 2, 2, dst16).isOk());
        std::int32_t differ = 0;
        for (std::int32_t y = 0; y < scene.height; ++y) {
            for (std::int32_t x = 0; x < scene.width; ++x) {
                const auto i = static_cast<std::size_t>(y * scene.width + x);
                const bool corner = std::abs(x - 17) <= 2 && std::abs(y - 20) <= 2;
                differ += !corner && out16[i] != out[i] ? 1 : 0;
            }
        }
        QRV_CHECK_EQ(differ, 0);
    }
    const std::vector<std::uint8_t> raw8 = mosaicOf(scene, 1, 0);
    QRV_CHECK_EQ(bayerToGray({raw8.data(), scene.width, scene.height, scene.width}, BayerPattern::RGGB, 3, 0, dst).code(),
                 ErrorCode::InvalidArgument);
    QRV_CHECK_EQ(bayerToGray({raw8.data(), scene.width, scene.height, scene.width}, BayerPattern::RGGB, 1, 2, dst).code(),
                 ErrorCode::InvalidArgument);
}

QRV_TEST(RawConvert, BayerErrorOnRotatedCodeIsBounded) {
    const ModuleMatrix m = makeSymbol(3, 7);
    GrayImage scene(200, 200, 200);
    renderSymbol(scene, m, placement(m.dimension(), {100.0F, 100.0F}, 3.0F, 0.2F)); // 3 px modules
    const std::vector<std::uint8_t> raw = mosaicOf(scene, 1, 0);
    GrayImage gray(200, 200, 0);
    QRV_REQUIRE(bayerToGray({raw.data(), 200, 200, 200}, BayerPattern::GRBG, 1, 0,
                            MutableGrayView{gray.pixels.data(), 200, 200, 200})
                    .isOk());
    std::int32_t maxDiff = 0;
    for (std::size_t i = 0; i < gray.pixels.size(); ++i) {
        maxDiff = std::max(maxDiff, std::abs(static_cast<std::int32_t>(gray.pixels[i]) - scene.pixels[i]));
    }
    // Rotated module edges are not axis-aligned: some error, but bounded.
    std::printf("    [info] bayer->gray max |error| on a rotated code: %d\n", maxDiff);
    QRV_CHECK(maxDiff < 128);
}

#if defined(__linux__)

// ---------------------------------------------------------------------------
// Simulated V4L2 device
// ---------------------------------------------------------------------------

namespace {

class FakeV4l2Device final : public IV4l2Device {
public:
    // Configuration (set before open()).
    bool multiPlanar = false;
    std::vector<std::uint32_t> formats{V4L2_PIX_FMT_GREY};
    std::int32_t linePadding = 0;      ///< Extra bytes per line.
    std::uint32_t grantedBuffers = 0;  ///< 0 = what was asked.
    bool exposureControl = true;
    std::int32_t exposureMin = 1;
    std::int32_t exposureMax = 10000;
    std::uint32_t timestampFlags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_EOF;
    int openError = 0;
    /// Fills a frame: (buffer, bytesperline, width, height, sequence).
    std::function<void(std::uint8_t*, std::int32_t, std::int32_t, std::int32_t, std::uint32_t)> fill;
    /// When set, waitReadable() produces a frame itself (up to this many).
    std::uint32_t autoProduce = 0;

    // Observed state.
    std::uint32_t pixelFormat = 0;
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::int32_t exposureAuto = V4L2_EXPOSURE_AUTO;
    std::int32_t exposureValue = 0;
    std::uint32_t qbufCalls = 0;
    bool streaming = false;
    bool isOpen = false;
    std::uint32_t mapped = 0;

    int open(const char* path) noexcept override {
        lastPath = path;
        if (openError != 0) {
            return -openError;
        }
        isOpen = true;
        return 0;
    }
    void close() noexcept override { isOpen = false; }

    void* map(std::size_t length, std::int64_t offset) noexcept override {
        const auto index = static_cast<std::size_t>(offset / kOffsetStep);
        if (index >= buffers.size() || length != buffers[index].size()) {
            return nullptr;
        }
        ++mapped;
        return buffers[index].data();
    }
    void unmap(void* /*address*/, std::size_t /*length*/) noexcept override { --mapped; }

    int waitReadable(int /*timeoutMs*/) noexcept override {
        std::lock_guard<std::mutex> lock(mutex);
        if (ready.empty() && autoProduce > 0 && !incoming.empty()) {
            produceLocked(false, 0);
            --autoProduce;
        }
        return ready.empty() ? 0 : 1;
    }

    /// Moves the oldest driver-owned buffer to the done queue.
    bool produce(bool error = false, std::uint32_t skipSequence = 0, std::int64_t timestampNs = 0) {
        std::lock_guard<std::mutex> lock(mutex);
        nextTimestampNs = timestampNs;
        return produceLocked(error, skipSequence);
    }

    std::size_t driverOwned() {
        std::lock_guard<std::mutex> lock(mutex);
        return incoming.size() + ready.size();
    }
    std::uint8_t* bufferData(std::size_t i) { return buffers[i].data(); }
    std::string lastPath;

    int ioctl(unsigned long request, void* arg) noexcept override {
        std::lock_guard<std::mutex> lock(mutex);
        switch (request) {
        case VIDIOC_QUERYCAP: {
            auto* c = static_cast<v4l2_capability*>(arg);
            *c = v4l2_capability{};
            std::memcpy(c->card, "fake camera", 12);
            c->capabilities = V4L2_CAP_DEVICE_CAPS | V4L2_CAP_STREAMING |
                              (multiPlanar ? V4L2_CAP_VIDEO_CAPTURE_MPLANE : V4L2_CAP_VIDEO_CAPTURE);
            c->device_caps = c->capabilities & ~V4L2_CAP_DEVICE_CAPS;
            return 0;
        }
        case VIDIOC_ENUM_FMT: {
            auto* d = static_cast<v4l2_fmtdesc*>(arg);
            if (d->type != bufType() || d->index >= formats.size()) {
                return -EINVAL;
            }
            d->pixelformat = formats[d->index];
            return 0;
        }
        case VIDIOC_S_FMT: return setFormat(*static_cast<v4l2_format*>(arg));
        case VIDIOC_G_PARM:
        case VIDIOC_S_PARM: {
            auto* p = static_cast<v4l2_streamparm*>(arg);
            p->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
            if (request == VIDIOC_G_PARM) {
                p->parm.capture.timeperframe = {1, 30};
            }
            return 0;
        }
        case VIDIOC_QUERYCTRL: {
            auto* q = static_cast<v4l2_queryctrl*>(arg);
            if (q->id != V4L2_CID_EXPOSURE_ABSOLUTE || !exposureControl) {
                return -EINVAL;
            }
            q->minimum = exposureMin;
            q->maximum = exposureMax;
            q->step = 1;
            return 0;
        }
        case VIDIOC_S_CTRL:
        case VIDIOC_G_CTRL: {
            auto* c = static_cast<v4l2_control*>(arg);
            if (c->id == V4L2_CID_EXPOSURE_AUTO) {
                if (request == VIDIOC_S_CTRL) {
                    exposureAuto = c->value;
                }
                return 0;
            }
            if (c->id == V4L2_CID_EXPOSURE_ABSOLUTE && exposureControl) {
                if (request == VIDIOC_S_CTRL) {
                    if (exposureAuto != V4L2_EXPOSURE_MANUAL) {
                        return -EBUSY;
                    }
                    exposureValue = c->value;
                } else {
                    c->value = exposureValue;
                }
                return 0;
            }
            return -EINVAL;
        }
        case VIDIOC_REQBUFS: {
            auto* r = static_cast<v4l2_requestbuffers*>(arg);
            if (streaming) {
                return -EBUSY;
            }
            const std::uint32_t n = r->count == 0 ? 0 : (grantedBuffers != 0 ? grantedBuffers : r->count);
            buffers.assign(n, std::vector<std::uint8_t>(sizeImage(), 0));
            state.assign(n, State::User);
            incoming.clear();
            ready.clear();
            r->count = n;
            return 0;
        }
        case VIDIOC_QUERYBUF: {
            auto* b = static_cast<v4l2_buffer*>(arg);
            if (b->index >= buffers.size()) {
                return -EINVAL;
            }
            if (multiPlanar) {
                b->m.planes[0].length = static_cast<std::uint32_t>(sizeImage());
                b->m.planes[0].m.mem_offset = b->index * kOffsetStep;
            } else {
                b->length = static_cast<std::uint32_t>(sizeImage());
                b->m.offset = b->index * kOffsetStep;
            }
            return 0;
        }
        case VIDIOC_QBUF: {
            auto* b = static_cast<v4l2_buffer*>(arg);
            if (b->index >= buffers.size() || state[b->index] != State::User ||
                (multiPlanar && (b->m.planes == nullptr || b->length != 1))) {
                return -EINVAL;
            }
            ++qbufCalls;
            state[b->index] = State::Queued;
            incoming.push_back(b->index);
            return 0;
        }
        case VIDIOC_DQBUF: {
            auto* b = static_cast<v4l2_buffer*>(arg);
            if (!streaming) {
                return -EINVAL;
            }
            if (ready.empty()) {
                return -EAGAIN;
            }
            const Done d = ready.front();
            ready.pop_front();
            state[d.index] = State::User;
            b->index = d.index;
            b->sequence = d.sequence;
            b->flags = timestampFlags | (d.error ? V4L2_BUF_FLAG_ERROR : 0U);
            b->timestamp.tv_sec = static_cast<time_t>(d.timestampNs / 1000000000);
            b->timestamp.tv_usec = static_cast<suseconds_t>((d.timestampNs % 1000000000) / 1000);
            if (multiPlanar) {
                b->m.planes[0].bytesused = static_cast<std::uint32_t>(sizeImage());
            } else {
                b->bytesused = static_cast<std::uint32_t>(sizeImage());
            }
            return 0;
        }
        case VIDIOC_STREAMON:
            streaming = true;
            return 0;
        case VIDIOC_STREAMOFF:
            streaming = false;
            for (std::size_t i = 0; i < state.size(); ++i) {
                state[i] = State::User;
            }
            incoming.clear();
            ready.clear();
            return 0;
        default: return -ENOTTY;
        }
    }

private:
    enum class State : std::uint8_t { User, Queued, Done };
    struct Done {
        std::uint32_t index = 0;
        std::uint32_t sequence = 0;
        bool error = false;
        std::int64_t timestampNs = 0;
    };
    static constexpr std::uint32_t kOffsetStep = 1U << 24U;

    [[nodiscard]] std::uint32_t bufType() const noexcept {
        return multiPlanar ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE;
    }
    [[nodiscard]] std::int32_t bytesPerSample() const noexcept {
        switch (pixelFormat) {
        case V4L2_PIX_FMT_YUYV:
        case V4L2_PIX_FMT_UYVY:
        case V4L2_PIX_FMT_Y10:
        case V4L2_PIX_FMT_SRGGB10: return 2;
        default: return 1;
        }
    }
    [[nodiscard]] std::int32_t bytesPerLine() const noexcept { return width * bytesPerSample() + linePadding; }
    [[nodiscard]] std::size_t sizeImage() const noexcept {
        const auto base = static_cast<std::size_t>(bytesPerLine()) * static_cast<std::size_t>(height);
        return pixelFormat == V4L2_PIX_FMT_NV12 ? base + base / 2U : base;
    }

    int setFormat(v4l2_format& f) noexcept {
        if (f.type != bufType()) {
            return -EINVAL;
        }
        if (multiPlanar) {
            pixelFormat = f.fmt.pix_mp.pixelformat;
            width = static_cast<std::int32_t>(f.fmt.pix_mp.width) & ~1; // drivers round sizes
            height = static_cast<std::int32_t>(f.fmt.pix_mp.height) & ~1;
            f.fmt.pix_mp.width = static_cast<std::uint32_t>(width);
            f.fmt.pix_mp.height = static_cast<std::uint32_t>(height);
            f.fmt.pix_mp.num_planes = 1;
            f.fmt.pix_mp.plane_fmt[0].bytesperline = static_cast<std::uint32_t>(bytesPerLine());
            f.fmt.pix_mp.plane_fmt[0].sizeimage = static_cast<std::uint32_t>(sizeImage());
        } else {
            pixelFormat = f.fmt.pix.pixelformat;
            width = static_cast<std::int32_t>(f.fmt.pix.width) & ~1;
            height = static_cast<std::int32_t>(f.fmt.pix.height) & ~1;
            f.fmt.pix.width = static_cast<std::uint32_t>(width);
            f.fmt.pix.height = static_cast<std::uint32_t>(height);
            f.fmt.pix.bytesperline = static_cast<std::uint32_t>(bytesPerLine());
            f.fmt.pix.sizeimage = static_cast<std::uint32_t>(sizeImage());
        }
        return 0;
    }

    bool produceLocked(bool error, std::uint32_t skipSequence) {
        if (!streaming || incoming.empty()) {
            return false;
        }
        const std::uint32_t index = incoming.front();
        incoming.pop_front();
        sequence += skipSequence;
        if (fill) {
            fill(buffers[index].data(), bytesPerLine(), width, height, sequence);
        }
        state[index] = State::Done;
        const std::int64_t ts = nextTimestampNs != 0 ? nextTimestampNs : static_cast<std::int64_t>(sequence) * 1000000;
        ready.push_back(Done{index, sequence, error, ts});
        ++sequence;
        nextTimestampNs = 0;
        return true;
    }

    std::mutex mutex;
    std::vector<std::vector<std::uint8_t>> buffers;
    std::vector<State> state;
    std::deque<std::uint32_t> incoming;
    std::deque<Done> ready;
    std::uint32_t sequence = 0;
    std::int64_t nextTimestampNs = 0;
};

CameraConfig v4l2Config(std::int32_t w, std::int32_t h, std::uint32_t buffers = 4) {
    CameraConfig c;
    c.kind = SourceKind::Usb;
    c.resolution = {w, h};
    c.frameRate = {30, 1};
    c.bufferCount = buffers;
    c.shutter.mode = ShutterMode::GlobalShutter;
    return c;
}

void gradientFill(std::uint8_t* data, std::int32_t stride, std::int32_t w, std::int32_t h, std::uint32_t seq) {
    for (std::int32_t y = 0; y < h; ++y) {
        for (std::int32_t x = 0; x < w; ++x) {
            data[y * stride + x] = static_cast<std::uint8_t>(x + 3 * y + static_cast<std::int32_t>(seq));
        }
    }
}

} // namespace

QRV_TEST(V4l2Source, GreyIsZeroCopyAndBuffersCycle) {
    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    dev.linePadding = 16;
    dev.fill = gradientFill;
    V4l2FrameSource src(std::move(device));
    CameraConfig cfg = v4l2Config(65, 48, 3); // odd width: the driver rounds it
    cfg.setDeviceId("2");
    QRV_REQUIRE(src.open(cfg).isOk());
    QRV_CHECK(dev.lastPath == "/dev/video2");
    QRV_CHECK_EQ(src.config().resolution.width, 64);
    QRV_CHECK_EQ(src.config().format, PixelFormat::Gray8);
    QRV_CHECK_EQ(src.nativeFourcc(), fourcc("GREY"));
    QRV_CHECK(src.cardName() == "fake camera");
    QRV_CHECK(src.capabilities().zeroCopy);
    QRV_CHECK_EQ(src.config().bufferCount, 6U); // raised to what the threaded pipeline needs
    QRV_CHECK_EQ(src.capabilities().maxBuffersInFlight, 5U);
    QRV_CHECK_EQ(dev.mapped, 6U);

    FrameView f;
    QRV_CHECK_EQ(src.acquire(f, 0).code(), ErrorCode::NotStarted);
    QRV_REQUIRE(src.start().isOk());
    QRV_CHECK_EQ(dev.driverOwned(), 6U);
    QRV_CHECK_EQ(src.acquire(f, 0).code(), ErrorCode::Timeout);

    for (std::uint32_t k = 0; k < 10; ++k) {
        QRV_REQUIRE(dev.produce());
        QRV_REQUIRE(src.acquire(f, 1000000).isOk());
        const GrayView luma = f.luma();
        QRV_CHECK_EQ(luma.width(), 64);
        QRV_CHECK_EQ(luma.stride(), 64 + 16);
        // Zero copy: the view points into one of the mapped driver buffers.
        bool inDriverMemory = false;
        for (std::size_t i = 0; i < 6; ++i) {
            inDriverMemory = inDriverMemory || luma.data() == dev.bufferData(i);
        }
        QRV_CHECK(inDriverMemory);
        QRV_CHECK_EQ(luma.at(5, 7), static_cast<std::uint8_t>(5 + 21 + k));
        QRV_CHECK_EQ(f.metadata().frameIndex, static_cast<std::uint64_t>(k));
        QRV_CHECK_EQ(dev.driverOwned(), 5U);
        src.release(f.metadata().bufferToken);
        QRV_CHECK_EQ(dev.driverOwned(), 6U);
    }
    QRV_CHECK_EQ(src.framesCaptured(), 10U);
    QRV_CHECK_EQ(src.framesDropped(), 0U);
    src.close();
    QRV_CHECK_EQ(dev.mapped, 0U);
    QRV_CHECK(!dev.isOpen);
}

QRV_TEST(V4l2Source, DoubleAndStaleReleasesAreIgnored) {
    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    V4l2FrameSource src(std::move(device));
    QRV_REQUIRE(src.open(v4l2Config(32, 32, 4)).isOk());
    QRV_REQUIRE(src.start().isOk());
    QRV_REQUIRE(dev.produce());
    FrameView f;
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    const std::uint64_t token = f.metadata().bufferToken;
    const std::uint32_t before = dev.qbufCalls;
    src.release(token);
    src.release(token); // double release
    src.release(0);     // invalid
    src.release(token + 100);
    QRV_CHECK_EQ(dev.qbufCalls, before + 1U);

    // Hold a frame across a restart: its token must not requeue anything.
    QRV_REQUIRE(dev.produce());
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    const std::uint64_t held = f.metadata().bufferToken;
    src.stop();
    QRV_REQUIRE(src.start().isOk());
    const std::uint32_t afterRestart = dev.qbufCalls;
    src.release(held);
    QRV_CHECK_EQ(dev.qbufCalls, afterRestart);
    QRV_CHECK_EQ(dev.driverOwned(), 6U);
}

QRV_TEST(V4l2Source, CorruptFramesAndSequenceGapsCountAsDropped) {
    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    dev.fill = gradientFill;
    V4l2FrameSource src(std::move(device));
    QRV_REQUIRE(src.open(v4l2Config(32, 16, 4)).isOk());
    QRV_REQUIRE(src.start().isOk());
    QRV_REQUIRE(dev.produce(true)); // flagged corrupt: re-queued, never delivered
    QRV_REQUIRE(dev.produce(false, 2)); // two frames lost in the driver
    FrameView f;
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    QRV_CHECK_EQ(f.metadata().frameIndex, 3U);
    QRV_CHECK_EQ(src.framesDropped(), 3U);
    QRV_CHECK_EQ(src.framesCaptured(), 2U);
    QRV_CHECK_EQ(dev.driverOwned(), 5U); // the corrupt buffer went back
    src.release(f.metadata().bufferToken);
}

QRV_TEST(V4l2Source, FormatSelectionAndConversion) {
    {   // GREY preferred over packed YUV and raw Bayer.
        auto device = std::make_unique<FakeV4l2Device>();
        device->formats = {V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_SRGGB10, V4L2_PIX_FMT_GREY};
        V4l2FrameSource src(std::move(device));
        QRV_REQUIRE(src.open(v4l2Config(16, 16)).isOk());
        QRV_CHECK_EQ(src.nativeFourcc(), fourcc("GREY"));
        QRV_CHECK_EQ(src.supportedFourccs().size(), 3U);
    }
    {   // YUYV is converted into a slot; luma bytes survive exactly.
        auto device = std::make_unique<FakeV4l2Device>();
        FakeV4l2Device& dev = *device;
        dev.formats = {fourcc("MJPG"), V4L2_PIX_FMT_YUYV};
        dev.fill = [](std::uint8_t* d, std::int32_t stride, std::int32_t w, std::int32_t h, std::uint32_t) {
            for (std::int32_t y = 0; y < h; ++y) {
                for (std::int32_t x = 0; x < w; ++x) {
                    d[y * stride + 2 * x] = static_cast<std::uint8_t>(7 * x + y);
                    d[y * stride + 2 * x + 1] = 99;
                }
            }
        };
        V4l2FrameSource src(std::move(device));
        QRV_REQUIRE(src.open(v4l2Config(20, 10)).isOk());
        QRV_CHECK_EQ(src.nativeFourcc(), fourcc("YUYV"));
        QRV_CHECK(!src.capabilities().zeroCopy);
        QRV_REQUIRE(src.start().isOk());
        QRV_REQUIRE(dev.produce());
        FrameView f;
        QRV_REQUIRE(src.acquire(f, 0).isOk());
        QRV_CHECK_EQ(f.format(), PixelFormat::Gray8);
        QRV_CHECK_EQ(f.luma().at(4, 3), static_cast<std::uint8_t>(31));
        src.release(f.metadata().bufferToken);
    }
    {   // Raw Bayer 10-bit, forced through V4l2Options.
        auto device = std::make_unique<FakeV4l2Device>();
        FakeV4l2Device& dev = *device;
        dev.formats = {V4L2_PIX_FMT_GREY, V4L2_PIX_FMT_SRGGB10};
        dev.fill = [](std::uint8_t* d, std::int32_t stride, std::int32_t w, std::int32_t h, std::uint32_t) {
            for (std::int32_t y = 0; y < h; ++y) {
                for (std::int32_t x = 0; x < w; ++x) {
                    const std::uint16_t v = 600; // flat field, 10-bit
                    d[y * stride + 2 * x] = static_cast<std::uint8_t>(v & 0xFFU);
                    d[y * stride + 2 * x + 1] = static_cast<std::uint8_t>(v >> 8U);
                }
            }
        };
        V4l2Options opt;
        opt.preferredFourcc = fourcc("RG10");
        V4l2FrameSource src(std::move(device), opt);
        QRV_REQUIRE(src.open(v4l2Config(16, 8)).isOk());
        QRV_CHECK_EQ(src.nativeFourcc(), fourcc("RG10"));
        QRV_REQUIRE(src.start().isOk());
        QRV_REQUIRE(dev.produce());
        FrameView f;
        QRV_REQUIRE(src.acquire(f, 0).isOk());
        QRV_CHECK_EQ(f.luma().at(5, 5), 150); // 600 >> 2
        src.release(f.metadata().bufferToken);
    }
    {   // Compressed only: refused, with the offered list in the message.
        auto device = std::make_unique<FakeV4l2Device>();
        device->formats = {fourcc("MJPG"), fourcc("H264")};
        V4l2FrameSource src(std::move(device));
        QRV_CHECK_EQ(src.open(v4l2Config(16, 16)).code(), ErrorCode::UnsupportedFormat);
        QRV_CHECK(src.lastError().find("MJPG") != std::string_view::npos);
    }
}

QRV_TEST(V4l2Source, ManualExposureAndTimestamps) {
    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    dev.timestampFlags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
    V4l2FrameSource src(std::move(device));
    CameraConfig cfg = v4l2Config(16, 16);
    cfg.exposureNs = 2'000'000; // 2 ms = 20 x 100 us
    QRV_REQUIRE(src.open(cfg).isOk());
    QRV_CHECK_EQ(dev.exposureAuto, V4L2_EXPOSURE_MANUAL);
    QRV_CHECK_EQ(dev.exposureValue, 20);
    QRV_CHECK_EQ(src.appliedExposureNs(), 2'000'000);
    QRV_CHECK(src.capabilities().reportsExposure);
    QRV_REQUIRE(src.start().isOk());
    QRV_REQUIRE(dev.produce(false, 0, 5'000'000'000));
    FrameView f;
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    // Start-of-exposure stamp + exposure = readout start.
    QRV_CHECK_EQ(f.metadata().timestampNs, 5'002'000'000);
    QRV_CHECK_EQ(f.metadata().exposureNs, 2'000'000);
    QRV_CHECK(src.capabilities().hardwareTimestamps);
    src.release(f.metadata().bufferToken);

    // Out-of-range requests are clamped to the control's range.
    auto clampDev = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& cd = *clampDev;
    cd.exposureMin = 5;
    V4l2FrameSource clamped(std::move(clampDev));
    cfg.exposureNs = 100'000; // 1 unit < min 5
    QRV_REQUIRE(clamped.open(cfg).isOk());
    QRV_CHECK_EQ(cd.exposureValue, 5);
    QRV_CHECK_EQ(clamped.appliedExposureNs(), 500'000);

    // No exposure control: refuse instead of silently staying in auto.
    auto noCtrl = std::make_unique<FakeV4l2Device>();
    noCtrl->exposureControl = false;
    V4l2FrameSource refused(std::move(noCtrl));
    QRV_CHECK_EQ(refused.open(cfg).code(), ErrorCode::UnsupportedFeature);
    QRV_CHECK(!refused.lastError().empty());
}

QRV_TEST(V4l2Source, MultiPlanarNodesAndOpenErrors) {
    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    dev.multiPlanar = true;
    dev.fill = gradientFill;
    V4l2FrameSource src(std::move(device));
    QRV_REQUIRE(src.open(v4l2Config(32, 8)).isOk());
    QRV_REQUIRE(src.start().isOk());
    QRV_REQUIRE(dev.produce());
    FrameView f;
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    QRV_CHECK_EQ(f.luma().at(3, 2), 9);
    src.release(f.metadata().bufferToken);
    QRV_CHECK_EQ(dev.driverOwned(), 6U);

    auto denied = std::make_unique<FakeV4l2Device>();
    denied->openError = EACCES;
    V4l2FrameSource noAccess(std::move(denied));
    QRV_CHECK_EQ(noAccess.open(v4l2Config(32, 8)).code(), ErrorCode::DeviceError);
    QRV_CHECK(noAccess.lastError().find("video") != std::string_view::npos);

    auto one = std::make_unique<FakeV4l2Device>();
    one->grantedBuffers = 1;
    V4l2FrameSource tooFew(std::move(one));
    QRV_CHECK_EQ(tooFew.open(v4l2Config(32, 8)).code(), ErrorCode::OutOfMemory);
}

QRV_TEST(V4l2Source, ThreadedPipelineDecodesFromSimulatedCamera) {
    const GoldenSymbol& g = kGoldenSymbols[0];
    const ModuleMatrix m = loadGolden(g);
    GrayImage scene(320, 240, 205);
    renderSymbol(scene, m, placement(m.dimension(), {160.0F, 120.0F}, 4.0F, 0.15F));
    addNoise(scene, 3.0F, 5);

    auto device = std::make_unique<FakeV4l2Device>();
    FakeV4l2Device& dev = *device;
    dev.formats = {V4L2_PIX_FMT_SGRBG8};
    dev.autoProduce = 40;
    const std::vector<std::uint8_t> raw = mosaicOf(scene, 1, 0);
    dev.fill = [&raw](std::uint8_t* d, std::int32_t stride, std::int32_t w, std::int32_t h, std::uint32_t) {
        for (std::int32_t y = 0; y < h; ++y) {
            std::memcpy(d + y * stride, raw.data() + y * w, static_cast<std::size_t>(w));
        }
    };
    V4l2FrameSource src(std::move(device));
    QRV_REQUIRE(src.open(v4l2Config(320, 240, 4)).isOk());

    PipelineConfig cfg;
    cfg.threading = ThreadingModel::ThreeStage;
    cfg.arenas.detectBytes = std::size_t{16} << 20U;
    cfg.arenas.decodeBytes = std::size_t{4} << 20U;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    struct Counter final : IResultObserver {
        std::mutex mutex;
        std::vector<std::string> texts;
        void onDetection(const QrDetection& d) noexcept override {
            const std::lock_guard<std::mutex> lock(mutex);
            texts.emplace_back(d.decoded.text());
        }
        void onFrameProcessed(const FrameStats& /*stats*/) noexcept override {}
        void onError(ErrorCode /*code*/, std::uint64_t /*frameIndex*/) noexcept override {}
    } counter;
    QRV_REQUIRE(pipeline->addObserver(counter).isOk());
    QRV_REQUIRE(pipeline->start(src).isOk());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (std::chrono::steady_clock::now() < deadline && src.framesCaptured() < 40U) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    pipeline->stop();
    src.close();
    const PipelineStats s = pipeline->stats();
    std::printf("    [info] simulated V4L2 camera: captured %llu, processed %llu, decoded %llu\n",
                static_cast<unsigned long long>(src.framesCaptured()),
                static_cast<unsigned long long>(s.framesProcessed), static_cast<unsigned long long>(s.codesDecoded));
    QRV_CHECK_EQ(src.framesCaptured(), 40U);
    QRV_CHECK(s.codesDecoded > 0U);
    for (const std::string& t : counter.texts) {
        QRV_CHECK(t == std::string_view{g.expectedUtf8});
    }
    QRV_CHECK_EQ(dev.mapped, 0U);
}

#endif // __linux__
