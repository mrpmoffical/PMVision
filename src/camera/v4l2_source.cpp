// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/v4l2_source.hpp"

#if defined(__linux__)

#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace pmvision {

IV4l2Device::~IV4l2Device() = default;

namespace {

// ---------------------------------------------------------------------------
// System device
// ---------------------------------------------------------------------------

class SystemV4l2Device final : public IV4l2Device {
public:
    SystemV4l2Device() = default;
    ~SystemV4l2Device() override { close(); }

    int open(const char* path) noexcept override {
        close();
        const int fd = ::open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC); // NOLINT(cppcoreguidelines-pro-type-vararg)
        if (fd < 0) {
            return -errno;
        }
        fd_ = fd;
        return 0;
    }
    void close() noexcept override {
        if (fd_ >= 0) {
            (void)::close(fd_);
            fd_ = -1;
        }
    }
    int ioctl(unsigned long request, void* arg) noexcept override {
        for (;;) {
            if (::ioctl(fd_, request, arg) >= 0) { // NOLINT(cppcoreguidelines-pro-type-vararg)
                return 0;
            }
            if (errno != EINTR) {
                return -errno;
            }
        }
    }
    void* map(std::size_t length, std::int64_t offset) noexcept override {
        void* p = ::mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, static_cast<off_t>(offset));
        return p == MAP_FAILED ? nullptr : p; // NOLINT(cppcoreguidelines-pro-type-cstyle-cast)
    }
    void unmap(void* address, std::size_t length) noexcept override { (void)::munmap(address, length); }
    int waitReadable(int timeoutMs) noexcept override {
        pollfd p{};
        p.fd = fd_;
        p.events = POLLIN;
        for (;;) {
            const int r = ::poll(&p, 1, timeoutMs);
            if (r >= 0) {
                return r > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0 && (p.revents & POLLIN) == 0 ? -EIO
                                                                                                            : r;
            }
            if (errno != EINTR) {
                return -errno;
            }
        }
    }

private:
    int fd_ = -1;
};

// ---------------------------------------------------------------------------
// Formats
// ---------------------------------------------------------------------------

enum class Conversion : std::uint8_t { ZeroCopy, PackedLuma, Unpack16, Bayer };

struct FormatPlan {
    std::uint32_t fourcc = 0;
    std::int32_t rank = -1; ///< Lower is better; -1 = not supported.
    Conversion conversion = Conversion::ZeroCopy;
    PixelFormat zeroCopyFormat = PixelFormat::Gray8;
    std::int32_t lumaOffset = 0;
    std::int32_t bytesPerSample = 1;
    std::int32_t defaultShift = 0;
    BayerPattern bayer = BayerPattern::RGGB;
};

[[nodiscard]] FormatPlan planFor(std::uint32_t f) noexcept {
    FormatPlan p;
    p.fourcc = f;
    auto zeroCopy = [&](std::int32_t rank, PixelFormat pf) noexcept {
        p.rank = rank;
        p.conversion = Conversion::ZeroCopy;
        p.zeroCopyFormat = pf;
    };
    auto packed = [&](std::int32_t offset) noexcept {
        p.rank = 3;
        p.conversion = Conversion::PackedLuma;
        p.lumaOffset = offset;
        p.bytesPerSample = 2;
    };
    auto mono16 = [&](std::int32_t shift) noexcept {
        p.rank = 1;
        p.conversion = Conversion::Unpack16;
        p.bytesPerSample = 2;
        p.defaultShift = shift;
    };
    auto bayer = [&](BayerPattern b, std::int32_t bytes, std::int32_t shift) noexcept {
        p.rank = bytes == 1 ? 4 : 5;
        p.conversion = Conversion::Bayer;
        p.bayer = b;
        p.bytesPerSample = bytes;
        p.defaultShift = shift;
    };
    switch (f) {
    case V4L2_PIX_FMT_GREY: zeroCopy(0, PixelFormat::Gray8); break;
    case V4L2_PIX_FMT_Y16: mono16(8); break;
    case V4L2_PIX_FMT_Y12: mono16(4); break;
    case V4L2_PIX_FMT_Y10: mono16(2); break;
    case V4L2_PIX_FMT_NV12: zeroCopy(2, PixelFormat::NV12); break;
    case V4L2_PIX_FMT_NV21: zeroCopy(2, PixelFormat::NV21); break;
    case V4L2_PIX_FMT_YUV420: zeroCopy(2, PixelFormat::I420); break;
    case V4L2_PIX_FMT_YVU420: zeroCopy(2, PixelFormat::YV12); break;
    case V4L2_PIX_FMT_YUYV:
    case V4L2_PIX_FMT_YVYU: packed(0); break;
    case V4L2_PIX_FMT_UYVY:
    case V4L2_PIX_FMT_VYUY: packed(1); break;
    case V4L2_PIX_FMT_SRGGB8: bayer(BayerPattern::RGGB, 1, 0); break;
    case V4L2_PIX_FMT_SBGGR8: bayer(BayerPattern::BGGR, 1, 0); break;
    case V4L2_PIX_FMT_SGRBG8: bayer(BayerPattern::GRBG, 1, 0); break;
    case V4L2_PIX_FMT_SGBRG8: bayer(BayerPattern::GBRG, 1, 0); break;
    case V4L2_PIX_FMT_SRGGB10: bayer(BayerPattern::RGGB, 2, 2); break;
    case V4L2_PIX_FMT_SBGGR10: bayer(BayerPattern::BGGR, 2, 2); break;
    case V4L2_PIX_FMT_SGRBG10: bayer(BayerPattern::GRBG, 2, 2); break;
    case V4L2_PIX_FMT_SGBRG10: bayer(BayerPattern::GBRG, 2, 2); break;
    case V4L2_PIX_FMT_SRGGB12: bayer(BayerPattern::RGGB, 2, 4); break;
    case V4L2_PIX_FMT_SBGGR12: bayer(BayerPattern::BGGR, 2, 4); break;
    case V4L2_PIX_FMT_SGRBG12: bayer(BayerPattern::GRBG, 2, 4); break;
    case V4L2_PIX_FMT_SGBRG12: bayer(BayerPattern::GBRG, 2, 4); break;
    case V4L2_PIX_FMT_SRGGB16: bayer(BayerPattern::RGGB, 2, 8); break;
    case V4L2_PIX_FMT_SBGGR16: bayer(BayerPattern::BGGR, 2, 8); break;
    case V4L2_PIX_FMT_SGRBG16: bayer(BayerPattern::GRBG, 2, 8); break;
    case V4L2_PIX_FMT_SGBRG16: bayer(BayerPattern::GBRG, 2, 8); break;
    default: break;
    }
    return p;
}

[[nodiscard]] std::string fourccText(std::uint32_t f) {
    std::string s(4, ' ');
    for (std::size_t i = 0; i < 4; ++i) {
        const auto c = static_cast<char>((f >> (8U * i)) & 0xFFU);
        s[i] = (c >= 32 && c < 127) ? c : '?';
    }
    return s;
}

[[nodiscard]] std::string errnoText(int negErrno) {
    const int e = negErrno < 0 ? -negErrno : negErrno;
    std::array<char, 128> buf{};
    std::snprintf(buf.data(), buf.size(), "%s (errno %d)", std::strerror(e), e); // NOLINT
    return buf.data();
}

[[nodiscard]] std::int64_t steadyNowNs() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

constexpr std::uint32_t kMinBuffers = 2;
/// Requested at least: the threaded pipeline holds up to five frames
/// (kPipelineFramesInFlight) and the driver must keep one to fill.
constexpr std::uint32_t kRequestedBuffers = 6;
constexpr std::uint32_t kMaxBuffers = 32;
constexpr std::size_t kMaxFormats = 64;
constexpr std::uint64_t kIndexMask = 0xFFFFFFFFU;

struct BufferState {
    void* address = nullptr;
    std::size_t length = 0;
    std::atomic<bool> queued{false};
};

} // namespace

std::unique_ptr<IV4l2Device> makeSystemV4l2Device() { return std::make_unique<SystemV4l2Device>(); }

struct V4l2FrameSource::Impl {
    std::unique_ptr<IV4l2Device> device;
    V4l2Options options;
    CameraConfig config{};
    bool opened = false;
    bool streaming = false;
    bool mplane = false;
    std::uint32_t bufType = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    FormatPlan plan{};
    std::int32_t shift = 0;
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::int32_t bytesPerLine = 0;
    std::uint32_t sizeImage = 0;
    DurationNs exposureNs = 0;
    std::array<std::uint32_t, kMaxFormats> formats{};
    std::size_t formatCount = 0;
    std::string card;
    std::string lastError;

    std::uint32_t bufferCount = 0;
    std::unique_ptr<BufferState[]> buffers;            // NOLINT(cppcoreguidelines-avoid-c-arrays)
    std::vector<std::uint8_t> converted;               ///< bufferCount Gray8 slots (converting formats).
    std::atomic<std::uint32_t> generation{0};
    std::atomic<std::uint64_t> captured{0};
    std::atomic<std::uint64_t> dropped{0};
    std::atomic<int> streamErrno{0};
    std::atomic<bool> monotonicTimestamps{false};
    std::uint32_t lastSequence = 0;
    bool haveSequence = false;
    std::mutex queueMutex; ///< Serialises release() against stop()/close().

    [[nodiscard]] Status fail(ErrorCode code, const std::string& what) {
        lastError = what;
        return code;
    }

    [[nodiscard]] int xioctl(unsigned long request, void* arg) noexcept { return device->ioctl(request, arg); }

    /// Fills a v4l2_buffer (and its single plane for MPLANE nodes).
    void prepareBuffer(v4l2_buffer& b, v4l2_plane& plane, std::uint32_t index) const noexcept {
        b = v4l2_buffer{};
        plane = v4l2_plane{};
        b.type = bufType;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = index;
        if (mplane) {
            b.m.planes = &plane;
            b.length = 1;
        }
    }

    [[nodiscard]] int queue(std::uint32_t index) noexcept {
        v4l2_buffer b{};
        v4l2_plane plane{};
        prepareBuffer(b, plane, index);
        return xioctl(VIDIOC_QBUF, &b);
    }

    void unmapAll() noexcept {
        if (buffers) {
            for (std::uint32_t i = 0; i < bufferCount; ++i) {
                if (buffers[i].address != nullptr) {
                    device->unmap(buffers[i].address, buffers[i].length);
                    buffers[i].address = nullptr;
                }
            }
        }
        buffers.reset();
        bufferCount = 0;
        converted.clear();
        converted.shrink_to_fit();
    }

    [[nodiscard]] Status setExposure() {
        exposureNs = 0;
        if (config.exposureNs <= 0) {
            return Status::ok();
        }
        v4l2_queryctrl q{};
        q.id = V4L2_CID_EXPOSURE_ABSOLUTE;
        if (const int r = xioctl(VIDIOC_QUERYCTRL, &q); r < 0 || (q.flags & V4L2_CTRL_FLAG_DISABLED) != 0U) {
            return fail(ErrorCode::UnsupportedFeature,
                        "manual exposure requested but the node has no V4L2_CID_EXPOSURE_ABSOLUTE control; "
                        "set exposureNs = 0 or control exposure through the sensor's own stack");
        }
        v4l2_control autoCtrl{};
        autoCtrl.id = V4L2_CID_EXPOSURE_AUTO;
        autoCtrl.value = V4L2_EXPOSURE_MANUAL;
        (void)xioctl(VIDIOC_S_CTRL, &autoCtrl); // absent on nodes that are manual-only
        const double units = static_cast<double>(config.exposureNs) / 100000.0; // 100 us units
        const std::int32_t step = std::max(q.step, 1);
        auto value = static_cast<std::int64_t>(std::llround(units / step)) * step;
        value = std::clamp<std::int64_t>(value, q.minimum, q.maximum);
        v4l2_control c{};
        c.id = V4L2_CID_EXPOSURE_ABSOLUTE;
        c.value = static_cast<std::int32_t>(value);
        if (const int r = xioctl(VIDIOC_S_CTRL, &c); r < 0) {
            return fail(ErrorCode::UnsupportedFeature, "VIDIOC_S_CTRL(EXPOSURE_ABSOLUTE) failed: " + errnoText(r) +
                                                           (r == -EACCES || r == -EBUSY
                                                                ? " (exposure is locked: the driver may still be in "
                                                                  "automatic mode)"
                                                                : ""));
        }
        v4l2_control g{};
        g.id = V4L2_CID_EXPOSURE_ABSOLUTE;
        if (xioctl(VIDIOC_G_CTRL, &g) == 0) {
            c.value = g.value;
        }
        exposureNs = static_cast<DurationNs>(c.value) * 100000;
        return Status::ok();
    }

    void setFrameRate() noexcept {
        if (config.frameRate.numerator == 0) {
            return;
        }
        v4l2_streamparm p{};
        p.type = bufType;
        if (xioctl(VIDIOC_G_PARM, &p) < 0 || (p.parm.capture.capability & V4L2_CAP_TIMEPERFRAME) == 0U) {
            return;
        }
        p.parm.capture.timeperframe.numerator = config.frameRate.denominator;
        p.parm.capture.timeperframe.denominator = config.frameRate.numerator;
        if (xioctl(VIDIOC_S_PARM, &p) == 0 && p.parm.capture.timeperframe.numerator != 0) {
            config.frameRate.numerator = p.parm.capture.timeperframe.denominator;
            config.frameRate.denominator = p.parm.capture.timeperframe.numerator;
        }
    }

    [[nodiscard]] Status chooseFormat() {
        formatCount = 0;
        for (std::uint32_t i = 0; i < kMaxFormats; ++i) {
            v4l2_fmtdesc d{};
            d.index = i;
            d.type = bufType;
            if (xioctl(VIDIOC_ENUM_FMT, &d) < 0) {
                break;
            }
            formats[formatCount++] = d.pixelformat;
        }
        FormatPlan best{};
        for (std::size_t i = 0; i < formatCount; ++i) {
            const FormatPlan p = planFor(formats[i]);
            if (p.rank < 0) {
                continue;
            }
            if (options.preferredFourcc != 0) {
                if (formats[i] == options.preferredFourcc) {
                    best = p;
                    break;
                }
                continue;
            }
            if (best.rank < 0 || p.rank < best.rank) {
                best = p;
            }
        }
        if (best.rank < 0) {
            std::string list;
            for (std::size_t i = 0; i < formatCount; ++i) {
                list += (i == 0 ? "" : ", ") + fourccText(formats[i]);
            }
            return fail(ErrorCode::UnsupportedFormat,
                        options.preferredFourcc != 0
                            ? "requested format " + fourccText(options.preferredFourcc) +
                                  " is not offered or not supported; the node offers: " + list
                            : "no supported format (need GREY, Y10/Y12/Y16, NV12/NV21/YU12/YV12, YUYV/UYVY or raw "
                              "Bayer); the node offers: " + list);
        }
        plan = best;
        shift = options.sampleShift >= 0 ? options.sampleShift : plan.defaultShift;
        if (plan.bytesPerSample == 1) {
            shift = 0;
        }
        if (shift > 8) {
            return fail(ErrorCode::InvalidArgument, "V4l2Options::sampleShift must be in [0, 8]");
        }

        v4l2_format f{};
        f.type = bufType;
        if (mplane) {
            f.fmt.pix_mp.width = static_cast<std::uint32_t>(config.resolution.width);
            f.fmt.pix_mp.height = static_cast<std::uint32_t>(config.resolution.height);
            f.fmt.pix_mp.pixelformat = plan.fourcc;
            f.fmt.pix_mp.field = V4L2_FIELD_NONE;
            f.fmt.pix_mp.num_planes = 1;
        } else {
            f.fmt.pix.width = static_cast<std::uint32_t>(config.resolution.width);
            f.fmt.pix.height = static_cast<std::uint32_t>(config.resolution.height);
            f.fmt.pix.pixelformat = plan.fourcc;
            f.fmt.pix.field = V4L2_FIELD_NONE;
        }
        if (const int r = xioctl(VIDIOC_S_FMT, &f); r < 0) {
            return fail(ErrorCode::DeviceError, "VIDIOC_S_FMT(" + fourccText(plan.fourcc) + ") failed: " +
                                                    errnoText(r) + (r == -EBUSY ? " (another process is streaming)" : ""));
        }
        std::uint32_t pixelFormat = 0;
        if (mplane) {
            if (f.fmt.pix_mp.num_planes != 1) {
                return fail(ErrorCode::UnsupportedFormat, "multi-plane buffer layouts are not supported");
            }
            width = static_cast<std::int32_t>(f.fmt.pix_mp.width);
            height = static_cast<std::int32_t>(f.fmt.pix_mp.height);
            bytesPerLine = static_cast<std::int32_t>(f.fmt.pix_mp.plane_fmt[0].bytesperline);
            sizeImage = f.fmt.pix_mp.plane_fmt[0].sizeimage;
            pixelFormat = f.fmt.pix_mp.pixelformat;
        } else {
            width = static_cast<std::int32_t>(f.fmt.pix.width);
            height = static_cast<std::int32_t>(f.fmt.pix.height);
            bytesPerLine = static_cast<std::int32_t>(f.fmt.pix.bytesperline);
            sizeImage = f.fmt.pix.sizeimage;
            pixelFormat = f.fmt.pix.pixelformat;
        }
        if (pixelFormat != plan.fourcc) {
            return fail(ErrorCode::UnsupportedFormat, "driver replaced " + fourccText(plan.fourcc) + " by " +
                                                          fourccText(pixelFormat));
        }
        const std::int32_t minLine = width * (plan.conversion == Conversion::ZeroCopy ? 1 : plan.bytesPerSample);
        if (bytesPerLine == 0) {
            bytesPerLine = minLine;
        }
        if (width <= 0 || height <= 0 || bytesPerLine < minLine ||
            static_cast<std::uint64_t>(sizeImage) <
                static_cast<std::uint64_t>(bytesPerLine) * static_cast<std::uint64_t>(height)) {
            return fail(ErrorCode::DeviceError, "driver reported an inconsistent format (width " +
                                                    std::to_string(width) + ", height " + std::to_string(height) +
                                                    ", bytesperline " + std::to_string(bytesPerLine) + ", sizeimage " +
                                                    std::to_string(sizeImage) + ")");
        }
        config.resolution = Size2i{width, height};
        config.format = plan.conversion == Conversion::ZeroCopy ? plan.zeroCopyFormat : PixelFormat::Gray8;
        return Status::ok();
    }

    [[nodiscard]] Status allocateBuffers() {
        v4l2_requestbuffers req{};
        req.count = std::clamp(config.bufferCount, kRequestedBuffers, kMaxBuffers);
        req.type = bufType;
        req.memory = V4L2_MEMORY_MMAP;
        if (const int r = xioctl(VIDIOC_REQBUFS, &req); r < 0) {
            return fail(ErrorCode::DeviceError, "VIDIOC_REQBUFS failed: " + errnoText(r));
        }
        if (req.count < kMinBuffers) {
            return fail(ErrorCode::OutOfMemory, "driver granted " + std::to_string(req.count) + " buffers (need 2)");
        }
        bufferCount = std::min(req.count, kMaxBuffers);
        buffers = std::make_unique<BufferState[]>(bufferCount); // NOLINT(cppcoreguidelines-avoid-c-arrays)
        for (std::uint32_t i = 0; i < bufferCount; ++i) {
            v4l2_buffer b{};
            v4l2_plane plane{};
            prepareBuffer(b, plane, i);
            if (const int r = xioctl(VIDIOC_QUERYBUF, &b); r < 0) {
                return fail(ErrorCode::DeviceError, "VIDIOC_QUERYBUF failed: " + errnoText(r));
            }
            const std::size_t length = mplane ? plane.length : b.length;
            const std::int64_t offset = mplane ? plane.m.mem_offset : b.m.offset;
            if (length < static_cast<std::size_t>(bytesPerLine) * static_cast<std::size_t>(height)) {
                return fail(ErrorCode::DeviceError, "driver buffer smaller than one frame");
            }
            void* p = device->map(length, offset);
            if (p == nullptr) {
                return fail(ErrorCode::OutOfMemory, "mmap of driver buffer " + std::to_string(i) + " failed");
            }
            buffers[i].address = p;
            buffers[i].length = length;
        }
        if (plan.conversion != Conversion::ZeroCopy) {
            converted.assign(static_cast<std::size_t>(bufferCount) * static_cast<std::size_t>(width) *
                                 static_cast<std::size_t>(height),
                             0);
        }
        return Status::ok();
    }

    /// Converts or wraps buffer `index` (bytesUsed valid bytes) into `out`.
    [[nodiscard]] Status makeView(std::uint32_t index, std::size_t bytesUsed, const FrameMetadata& meta,
                                  FrameView& out) noexcept {
        const auto* data = static_cast<const std::uint8_t*>(buffers[index].address);
        const RawPlane raw{data, width, height, bytesPerLine};
        if (plan.conversion == Conversion::ZeroCopy) {
            const Result<FrameView> v =
                FrameView::fromContiguous({data, bytesUsed}, plan.zeroCopyFormat, width, height, bytesPerLine, meta);
            if (!v) {
                return v.status();
            }
            out = *v;
            return Status::ok();
        }
        const std::size_t slotBytes = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        std::uint8_t* slot = converted.data() + static_cast<std::size_t>(index) * slotBytes;
        const MutableGrayView dst{slot, width, height, width};
        Status s = Status::ok();
        switch (plan.conversion) {
        case Conversion::PackedLuma: s = packedLumaToGray(raw, plan.lumaOffset, dst); break;
        case Conversion::Unpack16: s = unpack16ToGray(raw, shift, dst); break;
        case Conversion::Bayer: s = bayerToGray(raw, plan.bayer, plan.bytesPerSample, shift, dst); break;
        case Conversion::ZeroCopy: break;
        }
        if (!s) {
            return s;
        }
        const Result<FrameView> v = FrameView::fromContiguous({slot, slotBytes}, PixelFormat::Gray8, width, height,
                                                              width, meta);
        if (!v) {
            return v.status();
        }
        out = *v;
        return Status::ok();
    }
};

V4l2FrameSource::V4l2FrameSource(std::unique_ptr<IV4l2Device> device, const V4l2Options& options)
    : impl_(std::make_unique<Impl>()) {
    impl_->device = device ? std::move(device) : makeSystemV4l2Device();
    impl_->options = options;
}

V4l2FrameSource::~V4l2FrameSource() { close(); }

Status V4l2FrameSource::open(const CameraConfig& config) {
    Impl& m = *impl_;
    m.lastError.clear();
    if (m.opened) {
        return m.fail(ErrorCode::AlreadyStarted, "already open");
    }
    if (const Status s = config.validate(); !s) {
        return m.fail(s.code(), "invalid CameraConfig");
    }
    m.config = config;
    std::string path(config.deviceIdView());
    if (path.empty()) {
        path = "/dev/video0";
    } else if (std::all_of(path.begin(), path.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        path = "/dev/video" + path;
    }
    if (const int r = m.device->open(path.c_str()); r < 0) {
        std::string hint;
        if (r == -EACCES || r == -EPERM) {
            hint = " (no permission: add the user to the 'video' group or adjust the udev rule)";
        } else if (r == -ENOENT || r == -ENODEV || r == -ENXIO) {
            hint = " (no such device: check `ls /dev/video*` and that the camera driver is loaded)";
        } else if (r == -EBUSY) {
            hint = " (device busy: another process has it open)";
        }
        return m.fail(ErrorCode::DeviceError, "open(" + path + ") failed: " + errnoText(r) + hint);
    }
    auto abort = [&](Status s) {
        m.unmapAll();
        m.device->close();
        return s;
    };

    v4l2_capability cap{};
    if (const int r = m.xioctl(VIDIOC_QUERYCAP, &cap); r < 0) {
        return abort(m.fail(ErrorCode::DeviceError, path + " is not a V4L2 device: " + errnoText(r)));
    }
    const std::uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) != 0U ? cap.device_caps : cap.capabilities;
    m.card.assign(reinterpret_cast<const char*>(cap.card), strnlen(reinterpret_cast<const char*>(cap.card),
                                                                  sizeof(cap.card)));
    if ((caps & V4L2_CAP_STREAMING) == 0U) {
        return abort(m.fail(ErrorCode::UnsupportedFeature, path + " does not support streaming I/O"));
    }
    if ((caps & V4L2_CAP_VIDEO_CAPTURE) != 0U) {
        m.mplane = false;
        m.bufType = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    } else if ((caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) != 0U) {
        m.mplane = true;
        m.bufType = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    } else {
        return abort(m.fail(ErrorCode::UnsupportedFeature,
                            path + " is not a video capture node (metadata or output node?)"));
    }
    if (const Status s = m.chooseFormat(); !s) {
        return abort(s);
    }
    m.setFrameRate();
    if (const Status s = m.setExposure(); !s) {
        return abort(s);
    }
    if (const Status s = m.allocateBuffers(); !s) {
        return abort(s);
    }
    m.config.bufferCount = m.bufferCount;
    m.opened = true;
    return Status::ok();
}

Status V4l2FrameSource::start() {
    Impl& m = *impl_;
    if (!m.opened) {
        return m.fail(ErrorCode::NotStarted, "start() before open()");
    }
    if (m.streaming) {
        return Status::ok();
    }
    const std::lock_guard<std::mutex> lock(m.queueMutex);
    m.generation.fetch_add(1, std::memory_order_acq_rel);
    for (std::uint32_t i = 0; i < m.bufferCount; ++i) {
        if (const int r = m.queue(i); r < 0) {
            return m.fail(ErrorCode::DeviceError, "VIDIOC_QBUF failed: " + errnoText(r));
        }
        m.buffers[i].queued.store(true, std::memory_order_release);
    }
    std::uint32_t type = m.bufType;
    if (const int r = m.xioctl(VIDIOC_STREAMON, &type); r < 0) {
        return m.fail(ErrorCode::DeviceError, "VIDIOC_STREAMON failed: " + errnoText(r) +
                                                  (r == -ENOSPC ? " (USB bandwidth exhausted: lower the resolution, "
                                                                  "frame rate or the number of cameras per port)"
                                                                : ""));
    }
    m.captured.store(0, std::memory_order_relaxed);
    m.dropped.store(0, std::memory_order_relaxed);
    m.streamErrno.store(0, std::memory_order_relaxed);
    m.haveSequence = false;
    m.streaming = true;
    return Status::ok();
}

void V4l2FrameSource::stop() noexcept {
    Impl& m = *impl_;
    if (!m.streaming) {
        return;
    }
    const std::lock_guard<std::mutex> lock(m.queueMutex);
    std::uint32_t type = m.bufType;
    (void)m.xioctl(VIDIOC_STREAMOFF, &type); // returns every buffer to user space
    for (std::uint32_t i = 0; i < m.bufferCount; ++i) {
        m.buffers[i].queued.store(false, std::memory_order_release);
    }
    // Outstanding tokens belong to the old generation from here on.
    m.generation.fetch_add(1, std::memory_order_acq_rel);
    m.streaming = false;
}

void V4l2FrameSource::close() noexcept {
    Impl& m = *impl_;
    if (!m.opened) {
        return;
    }
    stop();
    m.unmapAll();
    v4l2_requestbuffers req{};
    req.count = 0;
    req.type = m.bufType;
    req.memory = V4L2_MEMORY_MMAP;
    (void)m.xioctl(VIDIOC_REQBUFS, &req);
    m.device->close();
    m.opened = false;
}

Status V4l2FrameSource::acquire(FrameView& out, DurationNs timeoutNs) noexcept {
    Impl& m = *impl_;
    if (!m.streaming) {
        return ErrorCode::NotStarted;
    }
    const std::int64_t deadline = timeoutNs < 0 ? 0 : steadyNowNs() + timeoutNs;
    for (;;) {
        v4l2_buffer b{};
        v4l2_plane plane{};
        m.prepareBuffer(b, plane, 0);
        const int r = m.xioctl(VIDIOC_DQBUF, &b);
        if (r == -EAGAIN) {
            int waitMs = -1;
            if (timeoutNs >= 0) {
                const std::int64_t left = deadline - steadyNowNs();
                if (left <= 0) {
                    return ErrorCode::Timeout;
                }
                waitMs = static_cast<int>(std::min<std::int64_t>((left + 999999) / 1000000, 1 << 30));
            }
            const int w = m.device->waitReadable(waitMs);
            if (w == 0) {
                return ErrorCode::Timeout;
            }
            if (w < 0) {
                m.streamErrno.store(-w, std::memory_order_relaxed);
                return ErrorCode::DeviceError;
            }
            continue;
        }
        if (r < 0) {
            m.streamErrno.store(-r, std::memory_order_relaxed);
            return ErrorCode::DeviceError; // ENODEV: unplugged; EPIPE/EIO: stream failure
        }
        if (b.index >= m.bufferCount) {
            m.streamErrno.store(EINVAL, std::memory_order_relaxed);
            return ErrorCode::DeviceError;
        }
        m.buffers[b.index].queued.store(false, std::memory_order_release);
        m.captured.fetch_add(1, std::memory_order_relaxed);
        if (m.haveSequence && b.sequence > m.lastSequence + 1U) {
            m.dropped.fetch_add(b.sequence - m.lastSequence - 1U, std::memory_order_relaxed);
        }
        m.lastSequence = b.sequence;
        m.haveSequence = true;

        const std::size_t used = m.mplane ? plane.bytesused : b.bytesused;
        const std::size_t needed = static_cast<std::size_t>(m.bytesPerLine) * static_cast<std::size_t>(m.height);
        const std::size_t bytes = used == 0 ? m.buffers[b.index].length : used;
        if ((b.flags & V4L2_BUF_FLAG_ERROR) != 0U || bytes < needed) {
            m.dropped.fetch_add(1, std::memory_order_relaxed);
            const std::uint32_t gen = m.generation.load(std::memory_order_acquire);
            release((static_cast<std::uint64_t>(gen) << 32U) | (static_cast<std::uint64_t>(b.index) + 1U));
            continue;
        }

        FrameMetadata meta;
        const bool monotonic = (b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
        m.monotonicTimestamps.store(monotonic, std::memory_order_relaxed);
        if (monotonic) {
            meta.timestampNs = static_cast<TimestampNs>(b.timestamp.tv_sec) * 1000000000 +
                               static_cast<TimestampNs>(b.timestamp.tv_usec) * 1000;
            if ((b.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) == V4L2_BUF_FLAG_TSTAMP_SRC_SOE) {
                meta.timestampNs += m.exposureNs;
            }
        } else {
            meta.timestampNs = steadyNowNs();
        }
        meta.exposureNs = m.exposureNs;
        meta.frameIndex = b.sequence;
        const std::uint32_t gen = m.generation.load(std::memory_order_acquire);
        meta.bufferToken = (static_cast<std::uint64_t>(gen) << 32U) | (static_cast<std::uint64_t>(b.index) + 1U);
        if (const Status s = m.makeView(b.index, std::min(bytes, m.buffers[b.index].length), meta, out); !s) {
            release(meta.bufferToken);
            return s;
        }
        return Status::ok();
    }
}

void V4l2FrameSource::release(std::uint64_t bufferToken) noexcept {
    Impl& m = *impl_;
    const std::lock_guard<std::mutex> lock(m.queueMutex);
    const auto gen = static_cast<std::uint32_t>(bufferToken >> 32U);
    const std::uint64_t slot = bufferToken & kIndexMask;
    if (!m.streaming || gen != m.generation.load(std::memory_order_acquire) || slot == 0 || slot > m.bufferCount) {
        return;
    }
    const auto index = static_cast<std::uint32_t>(slot - 1U);
    if (m.buffers[index].queued.exchange(true, std::memory_order_acq_rel)) {
        return; // already queued (double release)
    }
    if (const int r = m.queue(index); r < 0) {
        m.buffers[index].queued.store(false, std::memory_order_release);
        m.streamErrno.store(-r, std::memory_order_relaxed);
    }
}

const CameraConfig& V4l2FrameSource::config() const noexcept { return impl_->config; }

FrameSourceCapabilities V4l2FrameSource::capabilities() const noexcept {
    FrameSourceCapabilities c;
    c.zeroCopy = impl_->plan.conversion == Conversion::ZeroCopy;
    c.hardwareTimestamps = impl_->monotonicTimestamps.load(std::memory_order_relaxed); // known after the first frame
    c.reportsExposure = impl_->exposureNs > 0;
    c.reportsLineDelay = false;
    c.maxBuffersInFlight = impl_->bufferCount > 0 ? impl_->bufferCount - 1U : 0U;
    return c;
}

std::string_view V4l2FrameSource::name() const noexcept { return "v4l2"; }
std::uint64_t V4l2FrameSource::framesCaptured() const noexcept {
    return impl_->captured.load(std::memory_order_relaxed);
}
std::uint64_t V4l2FrameSource::framesDropped() const noexcept { return impl_->dropped.load(std::memory_order_relaxed); }
DurationNs V4l2FrameSource::appliedExposureNs() const noexcept { return impl_->exposureNs; }
std::uint32_t V4l2FrameSource::nativeFourcc() const noexcept { return impl_->plan.fourcc; }
std::span<const std::uint32_t> V4l2FrameSource::supportedFourccs() const noexcept {
    return {impl_->formats.data(), impl_->formatCount};
}
std::string_view V4l2FrameSource::cardName() const noexcept { return impl_->card; }
std::string_view V4l2FrameSource::lastError() const noexcept { return impl_->lastError; }
int V4l2FrameSource::lastStreamErrno() const noexcept { return impl_->streamErrno.load(std::memory_order_relaxed); }

} // namespace pmvision

#endif // __linux__
