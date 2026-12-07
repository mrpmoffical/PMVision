// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <atomic>
#include <cstdint>
#include <limits>
#include <string_view>
#include <vector>

#include "pmvision/camera/camera_config.hpp"
#include "pmvision/camera/frame_source.hpp"
#include "pmvision/camera/shutter_model.hpp"

#include "test_framework.hpp"

using namespace pmvision;

QRV_TEST(ShutterModel, GlobalHasNoDelay) {
    ShutterConfig cfg;
    cfg.mode = ShutterMode::GlobalShutter;
    cfg.lineDelayNs = 10000.0; // ignored
    const ShutterModel m(cfg, {1920, 1080});
    QRV_CHECK(!m.isRolling());
    QRV_CHECK_EQ(m.lineDelayNs(), 0.0);
    QRV_CHECK_EQ(m.captureTimeNs(1000, {5.0F, 900.0F}), 1000);
}

QRV_TEST(ShutterModel, RollingTimingAndDisplacement) {
    ShutterConfig cfg;
    cfg.mode = ShutterMode::RollingShutter;
    cfg.lineDelayNs = 10000.0; // 10 us / line
    const ShutterModel m(cfg, {1920, 1080});
    QRV_CHECK(m.isRolling());
    QRV_CHECK_NEAR(m.frameReadoutNs(), 10000.0 * 1079.0, 1e-6);
    // t(y) = t0 + dt * y
    QRV_CHECK_EQ(m.captureTimeNs(5'000'000, {0.0F, 100.0F}), 5'000'000 + 1'000'000);
    // v = 1000 px/s horizontally, 100 lines below reference -> 1 ms -> 1 px.
    const Point2f d = m.motionDisplacement({0.0F, 600.0F}, {1000.0F, 0.0F}, 500.0F);
    QRV_CHECK_NEAR(d.x, 1.0, 1e-4);
    QRV_CHECK_NEAR(d.y, 0.0, 1e-9);
}

QRV_TEST(ShutterModel, ReadoutDirections) {
    ShutterConfig cfg;
    cfg.mode = ShutterMode::RollingShutter;
    cfg.lineDelayNs = 1.0;
    cfg.direction = ReadoutDirection::BottomToTop;
    const ShutterModel b2t(cfg, {640, 480});
    QRV_CHECK_NEAR(b2t.lineIndex({0.0F, 479.0F}), 0.0, 1e-6);
    cfg.direction = ReadoutDirection::LeftToRight;
    const ShutterModel l2r(cfg, {640, 480});
    QRV_CHECK_EQ(l2r.lineCount(), 640);
    QRV_CHECK_NEAR(l2r.lineIndex({12.0F, 400.0F}), 12.0, 1e-6);
}

QRV_TEST(ShutterModel, AutoDetectConvergesToRolling) {
    ShutterConfig cfg; // AutoDetect, no prior
    const ShutterModel fresh(cfg, {1280, 720});
    QRV_CHECK(fresh.effectiveMode() == ShutterMode::GlobalShutter);

    ShutterModel m(cfg, {1280, 720});
    for (int i = 0; i < 20; ++i) {
        m.observeLineDelay(15000.0, 1.0); // 15 us * 719 lines = 10.8 ms readout
    }
    QRV_CHECK(m.effectiveMode() == ShutterMode::RollingShutter);
    QRV_CHECK_NEAR(m.lineDelayNs(), 15000.0, 1e-6);

    ShutterModel g(cfg, {1280, 720});
    for (int i = 0; i < 20; ++i) {
        g.observeLineDelay(i % 2 == 0 ? 200.0 : -150.0, 1.0); // noise around zero
    }
    QRV_CHECK(g.effectiveMode() == ShutterMode::GlobalShutter);
    g.observeLineDelay(std::numeric_limits<double>::quiet_NaN(), 1.0); // ignored
    QRV_CHECK(g.effectiveMode() == ShutterMode::GlobalShutter);
}

QRV_TEST(ShutterModel, Validation) {
    ShutterConfig cfg;
    QRV_CHECK(ShutterModel::validate(cfg).isOk());
    cfg.mode = ShutterMode::RollingShutter;
    QRV_CHECK(!ShutterModel::validate(cfg)); // rolling needs dt_row
    cfg.lineDelayNs = ShutterModel::lineDelayFromReadout(10'000'000, 1001);
    QRV_CHECK_NEAR(cfg.lineDelayNs, 10000.0, 1e-9);
    QRV_CHECK(ShutterModel::validate(cfg).isOk());
    cfg.evidenceDecay = 0.0;
    QRV_CHECK(!ShutterModel::validate(cfg));
}

QRV_TEST(CameraConfig, ValidationAndDeviceId) {
    CameraConfig c;
    c.resolution = {1920, 1080};
    c.frameRate = {60, 1};
    c.setDeviceId("/dev/video0");
    QRV_CHECK(c.deviceIdView() == "/dev/video0");
    QRV_CHECK(c.validate().isOk());
    QRV_CHECK_EQ(c.framePeriodNs(), 16'666'667);
    c.shutter.mode = ShutterMode::RollingShutter;
    c.shutter.lineDelayNs = 20000.0; // 21.6 ms readout > 16.7 ms frame period
    QRV_CHECK(!c.validate());
    c.shutter.lineDelayNs = 10000.0;
    QRV_CHECK(c.validate().isOk());
    const std::string_view longId(
        "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
        "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
    c.setDeviceId(longId);
    QRV_CHECK_EQ(c.deviceIdView().size(), CameraConfig::kMaxDeviceIdLength - 1);
}

namespace {

/// In-memory source used to verify that IFrameSource is implementable and
/// that the release protocol / FrameLease work as documented.
class MemorySource final : public IFrameSource {
public:
    explicit MemorySource(std::vector<std::uint8_t> pixels) : pixels_(std::move(pixels)) {}

    Status open(const CameraConfig& config) override {
        config_ = config;
        return config.validate();
    }
    Status start() override {
        started_ = true;
        return Status::ok();
    }
    void stop() noexcept override { started_ = false; }
    void close() noexcept override {}
    Status acquire(FrameView& out, DurationNs) noexcept override {
        if (!started_) {
            return ErrorCode::NotStarted;
        }
        FrameMetadata meta;
        meta.frameIndex = next_;
        meta.bufferToken = next_ + 100;
        ++next_;
        const auto r = FrameView::fromContiguous(pixels_, config_.format, config_.resolution.width,
                                                 config_.resolution.height, 0, meta);
        if (!r) {
            return r.status();
        }
        out = *r;
        outstanding_.fetch_add(1);
        return Status::ok();
    }
    void release(std::uint64_t token) noexcept override {
        if (token >= 100) {
            outstanding_.fetch_sub(1);
        }
    }
    const CameraConfig& config() const noexcept override { return config_; }
    FrameSourceCapabilities capabilities() const noexcept override { return {true, false, false, false, 4}; }
    std::string_view name() const noexcept override { return "memory"; }

    [[nodiscard]] int outstanding() const noexcept { return outstanding_.load(); }

private:
    std::vector<std::uint8_t> pixels_;
    CameraConfig config_{};
    std::uint64_t next_ = 0;
    std::atomic<int> outstanding_{0};
    bool started_ = false;
};

} // namespace

QRV_TEST(FrameSource, AcquireReleaseWithLease) {
    MemorySource src(std::vector<std::uint8_t>(64 * 48, 7));
    CameraConfig cfg;
    cfg.resolution = {64, 48};
    QRV_REQUIRE(src.open(cfg).isOk());
    FrameView f;
    QRV_CHECK(src.acquire(f, 0).code() == ErrorCode::NotStarted);
    QRV_REQUIRE(src.start().isOk());
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    QRV_CHECK_EQ(f.luma().at(3, 3), 7);
    {
        const FrameLease lease(src, f.metadata().bufferToken);
        QRV_CHECK_EQ(src.outstanding(), 1);
    }
    QRV_CHECK_EQ(src.outstanding(), 0);
    QRV_REQUIRE(src.acquire(f, 0).isOk());
    FrameLease lease(src, f.metadata().bufferToken);
    const std::uint64_t token = lease.dismiss();
    QRV_CHECK_EQ(src.outstanding(), 1);
    src.release(token);
    QRV_CHECK_EQ(src.outstanding(), 0);
}

QRV_TEST(CameraConfig, ExposureMustNotBeNegative) {
    pmvision::CameraConfig c;
    c.resolution = {640, 480};
    c.exposureNs = 0;
    QRV_CHECK(c.validate().isOk());
    c.exposureNs = 250'000;
    QRV_CHECK(c.validate().isOk());
    c.exposureNs = -1;
    QRV_CHECK(c.validate().code() == pmvision::ErrorCode::InvalidArgument);
}
