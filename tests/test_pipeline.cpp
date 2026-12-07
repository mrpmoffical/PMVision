// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 5 pipeline tests: synchronous tracking with predicted ROIs,
// multiple codes, deduplication, rolling-shutter AutoDetect, the threaded
// three-stage pipeline with a memory source (buffer accounting, stop while
// running) and allocation discipline.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "pmvision/camera/memory_frame_source.hpp"
#include "pmvision/pipeline/component_factory.hpp"
#include "pmvision/pipeline/standard_pipeline.hpp"
#include "pmvision/tracking/kalman_tracker.hpp"

#include "alloc_counter.hpp"
#include "golden.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

constexpr TimestampNs kFramePeriodNs = 16'666'667; // 60 fps

const GoldenSymbol& golden(std::string_view label) {
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (label == g.label) {
            return g;
        }
    }
    return kGoldenSymbols[0];
}

/// Records everything; used from one thread at a time (decode thread).
class Recorder final : public IResultObserver {
public:
    struct Hit {
        std::string text;
        std::uint32_t trackId = 0;
        std::uint64_t frameIndex = 0;
        Point2f center{};
        bool fromRoi = false;
    };
    void onDetection(const QrDetection& d) noexcept override {
        Hit h;
        h.text.assign(d.decoded.text());
        h.trackId = d.trackId;
        h.frameIndex = d.frameIndex;
        h.center = (d.corners.corners[0] + d.corners.corners[2]) * 0.5F;
        h.fromRoi = d.fromPredictedRoi;
        hits.push_back(h);
    }
    void onFrameProcessed(const FrameStats& s) noexcept override {
        frames.push_back(s);
        processed.fetch_add(1, std::memory_order_release);
    }
    void onError(ErrorCode code, std::uint64_t /*frameIndex*/) noexcept override { errors.push_back(code); }
    void onFrameAnnotated(const FrameAnnotations& a) noexcept override { annotations.push_back(a); }

    std::vector<FrameAnnotations> annotations;
    std::vector<Hit> hits;
    std::vector<FrameStats> frames;
    std::vector<ErrorCode> errors;
    std::atomic<std::uint64_t> processed{0};
};

FrameView grayFrame(const GrayImage& img, TimestampNs t, std::uint64_t index) {
    FrameMetadata meta;
    meta.timestampNs = t;
    meta.frameIndex = index;
    return *FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, img.width, img.height, 0, meta);
}

/// Frame with one or more codes placed at given centres.
GrayImage renderFrame(std::int32_t w, std::int32_t h, const std::vector<const ModuleMatrix*>& codes,
                      const std::vector<Point2f>& centres, float modulePx, float rotation, std::uint64_t seed) {
    GrayImage img(w, h, 205);
    for (std::size_t i = 0; i < codes.size(); ++i) {
        renderSymbol(img, *codes[i], placement(codes[i]->dimension(), centres[i], modulePx, rotation));
    }
    addNoise(img, 3.0F, seed);
    return img;
}

PipelineConfig syncConfig() {
    PipelineConfig c;
    c.threading = ThreadingModel::Synchronous;
    c.arenas.detectBytes = std::size_t{48} << 20U;
    c.arenas.decodeBytes = std::size_t{8} << 20U;
    c.shutter.mode = ShutterMode::GlobalShutter;
    return c;
}

} // namespace

QRV_TEST(Pipeline, TracksMovingCodeWithPredictedRois) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    PipelineConfig cfg = syncConfig();
    cfg.deduplicateResults = false;
    cfg.fullScanIntervalFrames = 0;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());

    // 1500 px/s to the right with gentle deceleration, 60 fps.
    constexpr int kFrames = 30;
    std::vector<Point2f> truth;
    for (int k = 0; k < kFrames; ++k) {
        const float t = static_cast<float>(k) / 60.0F;
        const Point2f c{150.0F + 1500.0F * t - 600.0F * t * t, 240.0F + 40.0F * std::sin(6.0F * t)};
        truth.push_back(c);
        const GrayImage img = renderFrame(960, 480, {&m}, {c}, 4.0F, 0.2F, static_cast<std::uint64_t>(k + 1));
        QRV_REQUIRE(pipeline->processFrame(grayFrame(img, k * kFramePeriodNs, static_cast<std::uint64_t>(k))).isOk());
    }
    QRV_CHECK_EQ(rec.hits.size(), static_cast<std::size_t>(kFrames));
    std::size_t roiFrames = 0;
    float worst = 0.0F;
    for (const Recorder::Hit& h : rec.hits) {
        QRV_CHECK(h.text == std::string_view{g.expectedUtf8});
        QRV_CHECK_EQ(h.trackId, rec.hits.front().trackId);
        worst = std::max(worst, distance(h.center, truth[static_cast<std::size_t>(h.frameIndex)]));
    }
    for (const FrameStats& s : rec.frames) {
        roiFrames += s.usedPredictedRoi ? 1U : 0U;
    }
    std::printf("    [info] %zu/%d frames decoded, %zu scanned via predicted ROI, worst centre error %.2f px\n",
                rec.hits.size(), kFrames, roiFrames, static_cast<double>(worst));
    QRV_CHECK(rec.frames.front().fullFrameFallback);
    QRV_CHECK(roiFrames >= static_cast<std::size_t>(kFrames - 2));
    QRV_CHECK(worst < 2.0F);
    const PipelineStats st = pipeline->stats();
    QRV_CHECK_EQ(st.codesDecoded, static_cast<std::uint64_t>(kFrames));
    QRV_CHECK_EQ(st.framesProcessed, static_cast<std::uint64_t>(kFrames));
}

QRV_TEST(Pipeline, TwoCodesKeepSeparateTracksAndDeduplicate) {
    const ModuleMatrix a = loadGolden(golden("alnum_HELLO_WORLD_1Q"));
    const ModuleMatrix b = loadGolden(golden("eci4_iso8859_2"));
    PipelineConfig cfg = syncConfig();
    cfg.deduplicateResults = true;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());
    constexpr int kFrames = 20;
    for (int k = 0; k < kFrames; ++k) {
        const float t = static_cast<float>(k) / 60.0F;
        const Point2f ca{200.0F + 900.0F * t, 160.0F};
        const Point2f cb{760.0F - 900.0F * t, 340.0F};
        const GrayImage img = renderFrame(960, 480, {&a, &b}, {ca, cb}, 5.0F, -0.3F, static_cast<std::uint64_t>(k + 50));
        QRV_REQUIRE(pipeline->processFrame(grayFrame(img, k * kFramePeriodNs, static_cast<std::uint64_t>(k))).isOk());
    }
    // Deduplication: one callback per track and payload.
    QRV_CHECK_EQ(rec.hits.size(), std::size_t{2});
    if (rec.hits.size() == 2) {
        QRV_CHECK(rec.hits[0].trackId != rec.hits[1].trackId);
        QRV_CHECK(rec.hits[0].text != rec.hits[1].text);
    }
    QRV_CHECK_EQ(pipeline->stats().codesDecoded, static_cast<std::uint64_t>(2 * kFrames));
}

QRV_TEST(Pipeline, LosesTrackWhenCodeLeavesAndReacquires) {
    const ModuleMatrix m = loadGolden(golden("alnum_HELLO_WORLD_1Q"));
    PipelineConfig cfg = syncConfig();
    cfg.deduplicateResults = true;
    cfg.tracker.maxConsecutiveMisses = 2;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());
    int k = 0;
    auto frameWith = [&](bool present) {
        const GrayImage img = present ? renderFrame(640, 480, {&m}, {{320.0F, 240.0F}}, 5.0F, 0.0F, 3)
                                      : GrayImage(640, 480, 205);
        QRV_REQUIRE(pipeline->processFrame(grayFrame(img, k * kFramePeriodNs, static_cast<std::uint64_t>(k))).isOk());
        ++k;
    };
    for (int i = 0; i < 3; ++i) {
        frameWith(true);
    }
    for (int i = 0; i < 4; ++i) {
        frameWith(false); // lock lost after 3 misses
    }
    for (int i = 0; i < 3; ++i) {
        frameWith(true);
    }
    // Same payload, but a new track: reported again.
    QRV_REQUIRE(rec.hits.size() == 2U);
    QRV_CHECK(rec.hits[0].trackId != rec.hits[1].trackId);
    QRV_CHECK(rec.frames[7].fullFrameFallback);
}

QRV_TEST(Pipeline, AutoDetectRecognisesRollingShutterFromMotion) {
    const ModuleMatrix m = loadGolden(golden("version7_H"));
    PipelineConfig cfg = syncConfig();
    cfg.shutter = ShutterConfig{};
    cfg.shutter.mode = ShutterMode::AutoDetect;
    cfg.deduplicateResults = false;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());

    // Sensor: 1280x720, 25 us per line (18 ms readout), 30 fps. Code moves
    // horizontally at 2500 px/s and vertically at 300 px/s, so each frame
    // carries a shear of ~0.06 px per line.
    constexpr double kLineDelayS = 25e-6;
    constexpr TimestampNs kPeriod = 33'333'333;
    const Point2f start{300.0F, 360.0F};
    const Point2f velocity{2500.0F, 300.0F};
    constexpr int kFrames = 24;
    for (int k = 0; k < kFrames; ++k) {
        const TimestampNs t0 = k * kPeriod;
        RollingScene s;
        s.dim = m.dimension();
        s.modulePx = 4.0F;
        s.lineDelayS = kLineDelayS;
        s.refLine = 360.0F;
        s.velocity = velocity;
        s.angle = 0.15F;
        // Centre at the reference time t0 + refLine * dt.
        const double tRef = static_cast<double>(t0) * 1e-9 + 360.0 * kLineDelayS;
        const float x = start.x + velocity.x * static_cast<float>(std::fmod(tRef, 0.28));
        s.center = {x, start.y + velocity.y * static_cast<float>(std::fmod(tRef, 0.28)) - 40.0F};
        GrayImage img(1280, 720, 205);
        const auto half = static_cast<std::int32_t>(static_cast<float>(s.dim) * s.modulePx);
        const Rect region{static_cast<std::int32_t>(s.center.x) - half, static_cast<std::int32_t>(s.center.y) - half,
                          2 * half, 2 * half};
        renderSymbolMapped(img, m, [&](Point2f p) { return s.imageToModule(p); }, region, 30, 220, 2);
        addNoise(img, 2.0F, static_cast<std::uint64_t>(k + 7));
        QRV_REQUIRE(pipeline->processFrame(grayFrame(img, t0, static_cast<std::uint64_t>(k))).isOk());
    }
    const ShutterModel& shutter = pipeline->shutterModel();
    std::printf("    [info] AutoDetect after %d frames: %s, line delay %.1f us (true %.1f), evidence weight %.1f, "
                "%zu/%d decoded\n",
                kFrames, shutter.isRolling() ? "rolling" : "global", shutter.lineDelayNs() / 1000.0,
                kLineDelayS * 1e6, shutter.evidenceWeight(), rec.hits.size(), kFrames);
    QRV_CHECK(shutter.isRolling());
    QRV_CHECK(std::abs(shutter.lineDelayNs() - kLineDelayS * 1e9) < 0.25 * kLineDelayS * 1e9);
    QRV_CHECK(rec.hits.size() >= static_cast<std::size_t>(kFrames - 4));
}

QRV_TEST(Pipeline, ThreadedRunReleasesEveryBufferExactlyOnce) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    constexpr std::int32_t kW = 640;
    constexpr std::int32_t kH = 480;
    // Pre-rendered frames (rendering is slower than the pipeline).
    std::vector<GrayImage> frames;
    for (int k = 0; k < 12; ++k) {
        const float t = static_cast<float>(k) / 60.0F;
        frames.push_back(renderFrame(kW, kH, {&m}, {{200.0F + 400.0F * t, 240.0F}}, 4.0F, 0.1F,
                                     static_cast<std::uint64_t>(k + 100)));
    }
    for (const bool paced : {true, false}) {
        MemoryFrameSource source;
        CameraConfig cam;
        cam.format = PixelFormat::Gray8;
        cam.resolution = {kW, kH};
        cam.frameRate = {60, 1};
        cam.bufferCount = 6;
        cam.shutter.mode = ShutterMode::GlobalShutter;
        QRV_REQUIRE(source.open(cam).isOk());

        PipelineConfig cfg;
        cfg.threading = ThreadingModel::ThreeStage;
        cfg.arenas.detectBytes = std::size_t{32} << 20U;
        cfg.arenas.decodeBytes = std::size_t{8} << 20U;
        cfg.deduplicateResults = false;
        std::unique_ptr<IQrPipeline> pipeline;
        QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
        Recorder rec;
        QRV_REQUIRE(pipeline->addObserver(rec).isOk());
        QRV_REQUIRE(pipeline->start(source).isOk());
        QRV_CHECK(pipeline->running());
        QRV_CHECK_EQ(pipeline->addObserver(rec).code(), ErrorCode::AlreadyStarted);
        QRV_CHECK_EQ(pipeline->processFrame(grayFrame(frames[0], 0, 0)).code(), ErrorCode::AlreadyStarted);

        constexpr int kSubmit = 90;
        for (int k = 0; k < kSubmit; ++k) {
            const GrayImage& img = frames[static_cast<std::size_t>(k % 12)];
            QRV_REQUIRE(source.submit(img.pixels, k * kFramePeriodNs).isOk());
            if (paced) {
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            }
        }
        source.finish();
        // Wait until every acquired frame is accounted for.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
        while (std::chrono::steady_clock::now() < deadline) {
            const PipelineStats s = pipeline->stats();
            if (s.framesAcquired == kSubmit &&
                s.framesProcessed + s.framesDroppedCapture + s.framesDroppedDecode == s.framesAcquired) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        pipeline->stop();
        QRV_CHECK(!pipeline->running());
        const PipelineStats s = pipeline->stats();
        std::printf("    [info] %s: acquired %llu, processed %llu, dropped capture %llu / decode %llu, decoded %llu\n",
                    paced ? "paced" : "burst", static_cast<unsigned long long>(s.framesAcquired),
                    static_cast<unsigned long long>(s.framesProcessed),
                    static_cast<unsigned long long>(s.framesDroppedCapture),
                    static_cast<unsigned long long>(s.framesDroppedDecode),
                    static_cast<unsigned long long>(s.codesDecoded));
        QRV_CHECK_EQ(s.framesAcquired, static_cast<std::uint64_t>(kSubmit));
        QRV_CHECK_EQ(s.framesProcessed + s.framesDroppedCapture + s.framesDroppedDecode, s.framesAcquired);
        QRV_CHECK_EQ(source.outstanding(), 0U);
        QRV_CHECK_EQ(source.invalidReleases(), std::uint64_t{0});
        QRV_CHECK(s.codesDecoded > 0U);
        QRV_CHECK_EQ(rec.hits.size(), static_cast<std::size_t>(s.codesDecoded));
        for (const Recorder::Hit& h : rec.hits) {
            QRV_CHECK(h.text == std::string_view{g.expectedUtf8});
        }
        // Every processed frame holds the code; how many frames are dropped
        // depends on the build type and machine load, so it is not asserted.
        QRV_CHECK_EQ(s.codesDecoded, s.framesProcessed);
    }
}

QRV_TEST(Pipeline, StopWhileFramesAreInFlight) {
    const ModuleMatrix m = loadGolden(golden("byte_utf8_eci26"));
    const GrayImage img = renderFrame(640, 480, {&m}, {{320.0F, 240.0F}}, 4.0F, 0.0F, 1);
    for (int round = 0; round < 5; ++round) {
        MemoryFrameSource source;
        CameraConfig cam;
        cam.resolution = {640, 480};
        cam.bufferCount = 8;
        cam.shutter.mode = ShutterMode::GlobalShutter;
        QRV_REQUIRE(source.open(cam).isOk());
        PipelineConfig cfg;
        cfg.arenas.detectBytes = std::size_t{32} << 20U;
        cfg.arenas.decodeBytes = std::size_t{8} << 20U;
        std::unique_ptr<IQrPipeline> pipeline;
        QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
        QRV_REQUIRE(pipeline->start(source).isOk());
        std::atomic<bool> producing{true};
        std::thread producer([&] {
            for (int k = 0; producing.load(std::memory_order_relaxed); ++k) {
                if (!source.submit(img.pixels, k * kFramePeriodNs, 0, 5'000'000).isOk()) {
                    std::this_thread::yield();
                }
            }
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(20 + 15 * round));
        pipeline->stop(); // frames in every stage
        producing.store(false, std::memory_order_relaxed);
        producer.join();
        QRV_CHECK_EQ(source.outstanding(), 0U);
        QRV_CHECK_EQ(source.invalidReleases(), std::uint64_t{0});
        pipeline.reset(); // destructor after stop is a no-op
    }
}

QRV_TEST(Pipeline, RejectsSourcesWithTooFewBuffersAndInvalidConfig) {
    MemoryFrameSource source;
    CameraConfig cam;
    cam.resolution = {320, 240};
    cam.bufferCount = 3;
    QRV_REQUIRE(source.open(cam).isOk());
    PipelineConfig cfg;
    cfg.arenas.detectBytes = std::size_t{8} << 20U;
    cfg.arenas.decodeBytes = std::size_t{4} << 20U;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    QRV_CHECK_EQ(pipeline->start(source).code(), ErrorCode::InvalidArgument);
    QRV_CHECK(!pipeline->running());

    PipelineConfig bad;
    bad.maxCodesPerFrame = 0;
    std::unique_ptr<IQrPipeline> none;
    QRV_CHECK_EQ(createPipeline(bad, none).code(), ErrorCode::InvalidArgument);
    QRV_CHECK(none == nullptr);
}

QRV_TEST(Pipeline, InjectedComponentIsUsed) {
    // Partial injection: a tracker with a custom configuration in slot 0,
    // the factory fills the rest.
    PipelineConfig cfg = syncConfig();
    PipelineComponents c;
    TrackerParams p;
    p.maxConsecutiveMisses = 0;
    c.trackers[0] = std::make_unique<KalmanMotionTracker>(p);
    const IMotionTracker* injected = c.trackers[0].get();
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline, std::move(c)).isOk());
    QRV_CHECK(injected->params().maxConsecutiveMisses == 0U);
    const ModuleMatrix m = loadGolden(golden("alnum_HELLO_WORLD_1Q"));
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());
    const GrayImage img = renderFrame(640, 480, {&m}, {{320.0F, 240.0F}}, 5.0F, 0.0F, 3);
    QRV_REQUIRE(pipeline->processFrame(grayFrame(img, 0, 0)).isOk());
    QRV_CHECK_EQ(rec.hits.size(), std::size_t{1});
}

QRV_TEST(Pipeline, SynchronousSteadyStateDoesNotAllocate) {
    const ModuleMatrix m = loadGolden(golden("byte_utf8_eci26"));
    PipelineConfig cfg = syncConfig();
    cfg.deduplicateResults = false;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    std::vector<GrayImage> frames;
    for (int k = 0; k < 8; ++k) {
        frames.push_back(renderFrame(640, 480, {&m}, {{250.0F + 10.0F * static_cast<float>(k), 240.0F}}, 4.0F, 0.0F,
                                     static_cast<std::uint64_t>(k + 1)));
    }
    QRV_REQUIRE(pipeline->processFrame(grayFrame(frames[0], 0, 0)).isOk()); // warm-up
    const std::uint64_t before = heapAllocations();
    for (int k = 1; k < 8; ++k) {
        QRV_CHECK(pipeline->processFrame(grayFrame(frames[static_cast<std::size_t>(k)], k * kFramePeriodNs,
                                                   static_cast<std::uint64_t>(k)))
                      .isOk());
    }
    QRV_CHECK_EQ(heapAllocations() - before, std::uint64_t{0});
    QRV_CHECK_EQ(pipeline->stats().codesDecoded, std::uint64_t{8});
}

QRV_TEST(Pipeline, AnnotationsReportEveryFrameDespiteDeduplication) {
    const ModuleMatrix m = loadGolden(golden("alnum_HELLO_WORLD_1Q"));
    PipelineConfig cfg = syncConfig();
    cfg.deduplicateResults = true;
    std::unique_ptr<IQrPipeline> pipeline;
    QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
    Recorder rec;
    QRV_REQUIRE(pipeline->addObserver(rec).isOk());
    constexpr int kFrames = 12;
    constexpr float kModulePx = 6.0F;
    std::vector<Point2f> truth;
    for (int k = 0; k < kFrames; ++k) {
        const Point2f c{200.0F + 10.0F * static_cast<float>(k), 240.0F};
        truth.push_back(c);
        const GrayImage img = renderFrame(640, 480, {&m}, {c}, kModulePx, 0.0F, static_cast<std::uint64_t>(k + 7));
        QRV_REQUIRE(pipeline->processFrame(grayFrame(img, k * kFramePeriodNs, static_cast<std::uint64_t>(k))).isOk());
    }
    // Deduplication: one onDetection, but geometry for every frame.
    QRV_CHECK_EQ(rec.hits.size(), std::size_t{1});
    QRV_REQUIRE(rec.annotations.size() == static_cast<std::size_t>(kFrames));
    std::size_t withRoi = 0;
    for (std::size_t k = 0; k < rec.annotations.size(); ++k) {
        const FrameAnnotations& a = rec.annotations[k];
        QRV_CHECK_EQ(a.frameIndex, static_cast<std::uint64_t>(k));
        QRV_CHECK(a.frameSize == (Size2i{640, 480}));
        QRV_REQUIRE(a.symbols.size() == 1U);
        const SymbolAnnotation& sym = a.symbols[0];
        QRV_CHECK(sym.decoded);
        QRV_CHECK_EQ(sym.trackId, rec.hits.front().trackId);
        // Top-left finder centre of a 21-module symbol: centre - 7 modules.
        const Point2f tl{truth[k].x - 7.0F * kModulePx, truth[k].y - 7.0F * kModulePx};
        QRV_CHECK(distance(sym.finders[0], tl) < 1.5F);
        const Point2f centre = (sym.outline.corners[0] + sym.outline.corners[2]) * 0.5F;
        QRV_CHECK(distance(centre, truth[k]) < 1.5F);
        if (!a.predictedRois.empty()) {
            ++withRoi;
            QRV_CHECK(a.predictedRois[0].contains(Point2i{static_cast<std::int32_t>(truth[k].x), static_cast<std::int32_t>(truth[k].y)}));
        }
    }
    QRV_CHECK(rec.annotations.front().predictedRois.empty()); // First frame: full scan.
    QRV_CHECK(withRoi >= static_cast<std::size_t>(kFrames - 2));
}
