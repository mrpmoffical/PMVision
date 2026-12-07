// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// End-to-end pipeline latency: predicted-ROI tracking versus full-frame
// scanning, and threaded throughput with a memory frame source.
//
// A v4-Q code (33 modules, 4 px/module) moves across the frame at
// 1500 px/s with 60 fps timestamps. Frames are rendered before timing.
// Latencies come from the pipeline's own FrameStats (steady clock).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "pmvision/camera/memory_frame_source.hpp"
#include "pmvision/pipeline/standard_pipeline.hpp"

#include "golden.hpp"
#include "synthetic.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

constexpr TimestampNs kFramePeriodNs = 16'666'667;
constexpr int kFrames = 60;

const GoldenSymbol& golden(std::string_view label) {
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (label == g.label) {
            return g;
        }
    }
    return kGoldenSymbols[0];
}

class StatsCollector final : public IResultObserver {
public:
    void onDetection(const QrDetection& /*d*/) noexcept override { ++decoded; }
    void onFrameProcessed(const FrameStats& s) noexcept override {
        if (count < frames.size()) {
            frames[count++] = s;
        }
    }
    void onError(ErrorCode /*code*/, std::uint64_t /*frameIndex*/) noexcept override {}

    std::vector<FrameStats> frames = std::vector<FrameStats>(4096);
    std::size_t count = 0;
    std::atomic<std::uint64_t> decoded{0};
};

struct Percentiles {
    double mean = 0.0;
    double p50 = 0.0;
    double p99 = 0.0;
    double max = 0.0;
    std::size_t n = 0;
};

Percentiles percentiles(std::vector<double> v) {
    Percentiles p;
    p.n = v.size();
    if (v.empty()) {
        return p;
    }
    std::sort(v.begin(), v.end());
    double sum = 0.0;
    for (const double x : v) {
        sum += x;
    }
    p.mean = sum / static_cast<double>(v.size());
    p.p50 = v[v.size() / 2];
    p.p99 = v[std::min(v.size() - 1, v.size() * 99 / 100)];
    p.max = v.back();
    return p;
}

void printRow(const char* label, const Percentiles& p) {
    std::printf("  %-34s n=%4zu  mean %7.3f ms  p50 %7.3f ms  p99 %7.3f ms  max %7.3f ms\n", label, p.n, p.mean, p.p50,
                p.p99, p.max);
}

std::vector<GrayImage> renderSequence(std::int32_t w, std::int32_t h, const ModuleMatrix& m) {
    std::vector<GrayImage> seq;
    seq.reserve(kFrames);
    for (int k = 0; k < kFrames; ++k) {
        const float t = static_cast<float>(k) / 60.0F;
        const float span = static_cast<float>(w) - 320.0F;
        const float x = 160.0F + std::fmod(1500.0F * t, span);
        const Point2f c{x, static_cast<float>(h) * 0.5F + 60.0F * std::sin(5.0F * t)};
        GrayImage img(w, h, 205);
        renderSymbol(img, m, placement(m.dimension(), c, 4.0F, 0.25F));
        addNoise(img, 3.0F, static_cast<std::uint64_t>(k + 1));
        seq.push_back(std::move(img));
    }
    return seq;
}

PipelineConfig baseConfig() {
    PipelineConfig c;
    c.shutter.mode = ShutterMode::GlobalShutter;
    c.deduplicateResults = false;
    return c;
}

void runSynchronous(const char* title, const std::vector<GrayImage>& seq, bool tracking) {
    constexpr int kPasses = 5;
    std::vector<double> roi;
    std::vector<double> full;
    std::vector<double> detect;
    std::uint64_t decoded = 0;
    for (int pass = 0; pass < kPasses; ++pass) {
        PipelineConfig cfg = baseConfig();
        cfg.threading = ThreadingModel::Synchronous;
        cfg.enableTracking = tracking;
        std::unique_ptr<IQrPipeline> pipeline;
        if (!createPipeline(cfg, pipeline) || pipeline == nullptr) {
            std::printf("createPipeline failed\n");
            return;
        }
        StatsCollector stats;
        if (!pipeline->addObserver(stats)) {
            return;
        }
        for (int k = 0; k < kFrames; ++k) {
            const GrayImage& img = seq[static_cast<std::size_t>(k)];
            FrameMetadata meta;
            meta.timestampNs = k * kFramePeriodNs;
            meta.frameIndex = static_cast<std::uint64_t>(k);
            const FrameView f = *FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, img.width, img.height, 0, meta);
            (void)pipeline->processFrame(f);
        }
        for (std::size_t i = 0; i < stats.count; ++i) {
            const FrameStats& s = stats.frames[i];
            const double ms = static_cast<double>(s.endToEndNs) * 1.0e-6;
            (s.usedPredictedRoi ? roi : full).push_back(ms);
            detect.push_back(static_cast<double>(s.detectNs) * 1.0e-6);
        }
        decoded += stats.decoded.load();
    }
    std::printf("%s\n", title);
    if (!roi.empty()) {
        printRow("end-to-end, predicted-ROI frames", percentiles(roi));
    }
    printRow("end-to-end, full-frame frames", percentiles(full));
    printRow("detect stage, all frames", percentiles(detect));
    std::printf("  decoded %llu / %d frames\n", static_cast<unsigned long long>(decoded), kPasses * kFrames);
}

void runThreaded(const std::vector<GrayImage>& seq, int fps) {
    const GrayImage& first = seq.front();
    CameraConfig cam;
    cam.resolution = {first.width, first.height};
    cam.format = PixelFormat::Gray8;
    cam.bufferCount = 8;
    cam.shutter.mode = ShutterMode::GlobalShutter;
    MemoryFrameSource source;
    if (!source.open(cam)) {
        return;
    }
    PipelineConfig cfg = baseConfig();
    cfg.threading = ThreadingModel::ThreeStage;
    std::unique_ptr<IQrPipeline> pipeline;
    if (!createPipeline(cfg, pipeline) || pipeline == nullptr) {
        return;
    }
    StatsCollector stats;
    if (!pipeline->addObserver(stats) || !pipeline->start(source)) {
        return;
    }
    // Paced producer: one frame per period, like a free-running camera.
    // The sequence is replayed forward then backward so motion stays continuous.
    const int total = fps * 2;
    const auto period = std::chrono::nanoseconds(1'000'000'000LL / fps);
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < total; ++i) {
        const int cycle = i % (2 * kFrames - 2);
        const int k = cycle < kFrames ? cycle : 2 * kFrames - 2 - cycle;
        std::this_thread::sleep_until(t0 + period * i);
        (void)source.submit(seq[static_cast<std::size_t>(k)].pixels,
                            static_cast<TimestampNs>(i) * (1'000'000'000LL / fps));
    }
    source.finish();
    while (pipeline->stats().framesAcquired < source.framesSubmitted() && pipeline->running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    pipeline->stop();
    source.close();
    const PipelineStats st = pipeline->stats();
    std::vector<double> e2e;
    for (std::size_t i = 0; i < stats.count; ++i) {
        e2e.push_back(static_cast<double>(stats.frames[i].endToEndNs) * 1.0e-6);
    }
    std::printf("Threaded (3 stages), producer paced at %d fps, %d frames\n", fps, total);
    std::printf("  processed %llu frames in %.2f s = %.1f frames/s, dropped (latest-wins) %llu, decoded %llu\n",
                static_cast<unsigned long long>(st.framesProcessed), seconds,
                static_cast<double>(st.framesProcessed) / seconds,
                static_cast<unsigned long long>(st.framesDroppedCapture + st.framesDroppedDecode),
                static_cast<unsigned long long>(st.codesDecoded));
    printRow("capture -> decode done", percentiles(e2e));
}

} // namespace

int main() {
    const ModuleMatrix m = loadGolden(golden("byte_utf8_eci26"));
    for (const auto& [w, h] : {std::pair{1280, 720}, std::pair{1920, 1080}}) {
        std::printf("=== %dx%d, v4-Q, 4 px/module, 1500 px/s ===\n", w, h);
        const std::vector<GrayImage> seq = renderSequence(w, h, m);
        runSynchronous("Synchronous, tracking ON (full scan every 15th frame)", seq, true);
        runSynchronous("Synchronous, tracking OFF (every frame full scan)", seq, false);
        runThreaded(seq, 60);
        runThreaded(seq, 240);
    }
    return 0;
}
