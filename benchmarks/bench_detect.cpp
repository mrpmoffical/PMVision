// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Preprocessing and pattern detection benchmarks on 1080p frames.
// Usage: pmvision_bench_detect [threads]   (default 1 = serial executor)

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>

#include "bench_harness.hpp"
#include "pmvision/pmvision.hpp"
#include "synthetic.hpp"

using namespace pmvision;
using namespace pmvision::test;

int main(int argc, char** argv) {
    constexpr std::int32_t kW = 1920;
    constexpr std::int32_t kH = 1080;
    const long requested = argc > 1 ? std::strtol(argv[1], nullptr, 10) : 1;
    const auto threads = static_cast<std::size_t>(requested < 1 ? 1 : (requested > 64 ? 64 : requested));
    std::unique_ptr<IParallelExecutor> pool;
    if (threads > 1) {
        pool = std::make_unique<ThreadPoolExecutor>(threads);
    }
    IParallelExecutor* const exec = pool.get();
    std::printf("pmvision detection benchmarks, %dx%d  (SIMD level: %.*s, threads: %zu)\n\n", kW, kH,
                static_cast<int>(simd::toString(simd::activeLevel()).size()), simd::toString(simd::activeLevel()).data(),
                threads);

    GrayImage scene(kW, kH, 210);
    const ModuleMatrix symbol = makeSymbol(5, 3);
    const Homography placementH = placement(symbol.dimension(), {1100.0F, 500.0F}, 6.0F, 0.3F);
    renderSymbol(scene, symbol, placementH);
    addNoise(scene, 4.0F, 1);
    const GrayImage blurred = motionBlur(scene, 8.0F, 0.1F);
    const GrayImage empty(kW, kH, 200);

    const FrameView frame = *FrameView::fromContiguous(scene.pixels, PixelFormat::Gray8, kW, kH, 0, {});
    const FrameView blurredFrame = *FrameView::fromContiguous(blurred.pixels, PixelFormat::Gray8, kW, kH, 0, {});
    const FrameView emptyFrame = *FrameView::fromContiguous(empty.pixels, PixelFormat::Gray8, kW, kH, 0, {});

    LumaExtractor luma;
    IntegralImageBuilder integral;
    AdaptiveThresholder bradley(ThresholdParams{}, exec);
    ThresholdParams sauvolaParams;
    sauvolaParams.method = ThresholdMethod::Sauvola;
    AdaptiveThresholder sauvola(sauvolaParams, exec);
    BlurAnalyzer blur(BlurParams{}, exec);
    DirectionalDeblurFilter deblur(DeblurParams{}, exec);
    StandardPreprocessor pre(luma, integral, bradley, &blur, &deblur);
    FinderPatternDetector finder;
    FinderPatternGrouper grouper;
    MultiScaleScanner scanner(luma, pre, finder, grouper);
    ArenaAllocator arena(std::size_t{128} << 20U);

    const MutableIntegralView ii = arena.allocateImage<std::uint32_t>(kW + 1, kH + 1);
    const MutableBinaryView bin = arena.allocateImage<std::uint8_t>(kW, kH);
    const ArenaAllocator::Marker base = arena.mark();

    bench::run("integral image 1080p", 50, 1, 3, [&] { (void)integral.build(scene.view(), ii, {}); });
    simd::forceScalar(true);
    bench::run("bradley-roth 1080p (scalar)", 50, 1, 3, [&] { (void)bradley.binarize(scene.view(), ii, bin, arena); });
    simd::forceScalar(false);
    bench::run("bradley-roth 1080p (dispatch)", 50, 1, 3, [&] { (void)bradley.binarize(scene.view(), ii, bin, arena); });
    bench::run("sauvola 1080p", 20, 1, 2, [&] {
        (void)sauvola.binarize(scene.view(), ii, bin, arena);
        arena.rewind(base);
    });
    bench::run("blur analysis 1080p", 50, 1, 3, [&] {
        const BlurEstimate e = blur.analyze(blurred.view(), {}, {});
        bench::doNotOptimize(e);
    });

    BlurEstimate oblique;
    oblique.lengthPx = 9.0F;
    oblique.angleRad = 0.2F;
    BlurEstimate steep = oblique;
    steep.angleRad = 1.3F; // transposed path
    const MutableGrayView restored = arena.allocateImage<std::uint8_t>(kW, kH);
    const ArenaAllocator::Marker withRestored = arena.mark();
    bench::run("motion kernel K 1080p (L=9)", 20, 1, 3, [&] {
        (void)applyMotionKernel(blurred.view(), restored, 9.0F, 0.2F, arena);
    });
    bench::run("deblur 1080p, L=9 px, 0.2 rad", 10, 1, 2, [&] {
        (void)deblur.apply(blurred.view(), restored, oblique, arena);
    });
    bench::run("deblur 1080p, L=9 px, 1.3 rad", 10, 1, 2, [&] {
        (void)deblur.apply(blurred.view(), restored, steep, arena);
    });
    oblique.lengthPx = 24.0F;
    bench::run("deblur 1080p, L=24 px, 0.2 rad", 10, 1, 2, [&] {
        (void)deblur.apply(blurred.view(), restored, oblique, arena);
    });
    arena.rewind(withRestored);

    std::array<QrCandidate, kMaxCandidates> out{};
    bench::run("scan full frame, code present", 30, 1, 3, [&] {
        const auto n = scanner.scan(frame, ScanRequest{}, {}, out, arena);
        bench::doNotOptimize(n);
    });
    bench::run("scan full frame, 8 px motion blur", 30, 1, 3, [&] {
        const auto n = scanner.scan(blurredFrame, ScanRequest{}, {}, out, arena);
        bench::doNotOptimize(n);
    });
    bench::run("scan full frame, no code (worst case)", 30, 1, 3, [&] {
        const auto n = scanner.scan(emptyFrame, ScanRequest{}, {}, out, arena);
        bench::doNotOptimize(n);
    });
    ScanRequest roi;
    (void)roi.regions.pushBack(Rect{900, 300, 400, 400});
    bench::run("scan predicted ROI 400x400", 200, 1, 5, [&] {
        const auto n = scanner.scan(frame, roi, {}, out, arena);
        bench::doNotOptimize(n);
    });
    bench::run("scan predicted ROI 400x400, blurred", 100, 1, 5, [&] {
        const auto n = scanner.scan(blurredFrame, roi, {}, out, arena);
        bench::doNotOptimize(n);
    });
    // Sanity: the timed scans must actually find the symbol.
    const auto sharpN = scanner.scan(frame, ScanRequest{}, {}, out, arena);
    const auto blurN = scanner.scan(blurredFrame, ScanRequest{}, {}, out, arena);
    const auto emptyN = scanner.scan(emptyFrame, ScanRequest{}, {}, out, arena);
    std::printf("\ncandidates found: sharp %zu, blurred %zu, empty %zu\n", sharpN ? *sharpN : 0U,
                blurN ? *blurN : 0U, emptyN ? *emptyN : 0U);
    std::printf("arena high-water mark: %.1f MB\n", static_cast<double>(arena.highWaterMark()) / 1048576.0);
    return 0;
}
