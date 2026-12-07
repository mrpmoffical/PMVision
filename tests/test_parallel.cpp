// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 7: the fork-join executor and the guarantees built on it. Every
// parallel or SIMD path must produce exactly the serial scalar result, so
// thread count and CPU never change what the library reads.

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "pmvision/core/parallel.hpp"
#include "pmvision/core/simd.hpp"
#include "pmvision/decoding/qr_spec.hpp"
#include "pmvision/pipeline/component_factory.hpp"
#include "pmvision/pipeline/standard_pipeline.hpp"
#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"

#include "golden.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

GrayImage noisySymbolScene(std::int32_t w, std::int32_t h, std::uint64_t seed) {
    GrayImage img(w, h, 200);
    const ModuleMatrix m = makeSymbol(4, seed);
    renderSymbol(img, m, placement(m.dimension(), {static_cast<float>(w) * 0.4F, static_cast<float>(h) * 0.5F}, 5.0F,
                                   0.4F));
    // Illumination ramp + noise so the range term and every clipping regime matter.
    for (std::int32_t y = 0; y < h; ++y) {
        for (std::int32_t x = 0; x < w; ++x) {
            auto& p = img.pixels[static_cast<std::size_t>(y * w + x)];
            p = static_cast<std::uint8_t>(std::clamp(static_cast<std::int32_t>(p) - x / 16, 0, 255));
        }
    }
    addNoise(img, 6.0F, seed + 1);
    return img;
}

std::vector<std::uint8_t> threshold(const GrayImage& img, const ThresholdParams& p, IParallelExecutor* exec) {
    ArenaAllocator arena(std::size_t{32} << 20U);
    const auto ii = arena.allocateImage<std::uint32_t>(img.width + 1, img.height + 1);
    IntegralImageBuilder builder;
    (void)builder.build(img.view(), ii, {});
    std::vector<std::uint8_t> out(static_cast<std::size_t>(img.width * img.height), 7);
    AdaptiveThresholder t(p, exec);
    (void)t.binarize(img.view(), ii, MutableBinaryView{out.data(), img.width, img.height, img.width}, arena);
    return out;
}

} // namespace

QRV_TEST(Parallel, EveryTaskRunsExactlyOnce) {
    for (const std::size_t threads : {std::size_t{1}, std::size_t{2}, std::size_t{4}, std::size_t{7}}) {
        ThreadPoolExecutor pool(threads);
        QRV_CHECK_EQ(pool.concurrency(), threads);
        std::vector<std::atomic<std::uint32_t>> hits(257);
        for (std::uint32_t job = 0; job < 400; ++job) {
            const std::size_t count = (job * 37U) % 258U; // includes 0 and 1
            auto task = [&](std::size_t i) noexcept { hits[i].fetch_add(1, std::memory_order_relaxed); };
            pool.forEach(count, TaskRef{task});
            bool ok = true;
            for (std::size_t i = 0; i < hits.size(); ++i) {
                const std::uint32_t expected = i < count ? 1U : 0U;
                ok = ok && hits[i].exchange(0, std::memory_order_relaxed) == expected;
            }
            QRV_CHECK(ok);
        }
    }
    SerialExecutor serial;
    std::size_t sum = 0;
    auto add = [&](std::size_t i) noexcept { sum += i; };
    serial.forEach(5, TaskRef{add});
    QRV_CHECK_EQ(sum, 10U);
}

QRV_TEST(Parallel, RangesPartitionAndRespectTheGrain) {
    ThreadPoolExecutor pool(4);
    for (const std::int32_t total : {0, 1, 7, 100, 1000, 4097}) {
        for (const std::int32_t grain : {1, 16, 5000}) {
            std::vector<std::atomic<std::uint8_t>> seen(static_cast<std::size_t>(std::max(total, 1)));
            std::atomic<std::int32_t> chunks{0};
            std::atomic<std::int32_t> smallest{total};
            parallelRanges(&pool, total, grain, [&](std::int32_t b, std::int32_t e) noexcept {
                chunks.fetch_add(1);
                std::int32_t cur = smallest.load();
                while (e - b < cur && !smallest.compare_exchange_weak(cur, e - b)) {
                }
                for (std::int32_t i = b; i < e; ++i) {
                    seen[static_cast<std::size_t>(i)].fetch_add(1);
                }
            });
            bool once = true;
            for (std::int32_t i = 0; i < total; ++i) {
                once = once && seen[static_cast<std::size_t>(i)].load() == 1;
            }
            QRV_CHECK(once);
            QRV_CHECK(chunks.load() <= 8);
            if (chunks.load() > 1) {
                QRV_CHECK(smallest.load() >= grain);
            }
        }
    }
    QRV_CHECK_EQ(grainRows(1920), 69);
    QRV_CHECK_EQ(grainRows(0), kParallelGrainPixels);
    QRV_CHECK_EQ(grainRows(1 << 20), 1);
}

QRV_TEST(Parallel, IntegralSimdMatchesScalarAndBruteForce) {
    // Widths around the 16-pixel SIMD block, with a padded source stride.
    for (const std::int32_t w : {1, 7, 15, 16, 17, 31, 33, 64, 101}) {
        const std::int32_t h = 9;
        const std::int32_t stride = w + 5;
        std::vector<std::uint8_t> src(static_cast<std::size_t>(stride * h));
        std::uint32_t state = 12345;
        for (auto& v : src) {
            state = state * 1664525U + 1013904223U;
            v = static_cast<std::uint8_t>(state >> 24U);
        }
        const GrayView view{src.data(), w, h, stride};
        std::vector<std::uint32_t> a(static_cast<std::size_t>((w + 1) * (h + 1)));
        std::vector<std::uint32_t> b(a.size());
        std::vector<std::uint64_t> sa(a.size());
        std::vector<std::uint64_t> sb(a.size());
        IntegralImageBuilder builder;
        simd::forceScalar(true);
        QRV_REQUIRE(builder.build(view, MutableIntegralView{a.data(), w + 1, h + 1, w + 1},
                                  ImageView<std::uint64_t>{sa.data(), w + 1, h + 1, w + 1})
                        .isOk());
        simd::forceScalar(false);
        QRV_REQUIRE(builder.build(view, MutableIntegralView{b.data(), w + 1, h + 1, w + 1},
                                  ImageView<std::uint64_t>{sb.data(), w + 1, h + 1, w + 1})
                        .isOk());
        QRV_CHECK(a == b);
        QRV_CHECK(sa == sb);
        std::uint32_t brute = 0;
        for (std::int32_t y = 0; y < h; ++y) {
            for (std::int32_t x = 0; x < w; ++x) {
                brute += src[static_cast<std::size_t>(y * stride + x)];
            }
        }
        QRV_CHECK_EQ(b.back(), brute);
    }
}

QRV_TEST(Parallel, ThresholdersAreIdenticalForAnyThreadCount) {
    const GrayImage img = noisySymbolScene(1280, 720, 3);
    ThreadPoolExecutor pool(4);
    ThresholdParams bradley;
    ThresholdParams noRange;
    noRange.rangeFraction = 0.0F;
    ThresholdParams sauvola;
    sauvola.method = ThresholdMethod::Sauvola;
    for (const ThresholdParams& p : {bradley, noRange, sauvola}) {
        simd::forceScalar(true);
        const std::vector<std::uint8_t> reference = threshold(img, p, nullptr);
        simd::forceScalar(false);
        QRV_CHECK(threshold(img, p, nullptr) == reference);
        QRV_CHECK(threshold(img, p, &pool) == reference);
    }
}

QRV_TEST(Parallel, BlurAndDeblurAreIdenticalForAnyThreadCount) {
    const GrayImage img = noisySymbolScene(800, 600, 11);
    const GrayImage blurred = motionBlur(img, 7.0F, 0.3F);
    ThreadPoolExecutor pool(4);
    BlurAnalyzer serialBlur;
    BlurAnalyzer parallelBlur(BlurParams{}, &pool);
    for (const Point2f hint : {Point2f{0.0F, 0.0F}, Point2f{30.0F, 10.0F}}) {
        const BlurEstimate a = serialBlur.analyze(blurred.view(), {}, hint);
        const BlurEstimate b = parallelBlur.analyze(blurred.view(), {}, hint);
        QRV_CHECK_EQ(a.lengthPx, b.lengthPx);
        QRV_CHECK_EQ(a.angleRad, b.angleRad);
        QRV_CHECK_EQ(a.sharpness, b.sharpness);
        QRV_CHECK_EQ(a.anisotropy, b.anisotropy);
        QRV_CHECK_EQ(a.exceedsThreshold, b.exceedsThreshold);
    }
    DirectionalDeblurFilter serialDeblur;
    DirectionalDeblurFilter parallelDeblur(DeblurParams{}, &pool);
    ArenaAllocator arena(std::size_t{64} << 20U);
    std::vector<std::uint8_t> a(blurred.pixels.size());
    std::vector<std::uint8_t> b(blurred.pixels.size());
    const MutableGrayView va{a.data(), blurred.width, blurred.height, blurred.width};
    const MutableGrayView vb{b.data(), blurred.width, blurred.height, blurred.width};
    for (const float angle : {0.3F, 1.2F, 2.6F}) { // 1.2 rad takes the transposed path
        BlurEstimate e;
        e.lengthPx = 7.0F;
        e.angleRad = angle;
        QRV_REQUIRE(serialDeblur.apply(blurred.view(), va, e, arena).isOk());
        QRV_REQUIRE(parallelDeblur.apply(blurred.view(), vb, e, arena).isOk());
        QRV_CHECK(a == b);
    }
}

QRV_TEST(Parallel, FunctionMapAndMaskTileMatchTheSpec) {
    for (std::int32_t v = kMinVersion; v <= kMaxVersion; ++v) {
        const spec::FunctionModuleMap map(v);
        const std::int32_t dim = dimensionForVersion(v);
        std::int32_t mismatches = 0;
        for (std::int32_t y = 0; y < dim; ++y) {
            for (std::int32_t x = 0; x < dim; ++x) {
                mismatches += map.test(x, y) != spec::isFunctionModule(v, x, y) ? 1 : 0;
            }
        }
        QRV_CHECK_EQ(mismatches, 0);
    }
    for (std::uint8_t k = 0; k < 8; ++k) {
        const auto mask = static_cast<DataMask>(k);
        const spec::MaskTile tile(mask);
        std::int32_t mismatches = 0;
        for (std::int32_t y = 0; y < kMaxDimension; ++y) {
            for (std::int32_t x = 0; x < kMaxDimension; ++x) {
                mismatches += tile.test(x, y) != spec::maskBit(mask, x, y) ? 1 : 0;
            }
        }
        QRV_CHECK_EQ(mismatches, 0);
    }
}

QRV_TEST(Parallel, PipelineWithDetectWorkersReadsTheSameCodes) {
    const GoldenSymbol& g = kGoldenSymbols[2];
    const ModuleMatrix m = loadGolden(g);
    GrayImage scene(1280, 720, 210);
    renderSymbol(scene, m, placement(m.dimension(), {700.0F, 380.0F}, 5.0F, 0.25F));
    addNoise(scene, 4.0F, 21);
    const GrayImage blurred = motionBlur(scene, 6.0F, 0.2F);
    for (const GrayImage* img : std::array<const GrayImage*, 2>{&scene, &blurred}) {
        std::vector<std::string> texts;
        for (const std::uint32_t threads : {1U, 4U}) {
            PipelineConfig cfg;
            cfg.threading = ThreadingModel::Synchronous;
            cfg.detectThreads = threads;
            cfg.arenas.detectBytes = std::size_t{48} << 20U;
            cfg.arenas.decodeBytes = std::size_t{8} << 20U;
            cfg.shutter.mode = ShutterMode::GlobalShutter;
            std::unique_ptr<IQrPipeline> pipeline;
            QRV_REQUIRE(createPipeline(cfg, pipeline).isOk());
            struct Rec final : IResultObserver {
                std::string text;
                void onDetection(const QrDetection& d) noexcept override { text.assign(d.decoded.text()); }
                void onFrameProcessed(const FrameStats& /*s*/) noexcept override {}
                void onError(ErrorCode /*c*/, std::uint64_t /*f*/) noexcept override {}
            } rec;
            QRV_REQUIRE(pipeline->addObserver(rec).isOk());
            FrameMetadata meta;
            const FrameView f =
                *FrameView::fromContiguous(img->pixels, PixelFormat::Gray8, img->width, img->height, 0, meta);
            QRV_REQUIRE(pipeline->processFrame(f).isOk());
            texts.push_back(rec.text);
        }
        QRV_CHECK(texts[0] == std::string_view{g.expectedUtf8});
        QRV_CHECK(texts[1] == texts[0]);
    }
}
