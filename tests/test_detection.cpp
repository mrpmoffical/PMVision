// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <vector>

#include "pmvision/decoding/qr_spec.hpp"
#include "pmvision/detection/alignment_pattern_detector.hpp"
#include "pmvision/detection/finder_pattern_detector.hpp"
#include "pmvision/detection/pyramid_scanner.hpp"
#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"
#include "pmvision/preprocessing/luma_extractor.hpp"
#include "pmvision/preprocessing/standard_preprocessor.hpp"

#include "alloc_counter.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

/// Complete detection stack wired by hand (what IComponentFactory will do in Phase 5).
struct Stack {
    LumaExtractor luma;
    IntegralImageBuilder integral;
    AdaptiveThresholder thresholder;
    BlurAnalyzer blur;
    DirectionalDeblurFilter deblur;
    StandardPreprocessor pre{luma, integral, thresholder, &blur, &deblur};
    FinderPatternDetector finder;
    FinderPatternGrouper grouper;
    AlignmentPatternDetector alignment;
    MultiScaleScanner scanner{luma, pre, finder, grouper};
    ArenaAllocator arena{std::size_t{64} << 20U};
};

struct Scene {
    GrayImage image;
    std::vector<Homography> placements;
    std::vector<ModuleMatrix> symbols;
};

Scene singleSymbol(std::int32_t w, std::int32_t h, std::int32_t version, Point2f center, float modulePx,
                   float rotation, float keystone = 0.0F, std::uint64_t seed = 7) {
    Scene s;
    s.image = GrayImage(w, h, 220);
    s.symbols.push_back(makeSymbol(version, seed));
    s.placements.push_back(placement(s.symbols.back().dimension(), center, modulePx, rotation, keystone));
    renderSymbol(s.image, s.symbols.back(), s.placements.back());
    return s;
}

FrameView grayFrame(const GrayImage& img) {
    return *FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, img.width, img.height, 0, {});
}

/// Detects finder patterns over the full image.
std::size_t detectFinders(Stack& st, const GrayImage& img, std::array<FinderPattern, kMaxFinderPatterns>& out) {
    const ScopedArenaRewind rewind(st.arena);
    PreprocessedFrame pf;
    if (!st.pre.process(grayFrame(img), {}, {}, st.arena, pf)) {
        return 0;
    }
    const auto n = st.finder.detect(pf.binary, pf.gray, {}, pf.blur, out, st.arena);
    return n ? *n : 0;
}

float nearest(const std::array<FinderPattern, kMaxFinderPatterns>& f, std::size_t n, Point2f p) {
    float best = 1e9F;
    for (std::size_t i = 0; i < n; ++i) {
        best = std::min(best, distance(f[i].center, p));
    }
    return best;
}

} // namespace

QRV_TEST(FinderDetector, SubPixelCentresUnderRotationAndPerspective) {
    Stack st;
    struct Case {
        float modulePx;
        float rotation;
        float keystone;
    };
    const std::array<Case, 5> cases{{{6.0F, 0.0F, 0.0F}, {4.0F, 0.26F, 0.0F}, {5.0F, 0.785F, 0.0F},
                                     {7.0F, -1.1F, 0.15F}, {3.0F, 2.0F, 0.1F}}};
    for (const Case& c : cases) {
        const Scene s = singleSymbol(640, 480, 3, {320.0F, 240.0F}, c.modulePx, c.rotation, c.keystone);
        std::array<FinderPattern, kMaxFinderPatterns> f{};
        const std::size_t n = detectFinders(st, s.image, f);
        float worst = 0.0F;
        for (std::int32_t k = 0; k < 3; ++k) {
            worst = std::max(worst, nearest(f, n, finderCenter(s.placements[0], s.symbols[0].dimension(), k)));
        }
        std::printf("    module %.1f rot %.2f keystone %.2f: %zu patterns, worst centre error %.3f px\n",
                    static_cast<double>(c.modulePx), static_cast<double>(c.rotation),
                    static_cast<double>(c.keystone), n, static_cast<double>(worst));
        // Random data modules may form extra 1:1:3:1:1 patterns; the grouper resolves them.
        QRV_CHECK(n >= 3U);
        // Chord midpoints are exact under affine maps; under strong
        // perspective they are biased (projective centre != chord midpoint).
        const float tol = c.keystone > 0.0F ? 0.12F * c.modulePx : 0.35F;
        QRV_CHECK(worst < tol);
    }
}

QRV_TEST(FinderDetector, ToleratesMotionBlur) {
    Stack st;
    const Scene s = singleSymbol(480, 480, 2, {240.0F, 240.0F}, 6.0F, 0.2F);
    for (const float angle : {0.0F, 0.9F, 1.5708F}) {
        const GrayImage blurred = motionBlur(s.image, 10.0F, angle);
        std::array<FinderPattern, kMaxFinderPatterns> f{};
        const std::size_t n = detectFinders(st, blurred, f);
        float worst = 0.0F;
        for (std::int32_t k = 0; k < 3; ++k) {
            worst = std::max(worst, nearest(f, n, finderCenter(s.placements[0], s.symbols[0].dimension(), k)));
        }
        std::printf("    blur 10 px @ %.2f rad: %zu patterns, worst centre error %.3f px\n",
                    static_cast<double>(angle), n, static_cast<double>(worst));
        QRV_CHECK(n >= 3U);
        QRV_CHECK(worst < 1.0F);
    }
}

QRV_TEST(FinderDetector, NoFalsePositivesOnTextureAndNoise) {
    Stack st;
    GrayImage img(320, 240, 200);
    // Stripes and checkerboard: periodic structure without 1:1:3:1:1 in 2D.
    for (std::int32_t y = 0; y < 240; ++y) {
        for (std::int32_t x = 0; x < 320; ++x) {
            const bool stripe = x < 160 && ((x / 5) % 2 == 0);
            const bool checker = x >= 160 && (((x / 4) + (y / 4)) % 2 == 0);
            img.pixels[static_cast<std::size_t>(y * 320 + x)] = (stripe || checker) ? 40 : 210;
        }
    }
    addNoise(img, 10.0F, 2);
    std::array<FinderPattern, kMaxFinderPatterns> f{};
    QRV_CHECK_EQ(detectFinders(st, img, f), 0U);
}

QRV_TEST(FinderGrouper, OrientationAndVersionForAllRotations) {
    Stack st;
    const std::array<std::int32_t, 4> versions{1, 4, 10, 25};
    for (const std::int32_t version : versions) {
        const float modulePx = version >= 10 ? 3.0F : 5.0F;
        for (std::int32_t quarter = 0; quarter < 4; ++quarter) {
            const float rot = static_cast<float>(quarter) * 0.5F * std::numbers::pi_v<float> + 0.12F;
            const Scene s = singleSymbol(720, 720, version, {360.0F, 360.0F}, modulePx, rot, 0.05F,
                                         static_cast<std::uint64_t>(version * 10 + quarter));
            std::array<FinderPattern, kMaxFinderPatterns> f{};
            const std::size_t n = detectFinders(st, s.image, f);
            std::array<QrCandidate, 4> c{};
            const auto g = st.grouper.group(std::span<const FinderPattern>{f.data(), n}, c);
            QRV_REQUIRE(g.hasValue());
            QRV_CHECK_EQ(*g, 1U);
            if (*g == 0) {
                continue;
            }
            const std::int32_t dim = s.symbols[0].dimension();
            const float etl = distance(c[0].topLeft.center, finderCenter(s.placements[0], dim, 0));
            const float etr = distance(c[0].topRight.center, finderCenter(s.placements[0], dim, 1));
            const float ebl = distance(c[0].bottomLeft.center, finderCenter(s.placements[0], dim, 2));
            QRV_CHECK(etl < 0.5F && etr < 0.5F && ebl < 0.5F);
            if (c[0].estimatedVersion != version) {
                std::printf("    version %d rot %d: estimated %d (module %.2f)\n", version, quarter,
                            c[0].estimatedVersion, static_cast<double>(c[0].moduleSize));
            }
            QRV_CHECK(std::abs(c[0].estimatedVersion - version) <= (version >= 10 ? 1 : 0));
            const Rect bb = c[0].boundingBox;
            const Point2f center = s.placements[0].map({static_cast<float>(dim) * 0.5F, static_cast<float>(dim) * 0.5F});
            QRV_CHECK(bb.contains({static_cast<std::int32_t>(center.x), static_cast<std::int32_t>(center.y)}));
        }
    }
}

QRV_TEST(FinderGrouper, TwoSymbolsInOneFrame) {
    Stack st;
    GrayImage img(800, 400, 220);
    const ModuleMatrix a = makeSymbol(2, 1);
    const ModuleMatrix b = makeSymbol(3, 2);
    const Homography ha = placement(a.dimension(), {200.0F, 200.0F}, 5.0F, 0.3F);
    const Homography hb = placement(b.dimension(), {600.0F, 200.0F}, 4.0F, -0.5F);
    renderSymbol(img, a, ha);
    renderSymbol(img, b, hb);
    std::array<FinderPattern, kMaxFinderPatterns> f{};
    const std::size_t n = detectFinders(st, img, f);
    QRV_CHECK_EQ(n, 6U);
    std::array<QrCandidate, 4> c{};
    const auto g = st.grouper.group(std::span<const FinderPattern>{f.data(), n}, c);
    QRV_REQUIRE(g.hasValue());
    QRV_CHECK_EQ(*g, 2U);
}

QRV_TEST(AlignmentDetector, LocatesPatternFromOffsetPrediction) {
    Stack st;
    for (const std::int32_t version : {2, 7, 15}) {
        const float modulePx = version >= 15 ? 4.0F : 6.0F;
        const Scene s = singleSymbol(720, 720, version, {360.0F, 360.0F}, modulePx, 0.35F, 0.08F);
        const ScopedArenaRewind rewind(st.arena);
        PreprocessedFrame pf;
        QRV_REQUIRE(st.pre.process(grayFrame(s.image), {}, {}, st.arena, pf).isOk());
        // Bottom-right alignment pattern.
        const spec::AlignmentCoordinates coords = spec::alignmentCoordinates(version);
        const auto last = static_cast<float>(coords.back());
        const Point2f truth = s.placements[0].map({last + 0.5F, last + 0.5F});
        const Point2f predicted = truth + Point2f{1.5F * modulePx, -1.0F * modulePx};
        const auto r = st.alignment.locate(pf.binary, pf.gray, predicted, modulePx, 4.0F);
        QRV_REQUIRE(r.hasValue());
        const float err = distance(r->center, truth);
        std::printf("    version %d: alignment error %.3f px\n", version, static_cast<double>(err));
        QRV_CHECK(err < 0.5F);
        QRV_CHECK(std::abs(r->moduleSize - modulePx) < 0.25F * modulePx);
    }
}

QRV_TEST(AlignmentDetector, NotFoundOnBlankArea) {
    Stack st;
    const GrayImage blank(200, 200, 210);
    const ScopedArenaRewind rewind(st.arena);
    PreprocessedFrame pf;
    QRV_REQUIRE(st.pre.process(grayFrame(blank), {}, {}, st.arena, pf).isOk());
    QRV_CHECK(st.alignment.locate(pf.binary, pf.gray, {100.0F, 100.0F}, 5.0F, 4.0F).error() == ErrorCode::NotFound);
}

QRV_TEST(MultiScaleScanner, LargeSmallAndRoi) {
    Stack st;
    // Large symbol: found at a coarse level and refined at full resolution.
    {
        const Scene s = singleSymbol(1280, 720, 2, {600.0F, 380.0F}, 16.0F, 0.4F);
        ScanRequest req;
        std::array<QrCandidate, kMaxCandidates> out{};
        const auto n = st.scanner.scan(grayFrame(s.image), req, {}, out, st.arena);
        QRV_REQUIRE(n.hasValue());
        QRV_CHECK_EQ(*n, 1U);
        if (*n == 1) {
            const float err = distance(out[0].topLeft.center, finderCenter(s.placements[0], 25, 0));
            std::printf("    large: level %d, TL error %.3f px\n", out[0].pyramidLevel, static_cast<double>(err));
            QRV_CHECK(out[0].pyramidLevel >= 1);
            QRV_CHECK(err < 0.5F);
        }
    }
    // Small symbol: only resolvable at level 0.
    {
        const Scene s = singleSymbol(1280, 720, 1, {900.0F, 200.0F}, 2.5F, -0.3F);
        ScanRequest req;
        std::array<QrCandidate, kMaxCandidates> out{};
        const auto n = st.scanner.scan(grayFrame(s.image), req, {}, out, st.arena);
        QRV_REQUIRE(n.hasValue());
        QRV_CHECK_EQ(*n, 1U);
        if (*n == 1) {
            QRV_CHECK_EQ(out[0].pyramidLevel, 0);
            QRV_CHECK(distance(out[0].topLeft.center, finderCenter(s.placements[0], 21, 0)) < 0.5F);
        }
    }
    // ROI request: coordinates come back in frame space.
    {
        Scene s = singleSymbol(1280, 720, 3, {300.0F, 500.0F}, 5.0F, 0.2F);
        addNoise(s.image, 5.0F, 3);
        ScanRequest req;
        (void)req.regions.pushBack(Rect{150, 330, 320, 340});
        req.fullFrameFallback = false;
        std::array<QrCandidate, kMaxCandidates> out{};
        const auto n = st.scanner.scan(grayFrame(s.image), req, {}, out, st.arena);
        QRV_REQUIRE(n.hasValue());
        QRV_CHECK_EQ(*n, 1U);
        if (*n == 1) {
            QRV_CHECK(distance(out[0].bottomLeft.center, finderCenter(s.placements[0], 29, 2)) < 0.5F);
        }
        // A wrong ROI without fallback finds nothing.
        req.regions.clear();
        (void)req.regions.pushBack(Rect{900, 0, 300, 300});
        const auto none = st.scanner.scan(grayFrame(s.image), req, {}, out, st.arena);
        QRV_REQUIRE(none.hasValue());
        QRV_CHECK_EQ(*none, 0U);
    }
}

QRV_TEST(MultiScaleScanner, BlurredFastMovingSymbol) {
    Stack st;
    const Scene s = singleSymbol(960, 540, 4, {480.0F, 270.0F}, 6.0F, 0.15F);
    // 11 px of motion blur on 6 px modules (1.83 modules of smear). At 2
    // modules the 1-module finder rings sit on the spectral null of the box
    // kernel and are unrecoverable along the motion axis (see ARCHITECTURE.md).
    GrayImage blurred = motionBlur(s.image, 11.0F, 0.05F);
    addNoise(blurred, 3.0F, 8);
    std::array<QrCandidate, kMaxCandidates> out{};
    // Tracker provides the motion direction.
    const auto n = st.scanner.scan(grayFrame(blurred), ScanRequest{}, {1.0F, 0.05F}, out, st.arena);
    QRV_REQUIRE(n.hasValue());
    QRV_CHECK_EQ(*n, 1U);
    if (*n == 1) {
        const float err = distance(out[0].topLeft.center, finderCenter(s.placements[0], 33, 0));
        std::printf("    11 px motion blur: TL error %.3f px\n", static_cast<double>(err));
        QRV_CHECK(err < 1.0F);
    }
}

QRV_TEST(MultiScaleScanner, DetectsAllAnglesUpToOneAndHalfModulesOfBlur) {
    // 9 px blur on 6 px modules, noise sigma 3, three motion directions and
    // three symbol orientations: every case must be found with TL < 1 px.
    Stack st;
    std::int32_t found = 0;
    std::int32_t total = 0;
    for (const float motion : {0.05F, 0.8F, 1.5F}) {
        for (std::uint64_t seed = 0; seed < 3; ++seed) {
            const float rotation = 0.15F + 0.5F * static_cast<float>(seed);
            const Scene s = singleSymbol(640, 400, 3, {320.0F, 200.0F}, 6.0F, rotation, 0.0F, 11 + seed);
            GrayImage blurred = motionBlur(s.image, 9.0F, motion);
            addNoise(blurred, 3.0F, 20 + seed);
            std::array<QrCandidate, kMaxCandidates> out{};
            const auto n = st.scanner.scan(grayFrame(blurred), ScanRequest{}, {std::cos(motion), std::sin(motion)},
                                           out, st.arena);
            ++total;
            const std::int32_t dim = s.symbols[0].dimension();
            if (n && *n == 1 && distance(out[0].topLeft.center, finderCenter(s.placements[0], dim, 0)) < 1.0F) {
                ++found;
            } else {
                std::printf("    missed: motion %.2f rotation %.2f\n", static_cast<double>(motion),
                            static_cast<double>(rotation));
            }
        }
    }
    QRV_CHECK_EQ(found, total);
}

QRV_TEST(MultiScaleScanner, ZeroHeapAllocationsPerFrame) {
    Stack st;
    const Scene s = singleSymbol(1280, 720, 5, {640.0F, 360.0F}, 5.0F, 0.3F);
    const GrayImage blurred = motionBlur(s.image, 8.0F, 0.0F); // exercises the deblur path too
    const FrameView frame = grayFrame(blurred);
    std::array<QrCandidate, kMaxCandidates> out{};
    ScanRequest roi;
    (void)roi.regions.pushBack(Rect{400, 120, 480, 480});
    (void)st.scanner.scan(frame, ScanRequest{}, {}, out, st.arena); // warm-up
    const std::uint64_t before = heapAllocations();
    std::size_t found = 0;
    for (int i = 0; i < 5; ++i) {
        const auto a = st.scanner.scan(frame, ScanRequest{}, {}, out, st.arena);
        const auto b = st.scanner.scan(frame, roi, {}, out, st.arena);
        found += (a ? *a : 0) + (b ? *b : 0);
    }
    const std::uint64_t after = heapAllocations();
    QRV_CHECK_EQ(after - before, 0U);
    QRV_CHECK_EQ(found, 10U);
    QRV_CHECK_EQ(st.arena.used(), 0U); // every scan rewinds the arena
    std::printf("    arena high-water mark: %.2f MB\n", static_cast<double>(st.arena.highWaterMark()) / 1048576.0);
}
