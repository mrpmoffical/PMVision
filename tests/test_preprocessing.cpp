// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <vector>

#include "pmvision/core/simd.hpp"
#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"
#include "pmvision/preprocessing/luma_extractor.hpp"
#include "pmvision/preprocessing/standard_preprocessor.hpp"

#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

struct Binarized {
    std::vector<std::uint8_t> bits;
    std::int32_t w = 0;
    std::int32_t h = 0;
    [[nodiscard]] BinaryView view() const { return {bits.data(), w, h, w}; }
};

Binarized binarize(const GrayImage& img, const ThresholdParams& params, ArenaAllocator& arena) {
    Binarized out;
    out.w = img.width;
    out.h = img.height;
    out.bits.assign(static_cast<std::size_t>(img.width * img.height), 0);
    const ScopedArenaRewind rewind(arena);
    const auto ii = arena.allocateImage<std::uint32_t>(img.width + 1, img.height + 1);
    IntegralImageBuilder builder;
    (void)builder.build(img.view(), ii, {});
    AdaptiveThresholder t(params);
    (void)t.binarize(img.view(), ii, MutableBinaryView{out.bits.data(), out.w, out.h, out.w}, arena);
    return out;
}

GrayImage symbolImage(std::int32_t version, float modulePx, float rotation, std::int32_t w, std::int32_t h,
                      Homography& placementOut, ModuleMatrix& modulesOut, std::uint64_t seed = 1) {
    GrayImage img(w, h, 220);
    modulesOut = makeSymbol(version, seed);
    placementOut = placement(modulesOut.dimension(), {static_cast<float>(w) * 0.5F, static_cast<float>(h) * 0.5F},
                             modulePx, rotation);
    renderSymbol(img, modulesOut, placementOut);
    return img;
}

[[nodiscard]] float angleError(float a, float b) {
    float d = std::fmod(std::abs(a - b), std::numbers::pi_v<float>);
    return std::min(d, std::numbers::pi_v<float> - d);
}

} // namespace

QRV_TEST(LumaExtractor, RgbBgrAndZeroCopyYuv) {
    // 2x1 RGB: pure red, pure white.
    const std::array<std::uint8_t, 6> rgb{255, 0, 0, 255, 255, 255};
    const auto f = FrameView::fromContiguous(rgb, PixelFormat::RGB24, 2, 1, 0, {});
    QRV_REQUIRE(f.hasValue());
    ArenaAllocator arena(1 << 16);
    LumaExtractor luma;
    GrayView g;
    QRV_REQUIRE(luma.extract(*f, {}, arena, g).isOk());
    QRV_CHECK_EQ(g.at(0, 0), (77 * 255 + 128) >> 8);
    QRV_CHECK_EQ(g.at(1, 0), 255);
    const auto fb = FrameView::fromContiguous(rgb, PixelFormat::BGR24, 2, 1, 0, {});
    QRV_REQUIRE(luma.extract(*fb, {}, arena, g).isOk());
    QRV_CHECK_EQ(g.at(0, 0), (29 * 255 + 128) >> 8); // first byte is blue for BGR

    std::vector<std::uint8_t> nv12(packedFrameSize(PixelFormat::NV12, 16, 8), 0);
    nv12[3 * 16 + 5] = 77;
    const auto fn = FrameView::fromContiguous(nv12, PixelFormat::NV12, 16, 8, 0, {});
    QRV_REQUIRE(fn.hasValue());
    const std::size_t used = arena.used();
    QRV_REQUIRE(luma.extract(*fn, Rect{4, 2, 8, 4}, arena, g).isOk());
    QRV_CHECK_EQ(arena.used(), used); // zero copy
    QRV_CHECK_EQ(g.width(), 8);
    QRV_CHECK_EQ(g.at(1, 1), 77);
}

QRV_TEST(IntegralImage, MatchesBruteForce) {
    GrayImage img(37, 23, 0);
    std::uint32_t s = 12345;
    for (std::uint8_t& p : img.pixels) {
        s = s * 1103515245U + 12345U;
        p = static_cast<std::uint8_t>(s >> 24U);
    }
    ArenaAllocator arena(1 << 20);
    const auto ii = arena.allocateImage<std::uint32_t>(38, 24);
    const auto sq = arena.allocateImage<std::uint64_t>(38, 24);
    IntegralImageBuilder b;
    QRV_REQUIRE(b.build(img.view(), ii, sq).isOk());
    std::size_t bad = 0;
    for (std::int32_t y = 0; y <= 23; ++y) {
        for (std::int32_t x = 0; x <= 37; ++x) {
            std::uint64_t sum = 0;
            std::uint64_t sumSq = 0;
            for (std::int32_t j = 0; j < y; ++j) {
                for (std::int32_t i = 0; i < x; ++i) {
                    const std::uint64_t v = img.pixels[static_cast<std::size_t>(j * 37 + i)];
                    sum += v;
                    sumSq += v * v;
                }
            }
            if (ii.at(x, y) != sum || sq.at(x, y) != sumSq) {
                ++bad;
            }
        }
    }
    QRV_CHECK_EQ(bad, 0U);
    QRV_CHECK(b.build(img.view(), arena.allocateImage<std::uint32_t>(37, 23), {}).code() == ErrorCode::InvalidArgument);
}

QRV_TEST(AdaptiveThresholder, BradleyRecoversModules) {
    Homography h;
    ModuleMatrix m;
    GrayImage img = symbolImage(4, 5.0F, 0.3F, 400, 400, h, m);
    addNoise(img, 6.0F, 3);
    ArenaAllocator arena(8 << 20);
    const Binarized b = binarize(img, ThresholdParams{}, arena);
    const double acc = moduleAccuracy(b.view(), m, h);
    std::printf("    bradley module accuracy %.4f\n", acc);
    QRV_CHECK(acc > 0.995);
}

QRV_TEST(AdaptiveThresholder, SauvolaHandlesIlluminationRamp) {
    Homography h;
    ModuleMatrix m;
    GrayImage img = symbolImage(3, 6.0F, -0.2F, 360, 360, h, m);
    applyIllumination(img, 0.35F, 1.1F);
    ArenaAllocator arena(8 << 20);
    ThresholdParams p;
    p.method = ThresholdMethod::Sauvola;
    const Binarized b = binarize(img, p, arena);
    const double acc = moduleAccuracy(b.view(), m, h);
    std::printf("    sauvola module accuracy %.4f\n", acc);
    QRV_CHECK(acc > 0.99);
    const Binarized br = binarize(img, ThresholdParams{}, arena);
    QRV_CHECK(moduleAccuracy(br.view(), m, h) > 0.99);
}

QRV_TEST(AdaptiveThresholder, SimdMatchesScalarBitExact) {
    Homography h;
    ModuleMatrix m;
    GrayImage img = symbolImage(6, 3.0F, 0.7F, 333, 251, h, m);
    addNoise(img, 12.0F, 9);
    ArenaAllocator arena(8 << 20);
    for (const std::int32_t window : {0, 15, 41, 255}) {
        ThresholdParams p;
        p.windowSize = window;
        simd::forceScalar(true);
        const Binarized scalar = binarize(img, p, arena);
        simd::forceScalar(false);
        const Binarized vec = binarize(img, p, arena);
        QRV_CHECK(scalar.bits == vec.bits);
    }
    std::printf("    active SIMD level: %.*s\n", static_cast<int>(simd::toString(simd::activeLevel()).size()),
                simd::toString(simd::activeLevel()).data());
}

QRV_TEST(AdaptiveThresholder, FlatRegionStaysLight) {
    GrayImage img(64, 64, 128);
    addNoise(img, 2.0F, 4);
    ArenaAllocator arena(1 << 20);
    const Binarized b = binarize(img, ThresholdParams{}, arena);
    std::size_t dark = 0;
    for (const std::uint8_t v : b.bits) {
        dark += v;
    }
    QRV_CHECK_EQ(dark, 0U);
    ThresholdParams bad;
    bad.bias = 1.5F;
    AdaptiveThresholder t(bad);
    const auto ii = arena.allocateImage<std::uint32_t>(65, 65);
    std::vector<std::uint8_t> out(64 * 64);
    QRV_CHECK(t.binarize(img.view(), ii, MutableBinaryView{out.data(), 64, 64, 64}, arena).code() ==
              ErrorCode::InvalidArgument);
}

QRV_TEST(BlurAnalyzer, SharpAndDirectionalBlur) {
    Homography h;
    ModuleMatrix m;
    const GrayImage sharp = symbolImage(5, 6.0F, 0.25F, 360, 360, h, m);
    BlurAnalyzer analyzer;
    const BlurEstimate s = analyzer.analyze(sharp.view(), {}, {});
    std::printf("    sharp: len %.2f sharp %.2f aniso %.2f\n", static_cast<double>(s.lengthPx),
                static_cast<double>(s.sharpness), static_cast<double>(s.anisotropy));
    QRV_CHECK(!s.exceedsThreshold);
    QRV_CHECK(s.lengthPx < 1.5F);

    const std::array<float, 4> angles{0.0F, 0.6F, 1.5708F, 2.4F};
    for (const float a : angles) {
        for (const float len : {6.0F, 12.0F}) {
            const GrayImage blurred = motionBlur(sharp, len, a);
            const BlurEstimate e = analyzer.analyze(blurred.view(), {}, {});
            std::printf("    true len %.1f ang %.2f -> len %.2f ang %.2f sharp %.2f exceeds %d\n",
                        static_cast<double>(len), static_cast<double>(a), static_cast<double>(e.lengthPx),
                        static_cast<double>(e.angleRad), static_cast<double>(e.sharpness), e.exceedsThreshold ? 1 : 0);
            QRV_CHECK(std::abs(e.lengthPx - len) < 0.15F * len);
            QRV_CHECK(angleError(e.angleRad, a) < 0.15F);
            QRV_CHECK(e.exceedsThreshold);
            // With a motion hint the axis comes from the tracker.
            const BlurEstimate eh = analyzer.analyze(blurred.view(), {}, {std::cos(a), std::sin(a)});
            QRV_CHECK(angleError(eh.angleRad, a) < 1e-3F);
            QRV_CHECK(std::abs(eh.lengthPx - len) < 0.2F * len);
        }
    }
}

QRV_TEST(DeblurFilter, RestoresModulesUnderMotionBlur) {
    Homography h;
    ModuleMatrix m;
    const GrayImage sharp = symbolImage(3, 5.0F, 0.0F, 300, 300, h, m);
    const GrayImage blurred = motionBlur(sharp, 9.0F, 0.0F);
    ArenaAllocator arena(16 << 20);
    const double before = moduleAccuracy(binarize(blurred, {}, arena).view(), m, h);

    BlurAnalyzer analyzer;
    const BlurEstimate e = analyzer.analyze(blurred.view(), {}, {});
    DirectionalDeblurFilter filter;
    GrayImage restored(blurred.width, blurred.height, 0);
    QRV_REQUIRE(filter.apply(blurred.view(), restored.mutableView(), e, arena).isOk());
    const double after = moduleAccuracy(binarize(restored, {}, arena).view(), m, h);
    std::printf("    module accuracy blurred %.4f -> deblurred %.4f\n", before, after);
    QRV_CHECK(after >= before);
    QRV_CHECK(after > 0.98);
    QRV_CHECK(after - before > 0.05);
}

QRV_TEST(DeblurFilter, KernelMatchesReferenceMotionBlurAtAllAngles) {
    // The shear/prefix-sum kernel against the independent brute-force blur
    // of synthetic.cpp (4L bilinear samples per pixel) at axis-aligned,
    // diagonal and near-vertical angles (the latter use the transposed path).
    GrayImage tex(160, 120, 0);
    for (std::int32_t y = 0; y < tex.height; ++y) {
        for (std::int32_t x = 0; x < tex.width; ++x) {
            const double v = 128.0 + 60.0 * std::sin(0.31 * x + 0.17 * y) + 40.0 * std::cos(0.23 * y - 0.11 * x);
            tex.pixels[static_cast<std::size_t>(y * tex.width + x)] = static_cast<std::uint8_t>(std::lround(v));
        }
    }
    ArenaAllocator arena(16 << 20);
    const std::array<float, 7> angles{0.0F, 0.4F, 0.785F, 1.2F, 1.5708F, 2.0F, 2.9F};
    for (const float a : angles) {
        for (const float len : {3.0F, 7.5F, 14.0F}) {
            const GrayImage ref = motionBlur(tex, len, a);
            GrayImage out(tex.width, tex.height, 0);
            QRV_REQUIRE(applyMotionKernel(tex.view(), out.mutableView(), len, a, arena).isOk());
            double sum = 0.0;
            double worst = 0.0;
            std::int32_t n = 0;
            const auto margin = static_cast<std::int32_t>(std::ceil(len)) + 2;
            for (std::int32_t y = margin; y < tex.height - margin; ++y) {
                for (std::int32_t x = margin; x < tex.width - margin; ++x) {
                    const auto i = static_cast<std::size_t>(y * tex.width + x);
                    const double d = std::abs(static_cast<double>(out.pixels[i]) - ref.pixels[i]);
                    sum += d;
                    worst = std::max(worst, d);
                    ++n;
                }
            }
            const double mean = sum / n;
            if (mean > 0.5 || worst > 3.0) {
                std::printf("    angle %.3f len %.1f: mean %.3f worst %.3f\n", static_cast<double>(a),
                            static_cast<double>(len), mean, worst);
            }
            QRV_CHECK(mean < 0.5);
            QRV_CHECK(worst < 3.0);
        }
    }
    QRV_CHECK(arena.used() == 0);
}

QRV_TEST(DeblurFilter, NeverDegradesAtObliqueAngles) {
    // 1.8 and 2 modules of blur at oblique and near-vertical angles. Plain Van
    // Cittert lowered accuracy here (0.988 -> 0.945 at 1.3 rad); the Landweber
    // iteration must not, and must restore at least 97 % of the modules.
    for (const float a : {0.6F, 1.3F, 2.4F}) {
        for (const float len : {9.0F, 10.0F}) {
            Homography h;
            ModuleMatrix m;
            const GrayImage sharp = symbolImage(3, 5.0F, 0.2F, 300, 300, h, m);
            GrayImage blurred = motionBlur(sharp, len, a);
            addNoise(blurred, 2.0F, 3);
            ArenaAllocator arena(16 << 20);
            const double before = moduleAccuracy(binarize(blurred, {}, arena).view(), m, h);
            BlurAnalyzer analyzer;
            const BlurEstimate e = analyzer.analyze(blurred.view(), {}, {});
            DirectionalDeblurFilter filter;
            GrayImage restored(blurred.width, blurred.height, 0);
            QRV_REQUIRE(filter.apply(blurred.view(), restored.mutableView(), e, arena).isOk());
            const double after = moduleAccuracy(binarize(restored, {}, arena).view(), m, h);
            std::printf("    angle %.1f, %.0f px: module accuracy %.4f -> %.4f\n", static_cast<double>(a),
                        static_cast<double>(len), before, after);
            QRV_CHECK(after >= before);
            QRV_CHECK(after > 0.97);
        }
    }
}

QRV_TEST(StandardPreprocessor, RoiPipelineOnNv12) {
    Homography h;
    ModuleMatrix m;
    const GrayImage img = symbolImage(2, 6.0F, 0.1F, 320, 240, h, m);
    std::vector<std::uint8_t> nv12(packedFrameSize(PixelFormat::NV12, 320, 240), 128);
    std::copy(img.pixels.begin(), img.pixels.end(), nv12.begin());
    const auto frame = FrameView::fromContiguous(nv12, PixelFormat::NV12, 320, 240, 0, {});
    QRV_REQUIRE(frame.hasValue());
    LumaExtractor luma;
    IntegralImageBuilder ii;
    AdaptiveThresholder th;
    BlurAnalyzer ba;
    DirectionalDeblurFilter df;
    StandardPreprocessor pre(luma, ii, th, &ba, &df);
    ArenaAllocator arena(16 << 20);
    PreprocessedFrame pf;
    const Rect roi{60, 20, 200, 200};
    QRV_REQUIRE(pre.process(*frame, roi, {}, arena, pf).isOk());
    QRV_CHECK(pf.roi == roi);
    QRV_CHECK(pf.gray.data() == nv12.data() + 20 * 320 + 60); // zero-copy luma
    QRV_CHECK(!pf.deblurred);
    QRV_CHECK(moduleAccuracy(pf.binary, m, h, {roi.x, roi.y}) > 0.99);
}
