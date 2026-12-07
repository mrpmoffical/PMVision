// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 4 geometry and end-to-end tests: least-squares homography, sampling
// grid, module sampler, shutter compensation (global vs rolling, line-delay
// estimation), alignment-lattice refinement under lens distortion, and the
// full read chain (scanner -> QrSymbolReader -> decoder) on symbols produced
// by an independent encoder.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/decoding/bch.hpp"
#include "pmvision/decoding/bitstream_parser.hpp"
#include "pmvision/decoding/charset_converter.hpp"
#include "pmvision/decoding/function_info_reader.hpp"
#include "pmvision/decoding/reed_solomon_codec.hpp"
#include "pmvision/decoding/standard_qr_decoder.hpp"
#include "pmvision/detection/alignment_pattern_detector.hpp"
#include "pmvision/detection/finder_pattern_detector.hpp"
#include "pmvision/detection/pyramid_scanner.hpp"
#include "pmvision/geometry/grid_module_sampler.hpp"
#include "pmvision/geometry/shutter_compensators.hpp"
#include "pmvision/pipeline/symbol_reader.hpp"
#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"
#include "pmvision/preprocessing/luma_extractor.hpp"
#include "pmvision/preprocessing/standard_preprocessor.hpp"

#include "alloc_counter.hpp"
#include "golden.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

/// Complete read stack wired by hand (what IComponentFactory does in Phase 5).
struct ReadStack {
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

    BchDecoder formatCode{BchDecoder::Code::FormatInfo};
    BchDecoder versionCode{BchDecoder::Code::VersionInfo};
    FunctionInfoReader info{formatCode, versionCode};
    ReedSolomonDecoder rs;
    CharsetConverter charset;
    BitstreamParser parser{charset};
    QrDecoder decoder{info, rs, parser};

    GridModuleSampler sampler;
    GlobalShutterCompensator global;
    RollingShutterCompensator rolling;
    QrSymbolReader globalReader{pre, alignment, global, sampler, decoder};
    QrSymbolReader rollingReader{pre, alignment, rolling, sampler, decoder};
    ArenaAllocator arena{std::size_t{64} << 20U};
};

FrameView grayFrame(const GrayImage& img) {
    return *FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, img.width, img.height, 0, {});
}

/// Expected text: decode of the golden matrix itself (skips charsets that
/// are compiled out).
bool oracleText(ReadStack& st, const GoldenSymbol& g, std::string& text) {
    const ModuleMatrix m = loadGolden(g);
    QrDecodeResult r;
    st.arena.reset();
    if (!st.decoder.decode(m, {}, st.arena, r)) {
        return false;
    }
    text.assign(r.text());
    return true;
}

/// Scans the frame and reads the highest-scoring candidate.
Status scanAndRead(ReadStack& st, const GrayImage& img, QrSymbolReader& reader, const MotionEstimate& motion,
                   const ShutterModel& shutter, QrDecodeResult& out, SymbolGeometry* geom = nullptr,
                   std::int32_t versionOverride = 0) {
    st.arena.reset();
    std::array<QrCandidate, kMaxCandidates> cands{};
    const FrameView frame = grayFrame(img);
    const Result<std::size_t> n = st.scanner.scan(frame, ScanRequest{}, motion.velocityPxPerSec, cands, st.arena);
    if (!n || *n == 0) {
        return ErrorCode::NotFound;
    }
    QrCandidate c = cands[0];
    if (versionOverride != 0) {
        c.estimatedVersion = versionOverride;
    }
    return reader.read(frame, c, motion, shutter, st.arena, out, geom);
}

const GoldenSymbol* findGolden(std::string_view label) {
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (label == g.label) {
            return &g;
        }
    }
    return nullptr;
}

/// Max distance (modules) between grid module centres and true positions.
float gridErrorModules(const SamplingGrid& grid, const RollingScene& s) {
    float worst = 0.0F;
    for (std::int32_t y = 0; y < grid.dimension(); ++y) {
        for (std::int32_t x = 0; x < grid.dimension(); ++x) {
            const Point2f truth =
                s.moduleToImage({static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F});
            worst = std::max(worst, distance(grid.moduleCenter(x, y), truth));
        }
    }
    return worst / s.modulePx;
}

ShutterModel rollingShutter(double lineDelayNs, Size2i sensor) {
    ShutterConfig cfg;
    cfg.mode = ShutterMode::RollingShutter;
    cfg.lineDelayNs = lineDelayNs;
    return ShutterModel{cfg, sensor};
}

ShutterModel globalShutter(Size2i sensor) {
    ShutterConfig cfg;
    cfg.mode = ShutterMode::GlobalShutter;
    return ShutterModel{cfg, sensor};
}

} // namespace

// ---------------------------------------------------------------------------
// Units
// ---------------------------------------------------------------------------

QRV_TEST(Homography, LeastSquaresRecoversProjectiveMapAndRejectsDegenerateInput) {
    const Homography h = placement(37, {400.0F, 300.0F}, 6.0F, 0.5F, 0.2F);
    std::vector<Point2f> src;
    std::vector<Point2f> dst;
    for (int j = 0; j <= 5; ++j) {
        for (int i = 0; i <= 5; ++i) {
            const Point2f m{static_cast<float>(i) * 7.4F, static_cast<float>(j) * 7.4F};
            src.push_back(m);
            dst.push_back(h.map(m));
        }
    }
    const Result<Homography> fit = Homography::fromLeastSquares(src, dst);
    QRV_REQUIRE(fit.hasValue());
    float worst = 0.0F;
    for (std::size_t i = 0; i < src.size(); ++i) {
        worst = std::max(worst, distance(fit->map(src[i]), dst[i]));
    }
    QRV_CHECK(worst < 5e-3F);

    // Noisy correspondences: the fit averages the noise.
    std::vector<Point2f> noisy = dst;
    for (std::size_t i = 0; i < noisy.size(); ++i) {
        const float e = (i % 2 == 0 ? 0.4F : -0.4F);
        noisy[i] = noisy[i] + Point2f{e, -e};
    }
    const Result<Homography> fitNoisy = Homography::fromLeastSquares(src, noisy);
    QRV_REQUIRE(fitNoisy.hasValue());
    QRV_CHECK(distance(fitNoisy->map({18.5F, 18.5F}), h.map({18.5F, 18.5F})) < 0.25F);

    const std::vector<Point2f> three(src.begin(), src.begin() + 3);
    QRV_CHECK(!Homography::fromLeastSquares(three, three).hasValue());
    std::vector<Point2f> line;
    for (int i = 0; i < 6; ++i) {
        line.push_back({static_cast<float>(i), 2.0F * static_cast<float>(i)});
    }
    QRV_CHECK(!Homography::fromLeastSquares(line, line).hasValue());
}

QRV_TEST(SamplingGrid, TranslateShiftsBaseAndCorrection) {
    const Homography h = placement(45, {300.0F, 260.0F}, 5.0F, 0.3F, 0.1F);
    SamplingGrid g;
    g.reset(h, 45, 5);
    g.setCorrection(2, 2, {1.5F, -0.5F});
    g.setCorrection(3, 1, {-0.75F, 0.25F});
    SamplingGrid t = g;
    t.translate({-120.0F, 37.5F});
    float worst = 0.0F;
    for (float v = 0.0F; v <= 45.0F; v += 4.5F) {
        for (float u = 0.0F; u <= 45.0F; u += 4.5F) {
            const Point2f d = t.map(u, v) - g.map(u, v);
            worst = std::max(worst, distance(d, {-120.0F, 37.5F}));
        }
    }
    QRV_CHECK(worst < 1e-3F);
}

QRV_TEST(GridModuleSampler, ExactUnderIlluminationGradientAndNoise) {
    const GoldenSymbol* g = findGolden("version10_M_alnum");
    QRV_REQUIRE(g != nullptr);
    const ModuleMatrix truth = loadGolden(*g);
    const std::int32_t dim = truth.dimension();
    GrayImage img(420, 420, 220);
    const Homography h = placement(dim, {210.0F, 210.0F}, 5.0F, 0.35F, 0.12F);
    renderSymbol(img, truth, h);
    applyIllumination(img, 0.35F, 1.0F);
    addNoise(img, 6.0F, 11);

    GridModuleSampler sampler;
    SamplingGrid grid;
    grid.reset(h, dim, 2);
    ModuleMatrix m;
    std::vector<std::uint8_t> conf(static_cast<std::size_t>(kMaxDimension * kMaxDimension));
    QRV_REQUIRE(sampler.sample(img.view(), grid, m, conf).isOk());
    std::int32_t wrong = 0;
    double confSum = 0.0;
    for (std::int32_t y = 0; y < dim; ++y) {
        for (std::int32_t x = 0; x < dim; ++x) {
            wrong += m.get(x, y) != truth.get(x, y) ? 1 : 0;
            confSum += conf[static_cast<std::size_t>(y * kMaxDimension + x)];
        }
    }
    QRV_CHECK_EQ(wrong, 0);
    QRV_CHECK(confSum / static_cast<double>(dim * dim) > 120.0);

    // Grid outside the image is rejected; a flat image has no contrast.
    SamplingGrid off = grid;
    off.translate({300.0F, 0.0F});
    QRV_CHECK_EQ(sampler.sample(img.view(), off, m, conf).code(), ErrorCode::GeometryDegenerate);
    const GrayImage flat(420, 420, 128);
    QRV_CHECK_EQ(sampler.sample(flat.view(), grid, m, conf).code(), ErrorCode::NotFound);
}

QRV_TEST(SymbolEdgeLocator, MeasuresAllFourCornersUnderPerspective) {
    const GoldenSymbol* g = findGolden("alnum_HELLO_WORLD_1Q");
    QRV_REQUIRE(g != nullptr);
    const ModuleMatrix m = loadGolden(*g);
    const std::int32_t dim = m.dimension();
    for (const float keystone : {0.0F, 0.15F, 0.25F}) {
        GrayImage img(320, 320, 210);
        const float modulePx = 7.0F;
        const Homography h = placement(dim, {160.0F, 160.0F}, modulePx, 0.7F, keystone);
        renderSymbol(img, m, h);
        addNoise(img, 3.0F, 21);
        QrCandidate c;
        c.topLeft.center = finderCenter(h, dim, 0);
        c.topRight.center = finderCenter(h, dim, 1);
        c.bottomLeft.center = finderCenter(h, dim, 2);
        c.moduleSize = modulePx;
        const Result<Quad> q = SymbolEdgeLocator{}.locate(img.view(), c, 1);
        QRV_REQUIRE(q.hasValue());
        const auto d = static_cast<float>(dim);
        const Point2f truth[4] = {h.map({0.0F, 0.0F}), h.map({d, 0.0F}), h.map({d, d}), h.map({0.0F, d})};
        float worst = 0.0F;
        for (std::size_t i = 0; i < 4; ++i) {
            worst = std::max(worst, distance(q->corners[i], truth[i]));
        }
        // Parallelogram completion error at the bottom-right corner, for comparison.
        const Point2f affineBr = c.topRight.center + c.bottomLeft.center - c.topLeft.center +
                                 (c.topRight.center + c.bottomLeft.center - 2.0F * c.topLeft.center) *
                                     (3.5F / (d - 7.0F));
        std::printf("    [info] keystone %.2f: corner error %.2f modules (affine BR %.2f modules)\n",
                    static_cast<double>(keystone), static_cast<double>(worst / modulePx),
                    static_cast<double>(distance(affineBr, truth[2]) / modulePx));
        QRV_CHECK(worst < 0.25F * modulePx);
    }
    // Finders clipped by the image border: no measurement.
    GrayImage img(160, 160, 210);
    const Homography h = placement(dim, {40.0F, 40.0F}, 6.0F, 0.0F, 0.0F);
    renderSymbol(img, m, h);
    QrCandidate c;
    c.topLeft.center = finderCenter(h, dim, 0);
    c.topRight.center = finderCenter(h, dim, 1);
    c.bottomLeft.center = finderCenter(h, dim, 2);
    c.moduleSize = 6.0F;
    QRV_CHECK(!SymbolEdgeLocator{}.locate(img.view(), c, 1).hasValue());
}

// ---------------------------------------------------------------------------
// End to end
// ---------------------------------------------------------------------------

QRV_TEST(SymbolReader, ReadsAllGoldenSymbolsUnderRotationPerspectiveAndNoise) {
    ReadStack st;
    struct Pose {
        float rotation;
        float keystone;
        float modulePx;
    };
    const Pose poses[] = {{0.0F, 0.0F, 4.0F}, {0.45F, 0.12F, 4.0F}, {2.1F, 0.0F, 3.0F}, {-2.6F, 0.18F, 5.0F}};
    std::int32_t attempted = 0;
    std::int32_t decoded = 0;
    for (const GoldenSymbol& g : kGoldenSymbols) {
        std::string expected;
        if (!oracleText(st, g, expected)) {
            continue; // charset compiled out (PMVISION_CJK_CHARSETS=OFF)
        }
        const ModuleMatrix m = loadGolden(g);
        const std::int32_t dim = m.dimension();
        std::uint64_t seed = 100;
        for (const Pose& p : poses) {
            const auto side = static_cast<std::int32_t>(static_cast<float>(dim) * p.modulePx * 1.5F) + 120;
            GrayImage img(side, side, 210);
            const auto c = static_cast<float>(side) * 0.5F;
            renderSymbol(img, m, placement(dim, {c, c}, p.modulePx, p.rotation, p.keystone));
            addNoise(img, 4.0F, ++seed);
            QrDecodeResult r;
            const Status s = scanAndRead(st, img, st.globalReader, {}, globalShutter({side, side}), r);
            ++attempted;
            if (s.isOk() && r.text() == expected) {
                ++decoded;
            } else {
                std::printf("    [info] %s rot=%.2f key=%.2f mod=%.1f -> %s\n", g.label,
                            static_cast<double>(p.rotation), static_cast<double>(p.keystone),
                            static_cast<double>(p.modulePx), std::string(s.message()).c_str());
            }
        }
    }
    std::printf("    [info] decoded %d / %d golden renders\n", decoded, attempted);
    QRV_CHECK(attempted >= 4 * 14);
    QRV_CHECK_EQ(decoded, attempted);
}

QRV_TEST(SymbolReader, RecoversFromWrongVersionEstimateAndMirroring) {
    ReadStack st;
    const GoldenSymbol* g = findGolden("version7_H");
    QRV_REQUIRE(g != nullptr);
    std::string expected;
    QRV_REQUIRE(oracleText(st, *g, expected));
    ModuleMatrix m = loadGolden(*g);
    GrayImage img(400, 400, 210);
    renderSymbol(img, m, placement(m.dimension(), {200.0F, 200.0F}, 5.0F, 0.2F, 0.05F));
    const ShutterModel shutter = globalShutter({400, 400});
    for (const std::int32_t wrong : {5, 6, 8, 9}) {
        QrDecodeResult r;
        QRV_CHECK(scanAndRead(st, img, st.globalReader, {}, shutter, r, nullptr, wrong).isOk());
        QRV_CHECK(r.text() == expected);
        QRV_CHECK_EQ(r.version, 7);
    }
    // Mirrored (transposed) symbol.
    if (std::getenv("NOT") == nullptr) m.transpose();
    GrayImage mirrored(400, 400, 210);
    renderSymbol(mirrored, m, placement(m.dimension(), {200.0F, 200.0F}, 5.0F, -0.4F, 0.0F));
    QrDecodeResult r;
    QRV_CHECK(scanAndRead(st, mirrored, st.globalReader, {}, shutter, r).isOk());
    QRV_CHECK(r.text() == expected);
    QRV_CHECK(r.metrics.mirrored);
}

QRV_TEST(SymbolReader, ReadsMotionBlurredSymbolThroughDeblur) {
    ReadStack st;
    const GoldenSymbol* g = findGolden("byte_utf8_eci26");
    QRV_REQUIRE(g != nullptr);
    std::string expected;
    QRV_REQUIRE(oracleText(st, *g, expected));
    const ModuleMatrix m = loadGolden(*g);
    GrayImage img(480, 400, 215);
    renderSymbol(img, m, placement(m.dimension(), {240.0F, 200.0F}, 7.0F, 0.25F, 0.0F));
    const float angle = 0.5F;
    const GrayImage blurred = motionBlur(img, 7.0F, angle); // one module of blur
    GrayImage noisy = blurred;
    addNoise(noisy, 2.0F, 5);
    MotionEstimate motion;
    motion.velocityPxPerSec = {std::cos(angle) * 700.0F, std::sin(angle) * 700.0F};
    motion.valid = true;
    QrDecodeResult r;
    SymbolGeometry geom;
    QRV_CHECK(scanAndRead(st, noisy, st.globalReader, motion, globalShutter({480, 400}), r, &geom).isOk());
    QRV_CHECK(r.text() == expected);
    std::printf("    [info] blurred read: deblurred=%d, RS corrections=%u\n", geom.deblurred ? 1 : 0,
                static_cast<unsigned>(r.metrics.codewordErrorsCorrected));
}

QRV_TEST(SymbolReader, AlignmentLatticeCorrectsLensDistortion) {
    ReadStack st;
    for (const std::string_view label : {"version25_Q_numeric", "version40_L_byte_full"}) {
        const GoldenSymbol* g = findGolden(label);
        QRV_REQUIRE(g != nullptr);
        std::string expected;
        QRV_REQUIRE(oracleText(st, *g, expected));
        const ModuleMatrix m = loadGolden(*g);
        const std::int32_t dim = m.dimension();
        const float modulePx = 4.0F;
        const auto side = static_cast<std::int32_t>(static_cast<float>(dim) * modulePx * 1.35F);
        const auto c = static_cast<float>(side) * 0.5F;
        const Point2f centre{c, c};
        const Homography h = placement(dim, centre, modulePx, 0.15F, 0.0F);
        const Homography hi = *h.inverse();
        // Radial distortion r_ideal = r (1 + k r): 2.5 modules of displacement
        // at the symbol corners.
        const float halfDiag = static_cast<float>(dim) * modulePx * 0.7071F;
        const float k = 2.5F * modulePx / (halfDiag * halfDiag);
        auto imageToIdeal = [&](Point2f p) {
            const Point2f d = p - centre;
            return centre + d * (1.0F + k * d.norm());
        };
        auto idealToImage = [&](Point2f q) {
            const Point2f d = q - centre;
            const float ri = d.norm();
            if (ri < 1e-6F) {
                return q;
            }
            const float r = (-1.0F + std::sqrt(1.0F + 4.0F * k * ri)) / (2.0F * k);
            return centre + d * (r / ri);
        };
        GrayImage img(side, side, 210);
        renderSymbolMapped(img, m, [&](Point2f p) { return hi.map(imageToIdeal(p)); }, Rect{0, 0, side, side});
        const ShutterModel shutter = globalShutter({side, side});
        auto gridError = [&](const SamplingGrid& grid) {
            float worst = 0.0F;
            for (std::int32_t y = 0; y < dim; ++y) {
                for (std::int32_t x = 0; x < dim; ++x) {
                    const Point2f truth =
                        idealToImage(h.map({static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F}));
                    worst = std::max(worst, distance(grid.moduleCenter(x, y), truth));
                }
            }
            return worst / modulePx;
        };

        QrDecodeResult r;
        SymbolGeometry geom;
        const Status s = scanAndRead(st, img, st.globalReader, {}, shutter, r, &geom);
        QRV_CHECK(s.isOk());
        QRV_CHECK(r.text() == expected);
        QRV_CHECK(geom.alignmentPatternsUsed >= 3);

        SymbolReaderParams noRefine;
        noRefine.refineGrid = false;
        QrSymbolReader plain{st.pre, st.alignment, st.global, st.sampler, st.decoder, noRefine};
        QrDecodeResult rp;
        SymbolGeometry geomPlain;
        const Status sp = scanAndRead(st, img, plain, {}, shutter, rp, &geomPlain);
        const float eRefined = s.isOk() ? gridError(geom.grid) : 99.0F;
        // The unrefined grid is evaluated even if it did not decode.
        SamplingGrid base{};
        GeometryObservation obs = geom.observation;
        QRV_REQUIRE(st.global.buildGrid(obs, {}, shutter, base).isOk());
        const float ePlain = gridError(base);
        std::printf("    [info] %s barrel 2.5 mod: refined %s err %.2f mod (%d patterns, %u RS fixes); "
                    "unrefined %s err %.2f mod\n",
                    g->label, std::string(s.message()).c_str(), static_cast<double>(eRefined),
                    geom.alignmentPatternsUsed, static_cast<unsigned>(r.metrics.codewordErrorsCorrected),
                    std::string(sp.message()).c_str(), static_cast<double>(ePlain));
        QRV_CHECK(eRefined < 0.2F);
        QRV_CHECK(eRefined * 2.0F < ePlain);
    }
}

// ---------------------------------------------------------------------------
// Rolling shutter
// ---------------------------------------------------------------------------

QRV_TEST(RollingShutter, CompensatorMatchesTrueGeometryUnderRotationAndScaleRate) {
    RollingScene s;
    s.dim = dimensionForVersion(7);
    s.center = {640.0F, 360.0F};
    s.refLine = 360.0F;
    s.modulePx = 5.0F;
    s.angle = 0.2F;
    s.velocity = {2500.0F, 400.0F};
    s.angularVelocity = 6.0F;
    s.scaleRate = 3.0F;
    s.lineDelayS = 30.0e-6;
    const ShutterModel shutter = rollingShutter(30000.0, {1280, 720});
    const GeometryObservation obs = s.observation(7);

    GlobalShutterCompensator global;
    RollingShutterCompensator rolling;
    SamplingGrid gGlobal;
    SamplingGrid gRolling;
    QRV_REQUIRE(global.buildGrid(obs, s.motion(), shutter, gGlobal).isOk());
    QRV_REQUIRE(rolling.buildGrid(obs, s.motion(), shutter, gRolling).isOk());
    QRV_CHECK(gRolling.hasCorrection());
    const float eGlobal = gridErrorModules(gGlobal, s);
    const float eRolling = gridErrorModules(gRolling, s);
    std::printf("    [info] max grid error: global %.3f modules, rolling %.3f modules\n",
                static_cast<double>(eGlobal), static_cast<double>(eRolling));
    QRV_CHECK(eRolling < 0.12F);
    QRV_CHECK(eRolling * 3.0F < eGlobal);

    // Pure translation: shear only, the homography already absorbs it.
    s.angularVelocity = 0.0F;
    s.scaleRate = 0.0F;
    const GeometryObservation obsT = s.observation(7);
    QRV_REQUIRE(global.buildGrid(obsT, s.motion(), shutter, gGlobal).isOk());
    QRV_REQUIRE(rolling.buildGrid(obsT, s.motion(), shutter, gRolling).isOk());
    QRV_CHECK(gridErrorModules(gGlobal, s) < 0.05F);
    QRV_CHECK(gridErrorModules(gRolling, s) < 0.05F);

    // Not rolling / no motion: identical to the global grid.
    const ShutterModel gs = globalShutter({1280, 720});
    QRV_REQUIRE(rolling.buildGrid(obs, s.motion(), gs, gRolling).isOk());
    QRV_CHECK(!gRolling.hasCorrection());
}

QRV_TEST(RollingShutter, EndToEndReadWithRotatingApproachingSymbol) {
    ReadStack st;
    const GoldenSymbol* g = findGolden("version10_M_alnum");
    QRV_REQUIRE(g != nullptr);
    std::string expected;
    QRV_REQUIRE(oracleText(st, *g, expected));
    const ModuleMatrix m = loadGolden(*g);
    RollingScene s;
    s.dim = m.dimension();
    s.center = {640.0F, 360.0F};
    s.refLine = 360.0F;
    s.modulePx = 5.0F;
    s.angle = -0.3F;
    s.velocity = {3000.0F, 0.0F};
    s.angularVelocity = 9.0F;
    s.scaleRate = 4.0F;
    s.lineDelayS = 30.0e-6;
    GrayImage img(1280, 720, 210);
    renderSymbolMapped(img, m, [&](Point2f p) { return s.imageToModule(p); }, Rect{300, 40, 680, 640});
    addNoise(img, 3.0F, 9);
    const ShutterModel shutter = rollingShutter(30000.0, {1280, 720});

    QrDecodeResult rr;
    SymbolGeometry geom;
    const Status sr = scanAndRead(st, img, st.rollingReader, s.motion(), shutter, rr, &geom);
    QrDecodeResult rg;
    const Status sg = scanAndRead(st, img, st.globalReader, s.motion(), shutter, rg);
    std::printf("    [info] rotating+approaching v10: rolling=%s (%u RS fixes), global=%s (%u RS fixes)\n",
                std::string(sr.message()).c_str(), static_cast<unsigned>(rr.metrics.codewordErrorsCorrected),
                std::string(sg.message()).c_str(), static_cast<unsigned>(rg.metrics.codewordErrorsCorrected));
    QRV_CHECK(sr.isOk());
    QRV_CHECK(rr.text() == expected);
    // The reported centre refers to the capture time of the centre line.
    QRV_CHECK(distance(geom.center, s.center) < 0.5F * s.modulePx);
    if (sg.isOk()) {
        QRV_CHECK(rr.metrics.codewordErrorsCorrected <= rg.metrics.codewordErrorsCorrected);
    }
}

QRV_TEST(RollingShutter, LineDelayEstimateConvergesFromShear) {
    RollingScene s;
    s.dim = dimensionForVersion(5);
    s.center = {640.0F, 400.0F};
    s.refLine = 400.0F;
    s.modulePx = 6.0F;
    s.angle = 0.1F;
    s.velocity = {4000.0F, 0.0F};
    s.lineDelayS = 25.0e-6;
    ShutterConfig cfg; // AutoDetect, no prior: only the line geometry is used.
    const ShutterModel shutter{cfg, {1280, 800}};
    RollingShutterCompensator rolling;
    const Result<LineDelayObservation> e = rolling.estimateLineDelay(s.observation(5), s.motion(), shutter);
    QRV_REQUIRE(e.hasValue());
    std::printf("    [info] line delay estimate %.0f ns (true 25000), weight %.3f\n", e->lineDelayNs, e->weight);
    QRV_CHECK(std::abs(e->lineDelayNs - 25000.0) < 0.05 * 25000.0);
    QRV_CHECK(e->weight > 0.0);

    // A static symbol carries no information.
    RollingScene still = s;
    still.velocity = {};
    const Result<LineDelayObservation> none = rolling.estimateLineDelay(still.observation(5), still.motion(), shutter);
    QRV_CHECK(!none.hasValue() || none->weight < 1e-3);

    GlobalShutterCompensator global;
    QRV_CHECK(!global.estimateLineDelay(s.observation(5), s.motion(), shutter).hasValue());
}

// ---------------------------------------------------------------------------
// Allocation discipline
// ---------------------------------------------------------------------------

QRV_TEST(SymbolReader, SteadyStateReadPerformsNoHeapAllocation) {
    ReadStack st;
    const GoldenSymbol* g = findGolden("version10_M_alnum");
    QRV_REQUIRE(g != nullptr);
    const ModuleMatrix m = loadGolden(*g);
    GrayImage img(400, 400, 210);
    renderSymbol(img, m, placement(m.dimension(), {200.0F, 200.0F}, 5.0F, 0.6F, 0.1F));
    const FrameView frame = grayFrame(img);
    const ShutterModel shutter = rollingShutter(30000.0, {400, 400});
    MotionEstimate motion;
    motion.velocityPxPerSec = {800.0F, 0.0F};
    motion.angularVelocityRadPerSec = 1.0F;
    motion.valid = true;
    std::array<QrCandidate, kMaxCandidates> cands{};
    st.arena.reset();
    const Result<std::size_t> n = st.scanner.scan(frame, ScanRequest{}, {}, cands, st.arena);
    QRV_REQUIRE(n.hasValue() && *n > 0);
    const QrCandidate c = cands[0];
    QrDecodeResult r;
    SymbolGeometry geom;
    QRV_REQUIRE(st.rollingReader.read(frame, c, motion, shutter, st.arena, r, &geom).isOk()); // warm-up
    const std::uint64_t before = heapAllocations();
    for (int i = 0; i < 10; ++i) {
        st.arena.reset();
        QRV_CHECK(st.rollingReader.read(frame, c, motion, shutter, st.arena, r, &geom).isOk());
    }
    QRV_CHECK_EQ(heapAllocations() - before, std::uint64_t{0});
}
