// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 4 benchmarks: ISO/IEC 18004 decode of sampled matrices, module
// sampling, and the complete read of a detected candidate (region
// preprocessing, corners, alignment, shutter-compensated grid, lattice
// refinement, sampling, decode) on 1080p frames.

#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "bench_harness.hpp"
#include "golden.hpp"
#include "pmvision/pmvision.hpp"
#include "synthetic.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

const GoldenSymbol& golden(std::string_view label) {
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (label == g.label) {
            return g;
        }
    }
    return kGoldenSymbols[0];
}

} // namespace

int main() {
    constexpr std::int32_t kW = 1920;
    constexpr std::int32_t kH = 1080;
    std::printf("pmvision decoding benchmarks  (SIMD level: %.*s)\n\n",
                static_cast<int>(simd::toString(simd::activeLevel()).size()), simd::toString(simd::activeLevel()).data());

    BchDecoder formatCode{BchDecoder::Code::FormatInfo};
    BchDecoder versionCode{BchDecoder::Code::VersionInfo};
    FunctionInfoReader info{formatCode, versionCode};
    ReedSolomonDecoder rs;
    CharsetConverter charset;
    BitstreamParser parser{charset};
    QrDecoder decoder{info, rs, parser};
    ArenaAllocator arena(std::size_t{128} << 20U);

    // 1. Decoder on clean matrices.
    QrDecodeResult result;
    const char* labels[] = {"numeric_1M_iso_annex", "version7_H", "version10_M_alnum", "version25_Q_numeric",
                            "version40_L_byte_full"};
    for (const char* label : labels) {
        const GoldenSymbol& g = golden(label);
        const ModuleMatrix m = loadGolden(g);
        const std::string name = std::string("decode matrix ") + label;
        bench::run(name, 200, 4, 2, [&] {
            arena.reset();
            const Status s = decoder.decode(m, {}, arena, result);
            bench::doNotOptimize(s);
        });
    }
    // Decoder with errors to correct (eccPerBlock/2 - 1 codewords per block equivalent).
    {
        const GoldenSymbol& g = golden("version40_L_byte_full");
        ModuleMatrix m = loadGolden(g);
        for (std::int32_t y = 9; y < m.dimension() - 9; y += 5) {
            m.flip(m.dimension() / 2 + (y % 7), y);
        }
        bench::run("decode v40-L with module errors", 200, 2, 2, [&] {
            arena.reset();
            const Status s = decoder.decode(m, {}, arena, result);
            bench::doNotOptimize(s);
        });
        arena.reset();
        const Status s = decoder.decode(m, {}, arena, result);
        std::printf("  -> %.*s, %u codeword errors corrected\n", static_cast<int>(s.message().size()), s.message().data(),
                    static_cast<unsigned>(result.metrics.codewordErrorsCorrected));
    }

    // 2. Module sampler.
    GridModuleSampler sampler;
    std::vector<std::uint8_t> confidence(static_cast<std::size_t>(kMaxDimension * kMaxDimension));
    for (const char* label : {"version10_M_alnum", "version40_L_byte_full"}) {
        const ModuleMatrix m = loadGolden(golden(label));
        GrayImage img(kW, kH, 210);
        const Homography h = placement(m.dimension(), {960.0F, 540.0F}, 5.0F, 0.3F, 0.1F);
        renderSymbol(img, m, h);
        SamplingGrid grid;
        grid.reset(h, m.dimension(), 5);
        grid.setCorrection(2, 2, {0.5F, 0.0F});
        ModuleMatrix out;
        const std::string name = std::string("sample grid ") + label;
        bench::run(name, 200, 2, 2, [&] {
            const Status s = sampler.sample(img.view(), grid, out, confidence);
            bench::doNotOptimize(s);
        });
    }

    // 3. Full read of one candidate in a 1080p frame.
    LumaExtractor luma;
    IntegralImageBuilder integral;
    AdaptiveThresholder thresholder;
    BlurAnalyzer blur;
    DirectionalDeblurFilter deblur;
    StandardPreprocessor pre(luma, integral, thresholder, &blur, &deblur);
    FinderPatternDetector finder;
    FinderPatternGrouper grouper;
    AlignmentPatternDetector alignment;
    MultiScaleScanner scanner(luma, pre, finder, grouper);
    GlobalShutterCompensator global;
    RollingShutterCompensator rolling;
    QrSymbolReader globalReader(pre, alignment, global, sampler, decoder);
    QrSymbolReader rollingReader(pre, alignment, rolling, sampler, decoder);
    ShutterConfig rsCfg;
    rsCfg.mode = ShutterMode::RollingShutter;
    rsCfg.lineDelayNs = 30000.0;
    const ShutterModel rollingShutter{rsCfg, {kW, kH}};
    ShutterConfig gsCfg;
    gsCfg.mode = ShutterMode::GlobalShutter;
    const ShutterModel globalShutter{gsCfg, {kW, kH}};
    // Translation only: the frames are rendered without readout distortion,
    // and a translational shear is absorbed by the homography, so both
    // compensators see a consistent scene (rolling-shutter accuracy is
    // covered by the unit tests; this measures cost).
    MotionEstimate motion;
    motion.velocityPxPerSec = {2000.0F, 0.0F};
    motion.valid = true;

    struct Case {
        const char* label;
        float modulePx;
        bool blurred;
    };
    const Case cases[] = {{"byte_utf8_eci26", 6.0F, false},
                          {"byte_utf8_eci26", 6.0F, true},
                          {"version10_M_alnum", 5.0F, false},
                          {"version25_Q_numeric", 4.0F, false},
                          {"version40_L_byte_full", 4.0F, false}};
    for (const Case& c : cases) {
        const ModuleMatrix m = loadGolden(golden(c.label));
        GrayImage img(kW, kH, 210);
        renderSymbol(img, m, placement(m.dimension(), {960.0F, 540.0F}, c.modulePx, 0.35F, 0.08F));
        addNoise(img, 3.0F, 7);
        if (c.blurred) {
            img = motionBlur(img, c.modulePx, 0.0F);
        }
        const FrameView frame = *FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, kW, kH, 0, {});
        std::array<QrCandidate, kMaxCandidates> cands{};
        arena.reset();
        const Result<std::size_t> n = scanner.scan(frame, ScanRequest{}, motion.velocityPxPerSec, cands, arena);
        if (!n || *n == 0) {
            std::printf("%s: no candidate\n", c.label);
            continue;
        }
        const QrCandidate cand = cands[0];
        for (int mode = 0; mode < 2; ++mode) {
            QrSymbolReader& reader = mode == 0 ? globalReader : rollingReader;
            const ShutterModel& shutter = mode == 0 ? globalShutter : rollingShutter;
            const std::string name = std::string("read ") + c.label + (c.blurred ? " blurred" : "") +
                                     (mode == 0 ? " (global)" : " (rolling)");
            Status last;
            bench::run(name, 50, 1, 2, [&] {
                arena.reset();
                last = reader.read(frame, cand, motion, shutter, arena, result);
            });
            if (!last) {
                std::printf("  -> %.*s\n", static_cast<int>(last.message().size()), last.message().data());
            }
        }
        const std::string name = std::string("scan + read 1080p ") + c.label + (c.blurred ? " blurred" : "");
        bench::run(name, 30, 1, 2, [&] {
            arena.reset();
            const Result<std::size_t> k = scanner.scan(frame, ScanRequest{}, motion.velocityPxPerSec, cands, arena);
            if (k && *k > 0) {
                const QrCandidate first = cands[0];
                const Status s = globalReader.read(frame, first, motion, globalShutter, arena, result);
                bench::doNotOptimize(s);
            }
        });
    }
    std::printf("\narena high-water mark: %.1f MB\n", static_cast<double>(arena.highWaterMark()) / 1048576.0);
    return 0;
}
