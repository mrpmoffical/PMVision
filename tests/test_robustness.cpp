// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 6 robustness envelope: end-to-end read rate (synchronous pipeline,
// still frames, tracking off) while one degradation is swept at a time:
// motion blur, sensor noise, uneven illumination, low contrast, module size
// and perspective. Every row is printed; the checks lock the measured
// envelope so regressions show up, with a margin below the measured rate.

#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string_view>
#include <vector>

#include "pmvision/pipeline/standard_pipeline.hpp"

#include "golden.hpp"
#include "synthetic.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using namespace pmvision::test;

namespace {

constexpr int kTrials = 8;
constexpr float kPi = 3.14159265F;

const GoldenSymbol& golden(std::string_view label) {
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (label == g.label) {
            return g;
        }
    }
    return kGoldenSymbols[0];
}

class Hits final : public IResultObserver {
public:
    void onDetection(const QrDetection& d) noexcept override {
        if (d.decoded.text() == expected) {
            ++matches;
        } else {
            ++wrong;
        }
    }
    void onFrameProcessed(const FrameStats& /*s*/) noexcept override {}
    void onError(ErrorCode /*code*/, std::uint64_t /*frameIndex*/) noexcept override {}
    std::string_view expected;
    int matches = 0;
    int wrong = 0;
};

struct Scene {
    float modulePx = 5.0F;
    float rotation = 0.0F;
    float keystone = 0.0F;
    std::uint8_t dark = 30;
    std::uint8_t light = 220;
    float blurPx = 0.0F;
    float blurAngle = 0.0F;
    float noise = 2.0F;
    float illumLeft = 1.0F;
    float illumRight = 1.0F;
};

/// Reads `trials` renderings of `scene` (rotation and blur direction varied
/// per trial). Returns the number read correctly; a wrong payload fails the test.
int readRate(const ModuleMatrix& m, std::string_view expected, const std::function<Scene(int)>& sceneFor,
             float thresholdBias = ThresholdParams{}.bias) {
    PipelineConfig cfg;
    cfg.threshold.bias = thresholdBias;
    cfg.threading = ThreadingModel::Synchronous;
    cfg.enableTracking = false;
    cfg.deduplicateResults = false;
    cfg.shutter.mode = ShutterMode::GlobalShutter;
    cfg.arenas.detectBytes = std::size_t{48} << 20U;
    std::unique_ptr<IQrPipeline> pipeline;
    if (!createPipeline(cfg, pipeline)) {
        return -1;
    }
    Hits hits;
    hits.expected = expected;
    if (!pipeline->addObserver(hits)) {
        return -1;
    }
    for (int t = 0; t < kTrials; ++t) {
        const Scene s = sceneFor(t);
        GrayImage img(640, 480, s.light);
        renderSymbol(img, m, placement(m.dimension(), {320.0F, 240.0F}, s.modulePx, s.rotation, s.keystone), s.dark,
                     s.light);
        if (s.blurPx > 0.0F) {
            img = motionBlur(img, s.blurPx, s.blurAngle);
        }
        if (s.illumLeft != 1.0F || s.illumRight != 1.0F) {
            applyIllumination(img, s.illumLeft, s.illumRight);
        }
        addNoise(img, s.noise, static_cast<std::uint64_t>(1000 + t));
        FrameMetadata meta;
        meta.frameIndex = static_cast<std::uint64_t>(t);
        meta.timestampNs = static_cast<TimestampNs>(t) * 16'666'667;
        (void)pipeline->processFrame(*FrameView::fromContiguous(img.pixels, PixelFormat::Gray8, 640, 480, 0, meta));
    }
    QRV_CHECK_EQ(hits.wrong, 0); // Never a wrong payload, whatever the degradation.
    return hits.matches;
}

/// Varies the orientation across trials (not axis-aligned only).
float trialRotation(int t) { return 0.13F + static_cast<float>(t) * (kPi / static_cast<float>(kTrials)); }

void row(const char* what, double value, const char* unit, int ok) {
    std::printf("    [info] %-22s %6.2f %-8s %d/%d\n", what, value, unit, ok, kTrials);
}

} // namespace

QRV_TEST(Robustness, MotionBlurEnvelope) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    constexpr float kModule = 6.0F;
    const float lengths[] = {0.0F, 0.5F, 1.0F, 1.5F, 2.0F, 2.5F, 3.0F};
    const int minimum[] = {8, 8, 8, 7, 5, 0, 0};
    for (std::size_t i = 0; i < std::size(lengths); ++i) {
        const int ok = readRate(m, g.expectedUtf8, [&](int t) {
            Scene s;
            s.modulePx = kModule;
            s.rotation = trialRotation(t);
            s.blurPx = lengths[i] * kModule;
            s.blurAngle = 0.4F + static_cast<float>(t) * 0.37F;
            return s;
        });
        row("blur", static_cast<double>(lengths[i]), "modules", ok);
        QRV_CHECK(ok >= minimum[i]);
    }
}

QRV_TEST(Robustness, NoiseEnvelope) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    const float sigmas[] = {0.0F, 10.0F, 20.0F, 30.0F, 40.0F, 50.0F};
    const int minimum[] = {8, 8, 8, 7, 6, 6};
    for (std::size_t i = 0; i < std::size(sigmas); ++i) {
        const int ok = readRate(m, g.expectedUtf8, [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.noise = sigmas[i];
            return s;
        });
        row("noise sigma", static_cast<double>(sigmas[i]), "gray", ok);
        QRV_CHECK(ok >= minimum[i]);
    }
}

QRV_TEST(Robustness, IlluminationGradientEnvelope) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    const float right[] = {1.0F, 0.6F, 0.4F, 0.25F, 0.15F};
    const int minimum[] = {8, 8, 8, 7, 6};
    for (std::size_t i = 0; i < std::size(right); ++i) {
        const int ok = readRate(m, g.expectedUtf8, [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.illumRight = right[i];
            return s;
        });
        row("illum right/left", static_cast<double>(right[i]), "ratio", ok);
        QRV_CHECK(ok >= minimum[i]);
    }
}

QRV_TEST(Robustness, ContrastEnvelope) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    // Phase 6 default (bias term only): a pixel was dark below 0.85 x the
    // local mean, so a difference under ~37 grey levels around mid-grey was
    // not separable. Phase 7 adds the range term (dark also when the pixel is
    // below the mean by a fraction of the local tile range, never below
    // minContrast / 2): the default now reads low-contrast labels without the
    // blur and small-module cost of a lower bias. Measured and locked below.
    const int contrast[] = {190, 90, 50, 40, 30, 20, 15, 12, 10};
    const int minimumDefault[] = {8, 8, 8, 8, 8, 8, 2, 0, 0};
    const int minimumLowBias[] = {8, 8, 8, 8, 8, 8, 8, 1, 0};
    for (std::size_t i = 0; i < std::size(contrast); ++i) {
        const auto scene = [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.dark = static_cast<std::uint8_t>(125 - contrast[i] / 2);
            s.light = static_cast<std::uint8_t>(125 + contrast[i] / 2);
            return s;
        };
        const int ok = readRate(m, g.expectedUtf8, scene);
        const int okLow = readRate(m, g.expectedUtf8, scene, 0.05F);
        row("contrast (default)", static_cast<double>(contrast[i]), "gray", ok);
        row("contrast (bias 0.05)", static_cast<double>(contrast[i]), "gray", okLow);
        QRV_CHECK(ok >= minimumDefault[i]);
        QRV_CHECK(okLow >= minimumLowBias[i]);
    }
}

QRV_TEST(Robustness, LowBiasTradeOff) {
    // What bias 0.05 costs: blur and small modules (measured, locked).
    const GoldenSymbol& g4 = golden("byte_utf8_eci26");
    const ModuleMatrix m4 = loadGolden(g4);
    const int blur = readRate(
        m4, g4.expectedUtf8,
        [&](int t) {
            Scene s;
            s.modulePx = 6.0F;
            s.rotation = trialRotation(t);
            s.blurPx = 1.5F * 6.0F;
            s.blurAngle = 0.4F + static_cast<float>(t) * 0.37F;
            return s;
        },
        0.05F);
    row("blur 1.5 mod (b 0.05)", 1.5, "modules", blur);
    QRV_CHECK(blur >= 6);
    const GoldenSymbol& g10 = golden("version10_M_alnum");
    const ModuleMatrix m10 = loadGolden(g10);
    const int small = readRate(
        m10, g10.expectedUtf8,
        [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.modulePx = 2.5F;
            return s;
        },
        0.05F);
    row("2.5 px modules (b 0.05)", 2.5, "px", small);
    QRV_CHECK(small >= 4);
}

QRV_TEST(Robustness, ModuleSizeEnvelope) {
    const GoldenSymbol& g = golden("version10_M_alnum");
    const ModuleMatrix m = loadGolden(g);
    const float sizes[] = {1.5F, 2.0F, 2.5F, 3.0F, 4.0F, 6.0F};
    const int minimum[] = {2, 4, 7, 8, 8, 7};
    for (std::size_t i = 0; i < std::size(sizes); ++i) {
        const int ok = readRate(m, g.expectedUtf8, [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.modulePx = sizes[i];
            return s;
        });
        row("module size (v10)", static_cast<double>(sizes[i]), "px", ok);
        QRV_CHECK(ok >= minimum[i]);
    }
}

QRV_TEST(Robustness, PerspectiveEnvelope) {
    const GoldenSymbol& g = golden("byte_utf8_eci26");
    const ModuleMatrix m = loadGolden(g);
    const float keystone[] = {0.0F, 0.1F, 0.2F, 0.3F, 0.4F};
    const int minimum[] = {8, 8, 8, 6, 0};
    for (std::size_t i = 0; i < std::size(keystone); ++i) {
        const int ok = readRate(m, g.expectedUtf8, [&](int t) {
            Scene s;
            s.rotation = trialRotation(t);
            s.keystone = keystone[i];
            return s;
        });
        row("keystone", static_cast<double>(keystone[i]), "", ok);
        QRV_CHECK(ok >= minimum[i]);
    }
}
