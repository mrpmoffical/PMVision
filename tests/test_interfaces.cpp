// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <type_traits>

#include "pmvision/pmvision.hpp"

#include "test_framework.hpp"

using namespace pmvision;

namespace {

template <typename I>
constexpr bool isCleanInterface() {
    return std::is_abstract_v<I> && std::has_virtual_destructor_v<I> && !std::is_copy_constructible_v<I> &&
           !std::is_move_constructible_v<I> && !std::is_default_constructible_v<I>;
}

static_assert(isCleanInterface<IFrameSource>());
static_assert(isCleanInterface<IFrameSourceFactory>());
static_assert(isCleanInterface<ILumaExtractor>());
static_assert(isCleanInterface<IIntegralImageBuilder>());
static_assert(isCleanInterface<IThresholder>());
static_assert(isCleanInterface<IBlurAnalyzer>());
static_assert(isCleanInterface<IDeblurFilter>());
static_assert(isCleanInterface<IPreprocessor>());
static_assert(isCleanInterface<IFinderDetector>());
static_assert(isCleanInterface<IFinderGrouper>());
static_assert(isCleanInterface<IAlignmentDetector>());
static_assert(isCleanInterface<IMultiScaleScanner>());
static_assert(isCleanInterface<IShutterCompensator>());
static_assert(isCleanInterface<IModuleSampler>());
static_assert(isCleanInterface<IGaloisField>());
static_assert(isCleanInterface<IReedSolomonDecoder>());
static_assert(isCleanInterface<IReedSolomonEncoder>());
static_assert(isCleanInterface<IBchDecoder>());
static_assert(isCleanInterface<IFunctionInfoReader>());
static_assert(isCleanInterface<ICharsetConverter>());
static_assert(isCleanInterface<IBitstreamParser>());
static_assert(isCleanInterface<IQrDecoder>());
static_assert(isCleanInterface<IMotionTracker>());
static_assert(isCleanInterface<IResultObserver>());
static_assert(isCleanInterface<IComponentFactory>());
static_assert(isCleanInterface<IQrPipeline>());

// Hot-path data types must be trivially copyable (queue slots / arena).
static_assert(std::is_trivially_copyable_v<FrameView>);
static_assert(std::is_trivially_copyable_v<QrCandidate>);
static_assert(std::is_trivially_copyable_v<SamplingGrid>);
static_assert(std::is_trivially_copyable_v<ModuleMatrix>);
static_assert(std::is_trivially_copyable_v<QrDecodeResult>);
static_assert(std::is_trivially_copyable_v<QrDetection>);
static_assert(std::is_trivially_copyable_v<TrackState>);
static_assert(RingElement<QrDetection>);

/// Observer test double: counts callbacks.
class CountingObserver final : public IResultObserver {
public:
    void onDetection(const QrDetection& d) noexcept override {
        ++detections;
        lastLength = d.decoded.payloadLength;
    }
    void onFrameProcessed(const FrameStats&) noexcept override { ++frames; }
    void onError(ErrorCode, std::uint64_t) noexcept override { ++errors; }

    int detections = 0;
    int frames = 0;
    int errors = 0;
    std::uint32_t lastLength = 0;
};

} // namespace

QRV_TEST(Interfaces, ObserverDispatchThroughBase) {
    CountingObserver obs;
    IResultObserver& base = obs;
    QrDetection d;
    d.decoded.payload[0] = 'A';
    d.decoded.payloadLength = 1;
    base.onDetection(d);
    base.onFrameProcessed(FrameStats{});
    base.onError(ErrorCode::TooManyErrors, 3);
    QRV_CHECK_EQ(obs.detections, 1);
    QRV_CHECK_EQ(obs.frames, 1);
    QRV_CHECK_EQ(obs.errors, 1);
    QRV_CHECK(d.decoded.text() == "A");
}

QRV_TEST(Interfaces, ModuleMatrixTranspose) {
    ModuleMatrix m;
    m.reset(dimensionForVersion(1));
    QRV_CHECK_EQ(m.version(), 1);
    m.set(3, 7, true);
    m.transpose();
    QRV_CHECK(m.get(7, 3));
    QRV_CHECK(!m.get(3, 7));
    QRV_CHECK(toString(EcLevel::Q) == "Q");
    QRV_CHECK(toString(SegmentMode::Kanji) == "Kanji");
}

QRV_TEST(Interfaces, PipelineConfigValidation) {
    PipelineConfig c;
    QRV_CHECK(c.validate().isOk());
    c.maxCodesPerFrame = kMaxTrackedCodes + 1;
    QRV_CHECK(!c.validate());
}
