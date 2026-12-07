// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/pipeline/component_factory.hpp"

#include <array>
#include <memory>
#include <span>
#include <thread>

#include "pmvision/core/parallel.hpp"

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
#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"
#include "pmvision/preprocessing/luma_extractor.hpp"
#include "pmvision/preprocessing/standard_preprocessor.hpp"
#include "pmvision/tracking/kalman_tracker.hpp"

namespace pmvision {

namespace {

/// StandardPreprocessor together with the collaborators it references.
class OwningPreprocessor final : public IPreprocessor {
public:
    explicit OwningPreprocessor(const PipelineConfig& c, IParallelExecutor* executor = nullptr) noexcept
        : thresholder_(c.threshold, executor),
          blur_(c.blur, executor),
          deblur_(DeblurParams{}, executor),
          inner_(luma_, integral_, thresholder_, c.enableDeblur ? &blur_ : nullptr,
                 c.enableDeblur ? &deblur_ : nullptr) {}
    ~OwningPreprocessor() override = default;

    [[nodiscard]] Status process(const FrameView& frame, const Rect& roi, Point2f motionHint, ArenaAllocator& arena,
                                 PreprocessedFrame& out) noexcept override {
        return inner_.process(frame, roi, motionHint, arena, out);
    }

private:
    LumaExtractor luma_;
    IntegralImageBuilder integral_;
    AdaptiveThresholder thresholder_;
    BlurAnalyzer blur_;
    DirectionalDeblurFilter deblur_;
    StandardPreprocessor inner_;
};

/// MultiScaleScanner together with its preprocessor, detector and grouper.
class OwningScanner final : public IMultiScaleScanner {
public:
    explicit OwningScanner(const PipelineConfig& c)
        : executor_(makeExecutor(c)), pre_(c, executor_.get()), finder_(c.finder),
          inner_(luma_, pre_, finder_, grouper_) {}
    ~OwningScanner() override = default;

    [[nodiscard]] Result<std::size_t> scan(const FrameView& frame, const ScanRequest& request, Point2f motionHint,
                                           std::span<QrCandidate> out, ArenaAllocator& arena) noexcept override {
        return inner_.scan(frame, request, motionHint, out, arena);
    }

private:
    static std::unique_ptr<IParallelExecutor> makeExecutor(const PipelineConfig& c) {
        const std::uint32_t threads = resolveDetectThreads(c.detectThreads);
        if (threads <= 1) {
            return std::make_unique<SerialExecutor>();
        }
        std::array<std::int32_t, 64> cores{};
        std::size_t n = 0;
        if (c.affinity.detectWorkersFirstCore >= 0) {
            for (; n + 1 < threads && n < cores.size(); ++n) {
                cores[n] = c.affinity.detectWorkersFirstCore + static_cast<std::int32_t>(n);
            }
        }
        return std::make_unique<ThreadPoolExecutor>(threads, std::span<const std::int32_t>{cores.data(), n});
    }

    std::unique_ptr<IParallelExecutor> executor_; // Declared first: the components below reference it.
    LumaExtractor luma_;
    OwningPreprocessor pre_;
    FinderPatternDetector finder_;
    FinderPatternGrouper grouper_;
    MultiScaleScanner inner_;
};

/// QrDecoder together with BCH, RS, charset and parser.
class OwningDecoder final : public IQrDecoder {
public:
    explicit OwningDecoder(const QrDecoderOptions& options) noexcept
        : inner_(info_, rs_, parser_, options) {}
    ~OwningDecoder() override = default;

    [[nodiscard]] Status decode(const ModuleMatrix& modules, std::span<const std::uint8_t> moduleConfidence,
                                ArenaAllocator& scratch, QrDecodeResult& out) noexcept override {
        return inner_.decode(modules, moduleConfidence, scratch, out);
    }
    [[nodiscard]] const QrDecoderOptions& options() const noexcept override { return inner_.options(); }

private:
    BchDecoder formatCode_{BchDecoder::Code::FormatInfo};
    BchDecoder versionCode_{BchDecoder::Code::VersionInfo};
    FunctionInfoReader info_{formatCode_, versionCode_};
    ReedSolomonDecoder rs_;
    CharsetConverter charset_;
    BitstreamParser parser_{charset_};
    QrDecoder inner_;
};

} // namespace

std::uint32_t resolveDetectThreads(std::uint32_t requested) noexcept {
    if (requested != 0) {
        return std::min<std::uint32_t>(requested, 64);
    }
    // Auto: leave one core each for capture, decode and the application.
    const unsigned hw = std::thread::hardware_concurrency();
    return hw <= 4 ? 1U : std::min<std::uint32_t>(4U, hw - 3U);
}

DefaultComponentFactory::~DefaultComponentFactory() = default;

Status DefaultComponentFactory::populate(const PipelineConfig& config, PipelineComponents& c) {
    if (const Status s = config.validate(); !s) {
        return s;
    }
    if (!c.scanner) {
        c.scanner = std::make_unique<OwningScanner>(config);
    }
    if (!c.preprocessor) {
        c.preprocessor = std::make_unique<OwningPreprocessor>(config);
    }
    if (!c.alignmentDetector) {
        c.alignmentDetector = std::make_unique<AlignmentPatternDetector>();
    }
    if (!c.shutterCompensator) {
        if (config.enableShutterCompensation) {
            c.shutterCompensator = std::make_unique<RollingShutterCompensator>();
        } else {
            c.shutterCompensator = std::make_unique<GlobalShutterCompensator>();
        }
    }
    if (!c.moduleSampler) {
        c.moduleSampler = std::make_unique<GridModuleSampler>();
    }
    if (!c.decoder) {
        c.decoder = std::make_unique<OwningDecoder>(config.decoder);
    }
    for (auto& t : c.trackers) {
        if (!t) {
            t = std::make_unique<KalmanMotionTracker>(config.tracker);
        }
    }
    return Status::ok();
}

} // namespace pmvision
