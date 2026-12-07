// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <memory>

#include "pmvision/camera/frame_source.hpp"
#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/detection/finder_detector.hpp"
#include "pmvision/detection/multi_scale_scanner.hpp"
#include "pmvision/export.hpp"
#include "pmvision/geometry/module_sampler.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"
#include "pmvision/pipeline/pipeline_config.hpp"
#include "pmvision/pipeline/result_observer.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"
#include "pmvision/tracking/motion_tracker.hpp"

namespace pmvision {

/// Aggregate counters, readable from any thread (relaxed snapshots).
struct PipelineStats {
    std::uint64_t framesAcquired = 0;
    std::uint64_t framesProcessed = 0;
    std::uint64_t framesDroppedCapture = 0; ///< Evicted by latest-frame-wins.
    std::uint64_t framesDroppedDecode = 0;
    std::uint64_t codesDecoded = 0;
    std::uint64_t decodeFailures = 0;
    std::uint64_t arenaExhaustions = 0;
};

/// Dependency-injection bundle: every algorithmic stage is replaceable.
/// Unset members are filled by IComponentFactory.
struct PipelineComponents {
    /// Region preprocessor of the decode stage (the scanner owns its own).
    std::unique_ptr<IPreprocessor> preprocessor;
    std::unique_ptr<IMultiScaleScanner> scanner;
    std::unique_ptr<IAlignmentDetector> alignmentDetector;
    std::unique_ptr<IShutterCompensator> shutterCompensator;
    std::unique_ptr<IModuleSampler> moduleSampler;
    std::unique_ptr<IQrDecoder> decoder;
    /// One tracker per possible simultaneous code (pool, no runtime allocation).
    std::unique_ptr<IMotionTracker> trackers[kMaxTrackedCodes];
};

/// Abstract Factory for default component implementations (and for
/// platform-specific variants, e.g. a NEON-tuned preprocessor).
class PMVISION_API IComponentFactory {
public:
    virtual ~IComponentFactory();
    IComponentFactory(const IComponentFactory&) = delete;
    IComponentFactory& operator=(const IComponentFactory&) = delete;
    IComponentFactory(IComponentFactory&&) = delete;
    IComponentFactory& operator=(IComponentFactory&&) = delete;

    /// Fills every null member of `components` according to `config`.
    /// Cold path: allocates.
    [[nodiscard]] virtual Status populate(const PipelineConfig& config, PipelineComponents& components) = 0;

protected:
    IComponentFactory() = default;
};

/// Capture -> Detect -> Decode pipeline facade.
///
/// Threading (ThreeStage):
///   capture thread : IFrameSource::acquire -> LatestValue<FrameView>  (drop-oldest, release evicted)
///   detect thread  : tracker.predict -> ROI scan / pyramid fallback -> MpmcRingBuffer<DecodeJob>
///   decode thread  : shutter-compensated grid -> sample -> ISO 18004 decode -> observers -> release
/// No mutex or heap allocation on any of these paths after start().
class PMVISION_API IQrPipeline {
public:
    virtual ~IQrPipeline();
    IQrPipeline(const IQrPipeline&) = delete;
    IQrPipeline& operator=(const IQrPipeline&) = delete;
    IQrPipeline(IQrPipeline&&) = delete;
    IQrPipeline& operator=(IQrPipeline&&) = delete;

    /// Observers must be added before start(); the list is immutable while running.
    [[nodiscard]] virtual Status addObserver(IResultObserver& observer) = 0;

    /// Starts the stage threads pulling from `source` (ThreeStage mode).
    [[nodiscard]] virtual Status start(IFrameSource& source) = 0;
    /// Joins all threads and releases every outstanding frame buffer.
    virtual void stop() noexcept = 0;
    [[nodiscard]] virtual bool running() const noexcept = 0;

    /// Synchronous single-frame processing on the caller's thread. The frame
    /// buffer is only read during the call. Valid when not running().
    [[nodiscard]] virtual Status processFrame(const FrameView& frame) noexcept = 0;

    [[nodiscard]] virtual PipelineStats stats() const noexcept = 0;
    [[nodiscard]] virtual const PipelineConfig& config() const noexcept = 0;
    [[nodiscard]] virtual const ShutterModel& shutterModel() const noexcept = 0;

protected:
    IQrPipeline() = default;
};

} // namespace pmvision
