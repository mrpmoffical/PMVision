// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/export.hpp"
#include "pmvision/pipeline/qr_pipeline.hpp"

namespace pmvision {

/// Default IComponentFactory: the library's reference implementations, each
/// stage with its own instances (stages run on different threads):
///
///   scanner            MultiScaleScanner over its own luma extractor,
///                      a ThreadPoolExecutor of resolveDetectThreads(
///                      config.detectThreads) threads shared by its integral
///                      image, thresholder, blur analysis and deblur,
///                      preprocessor (Bradley-Roth / Sauvola per config,
///                      blur analysis + deblur if enableDeblur), finder
///                      detector and grouper
///   preprocessor       decode-stage region preprocessor (same settings)
///   alignmentDetector  AlignmentPatternDetector
///   shutterCompensator RollingShutterCompensator if
///                      enableShutterCompensation (it falls back to the global
///                      model whenever the shutter is global or motion is
///                      unknown), else GlobalShutterCompensator
///   moduleSampler      GridModuleSampler
///   decoder            QrDecoder with BCH, Reed-Solomon, charset converter
///                      and bitstream parser (config.decoder options)
///   trackers[]         KalmanMotionTracker (config.tracker)
///
/// Composite stages own their collaborators. Members that are already set
/// are left untouched (partial injection). Cold path: allocates; throws
/// std::bad_alloc on exhaustion.
/// Detect-stage thread count for PipelineConfig::detectThreads (0 = auto:
/// 1 on machines with <= 4 hardware threads, else min(4, threads - 3),
/// leaving cores for capture, decode and the application).
[[nodiscard]] PMVISION_API std::uint32_t resolveDetectThreads(std::uint32_t requested) noexcept;

class PMVISION_API DefaultComponentFactory final : public IComponentFactory {
public:
    DefaultComponentFactory() noexcept = default;
    ~DefaultComponentFactory() override;

    [[nodiscard]] Status populate(const PipelineConfig& config, PipelineComponents& components) override;
};

} // namespace pmvision
