// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>

#include "pmvision/core/status.hpp"
#include "pmvision/export.hpp"
#include "pmvision/pipeline/pipeline_config.hpp"
#include "pmvision/pipeline/qr_pipeline.hpp"

namespace pmvision {

/// Creates the reference IQrPipeline.
///
/// Members of `components` that are null are filled by `factory`
/// (DefaultComponentFactory when null). Cold path: allocates the stage
/// arenas (PipelineConfig::arenas) and the component objects; nothing is
/// allocated afterwards, threads excepted (created by start()).
///
/// Stages
///   capture  IFrameSource::acquire -> LatestValue (latest frame wins; an
///            overwritten frame is released immediately)
///   detect   per tracked code: Kalman prediction at the capture time of its
///            centre line -> ROI; ScanRequest over the ROIs (full frame when
///            nothing is tracked and every fullScanIntervalFrames frames);
///            association of candidates with tracks (nearest predicted
///            centre inside the ROI radius), tracker update / miss / new track
///            -> MpmcRingBuffer<DecodeJob> (capacity 2, decodeOverflow)
///   decode   QrSymbolReader per candidate (with the track's motion and the
///            shutter model) -> deduplication per track -> observers ->
///            rolling-shutter evidence (AutoDetect) -> release(frame)
///
/// Threading: ThreeStage runs the three stages on their own threads with
/// lock-free hand-off; threads idle in std::atomic::wait (no mutex, no
/// condition variable). Synchronous mode runs detect + decode inside
/// processFrame(). A frame is held by the pipeline at most until its decode
/// stage finishes; at most 5 frames are in flight (LatestValue 1 + detect 1
/// + queue 2 + decode 1), so the source must allow that many
/// (FrameSourceCapabilities::maxBuffersInFlight, 0 = unbounded), otherwise
/// start() fails with InvalidArgument.
///
/// start(source) calls source.start(); stop() joins the threads, releases
/// every frame still held and calls source.stop(). The source must be
/// opened by the caller and outlive the pipeline run.
///
/// shutterModel() is owned by the decode stage: read it from observer
/// callbacks or while the pipeline is stopped.
[[nodiscard]] PMVISION_API Status createPipeline(const PipelineConfig& config, std::unique_ptr<IQrPipeline>& out,
                                                 PipelineComponents components = {},
                                                 IComponentFactory* factory = nullptr);

/// Frames the reference pipeline can hold at once (see createPipeline()).
inline constexpr std::uint32_t kPipelineFramesInFlight = 5;

} // namespace pmvision
