// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>

#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/core/ring_buffer.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"
#include "pmvision/tracking/motion_types.hpp"

namespace pmvision {

inline constexpr std::size_t kMaxTrackedCodes = 8;

enum class ThreadingModel : std::uint8_t {
    Synchronous, ///< processFrame() runs every stage on the caller's thread.
    ThreeStage   ///< Capture | Preprocess+Detect | Geometry+Decode, lock-free hand-off.
};

/// Pins a stage thread to a CPU core (-1 = no affinity).
struct StageAffinity {
    std::int32_t capture = -1;
    std::int32_t detect = -1;
    std::int32_t decode = -1;
    /// Detect-stage worker threads (see detectThreads) are pinned to
    /// detectWorkersFirstCore, +1, +2, ... (-1 = no affinity).
    std::int32_t detectWorkersFirstCore = -1;
};

/// Per-stage arena budgets. Defaults cover 4K (3840x2160) luma with
/// integral + squared integral + binary + one pyramid; tune with
/// ArenaAllocator::highWaterMark().
struct ArenaBudget {
    std::size_t detectBytes = std::size_t{96} << 20U;
    std::size_t decodeBytes = std::size_t{4} << 20U;
};

struct PipelineConfig {
    ThreadingModel threading = ThreadingModel::ThreeStage;
    /// Threads that split the detect stage's image kernels (integral image,
    /// thresholding, blur analysis, deblurring) into row bands, including the
    /// detect thread itself. 0 = auto (resolveDetectThreads), 1 = serial.
    std::uint32_t detectThreads = 0;
    /// Capture -> detect hand-off. DropOldest = latest-frame-wins (lowest latency).
    OverflowPolicy captureOverflow = OverflowPolicy::DropOldest;
    /// Detect -> decode hand-off. RejectNewest keeps decode work bounded.
    OverflowPolicy decodeOverflow = OverflowPolicy::DropOldest;
    StageAffinity affinity{};
    ArenaBudget arenas{};

    std::size_t maxCodesPerFrame = 4;   ///< <= kMaxTrackedCodes
    bool enableTracking = true;         ///< Predictive ROI.
    bool enableDeblur = true;
    bool enableShutterCompensation = true;
    std::int32_t maxPyramidLevels = 3;
    /// Suppress repeated callbacks for an unchanged payload on the same track.
    bool deduplicateResults = true;
    /// While codes are tracked, the detector scans only their predicted ROIs;
    /// every n-th frame it scans the full frame instead to pick up new codes
    /// (0 = full-frame scans only when nothing is tracked).
    std::uint32_t fullScanIntervalFrames = 15;
    /// Shutter model for processFrame(). start(source) uses the source's
    /// CameraConfig::shutter instead (it describes that sensor).
    ShutterConfig shutter{};

    ThresholdParams threshold{};
    BlurParams blur{};
    FinderDetectorParams finder{};
    TrackerParams tracker{};
    QrDecoderOptions decoder{};

    [[nodiscard]] Status validate() const noexcept {
        if (maxCodesPerFrame == 0 || maxCodesPerFrame > kMaxTrackedCodes) {
            return ErrorCode::InvalidArgument;
        }
        if (maxPyramidLevels < 1 || maxPyramidLevels > 6) {
            return ErrorCode::InvalidArgument;
        }
        if (arenas.detectBytes == 0 || arenas.decodeBytes == 0) {
            return ErrorCode::InvalidArgument;
        }
        return Status::ok();
    }
};

} // namespace pmvision
