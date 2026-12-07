// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/pipeline/standard_pipeline.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <thread>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/ring_buffer.hpp"
#include "pmvision/core/static_vector.hpp"
#include "pmvision/pipeline/component_factory.hpp"
#include "pmvision/pipeline/symbol_reader.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace pmvision {

namespace {

constexpr std::size_t kMaxObservers = 16;
constexpr std::size_t kDecodeQueueCapacity = 2;
constexpr DurationNs kAcquireTimeoutNs = 50'000'000; // 50 ms: bounds stop() latency

[[nodiscard]] std::int64_t steadyNowNs() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

/// Pins the calling thread (called first thing in each stage thread, so it
/// works whatever std::thread::native_handle() is: HANDLE with MSVC,
/// winpthreads pthread_t with MinGW, pthread_t on Linux).
void pinCurrentThread(std::int32_t core) noexcept {
    if (core < 0) {
        return;
    }
#if defined(_WIN32)
    if (core < 64) {
        (void)SetThreadAffinityMask(GetCurrentThread(), DWORD_PTR{1} << static_cast<unsigned>(core));
    }
#elif defined(__linux__)
    if (core < CPU_SETSIZE) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(static_cast<unsigned>(core), &set);
        (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
#endif
}

/// FNV-1a over the decoded payload (deduplication key).
[[nodiscard]] std::uint64_t payloadHash(const QrDecodeResult& r) noexcept {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const std::uint8_t b : r.bytes()) {
        h ^= b;
        h *= 0x100000001b3ULL;
    }
    h ^= static_cast<std::uint64_t>(r.payloadLength);
    return h;
}

/// Symbol outline and centre from the three finder centres (affine model).
void candidateGeometry(const QrCandidate& c, Quad& corners, Point2f& center) noexcept {
    const std::int32_t version = std::clamp(c.estimatedVersion, kMinVersion, kMaxVersion);
    const auto dim = static_cast<float>(dimensionForVersion(version));
    const Point2f u = (c.topRight.center - c.topLeft.center) * (1.0F / (dim - 7.0F));
    const Point2f v = (c.bottomLeft.center - c.topLeft.center) * (1.0F / (dim - 7.0F));
    const Point2f origin = c.topLeft.center - (u + v) * 3.5F; // module (0, 0)
    corners.corners[0] = origin;
    corners.corners[1] = origin + u * dim;
    corners.corners[2] = origin + (u + v) * dim;
    corners.corners[3] = origin + v * dim;
    center = origin + (u + v) * (0.5F * dim);
}

struct CapturedFrame {
    FrameView frame{};
    std::int64_t acquiredSteadyNs = 0;
};

struct JobItem {
    QrCandidate candidate{};
    MotionEstimate motion{};
    std::uint32_t trackId = 0;
    std::uint8_t slot = 0;
    bool fromRoi = false;
    Quad outline{};
};

struct DecodeJob {
    FrameView frame{};
    bool ownsFrame = false; ///< Release to the source after decoding (threaded mode).
    StaticVector<JobItem, kMaxTrackedCodes> items{};
    StaticVector<Rect, kMaxTrackedCodes> rois{};
    FrameStats stats{};
    std::int64_t acquiredSteadyNs = 0;
    std::int64_t detectStartSteadyNs = 0;
};

struct TrackSlot {
    std::uint32_t trackId = 0;
    bool active = false;
    PredictedRoi roi{};
};

struct DedupEntry {
    std::uint32_t trackId = 0;
    std::uint64_t hash = 0;
};

class StandardQrPipeline final : public IQrPipeline {
public:
    StandardQrPipeline(const PipelineConfig& config, PipelineComponents&& c)
        : config_(config),
          components_(std::move(c)),
          reader_(*components_.preprocessor, *components_.alignmentDetector, *components_.shutterCompensator,
                  *components_.moduleSampler, *components_.decoder),
          detectArena_(config.arenas.detectBytes),
          decodeArena_(config.arenas.decodeBytes) {}

    ~StandardQrPipeline() override { stop(); }

    [[nodiscard]] Status addObserver(IResultObserver& observer) override {
        if (running()) {
            return ErrorCode::AlreadyStarted;
        }
        if (!observers_.pushBack(&observer)) {
            return ErrorCode::QueueFull;
        }
        return Status::ok();
    }

    [[nodiscard]] Status start(IFrameSource& source) override {
        if (running()) {
            return ErrorCode::AlreadyStarted;
        }
        if (config_.threading != ThreadingModel::ThreeStage) {
            return ErrorCode::InvalidArgument;
        }
        const FrameSourceCapabilities caps = source.capabilities();
        if (caps.maxBuffersInFlight != 0 && caps.maxBuffersInFlight < kPipelineFramesInFlight) {
            return ErrorCode::InvalidArgument;
        }
        if (const Status s = source.start(); !s) {
            return s;
        }
        source_ = &source;
        activeShutter_ = source.config().shutter;
        resetState();
        stopFlag_.store(false, std::memory_order_relaxed);
        running_.store(true, std::memory_order_release);
        // Thread creation is the only allocation after construction.
        decodeThread_ = std::thread([this] {
            pinCurrentThread(config_.affinity.decode);
            decodeLoop();
        });
        detectThread_ = std::thread([this] {
            pinCurrentThread(config_.affinity.detect);
            detectLoop();
        });
        captureThread_ = std::thread([this] {
            pinCurrentThread(config_.affinity.capture);
            captureLoop();
        });
        return Status::ok();
    }

    void stop() noexcept override {
        if (!running_.load(std::memory_order_acquire)) {
            return;
        }
        stopFlag_.store(true, std::memory_order_release);
        frameSignal_.fetch_add(1, std::memory_order_release);
        frameSignal_.notify_all();
        jobSignal_.fetch_add(1, std::memory_order_release);
        jobSignal_.notify_all();
        if (captureThread_.joinable()) {
            captureThread_.join();
        }
        if (detectThread_.joinable()) {
            detectThread_.join();
        }
        if (decodeThread_.joinable()) {
            decodeThread_.join();
        }
        // Release every frame still held: an unconsumed latest frame and
        // queued jobs.
        if (CapturedFrame* f = latest_.tryAcquire(); f != nullptr) {
            source_->release(f->frame.metadata().bufferToken);
            framesDroppedCapture_.fetch_add(1, std::memory_order_relaxed);
        }
        DecodeJob job;
        while (queue_.tryPop(job)) {
            if (job.ownsFrame) {
                source_->release(job.frame.metadata().bufferToken);
                framesDroppedDecode_.fetch_add(1, std::memory_order_relaxed);
            }
        }
        source_->stop();
        source_ = nullptr;
        running_.store(false, std::memory_order_release);
    }

    [[nodiscard]] bool running() const noexcept override { return running_.load(std::memory_order_acquire); }

    [[nodiscard]] Status processFrame(const FrameView& frame) noexcept override {
        if (running()) {
            return ErrorCode::AlreadyStarted;
        }
        if (frame.empty()) {
            return ErrorCode::InvalidFrame;
        }
        activeShutter_ = config_.shutter;
        framesAcquired_.fetch_add(1, std::memory_order_relaxed);
        DecodeJob job;
        const std::int64_t now = steadyNowNs();
        const Status s = detectStep(frame, now, job);
        if (!s) {
            return s;
        }
        job.ownsFrame = false;
        decodeStep(job);
        return Status::ok();
    }

    [[nodiscard]] PipelineStats stats() const noexcept override {
        PipelineStats s;
        s.framesAcquired = framesAcquired_.load(std::memory_order_relaxed);
        s.framesProcessed = framesProcessed_.load(std::memory_order_relaxed);
        s.framesDroppedCapture = framesDroppedCapture_.load(std::memory_order_relaxed);
        s.framesDroppedDecode = framesDroppedDecode_.load(std::memory_order_relaxed);
        s.codesDecoded = codesDecoded_.load(std::memory_order_relaxed);
        s.decodeFailures = decodeFailures_.load(std::memory_order_relaxed);
        s.arenaExhaustions = arenaExhaustions_.load(std::memory_order_relaxed);
        return s;
    }

    [[nodiscard]] const PipelineConfig& config() const noexcept override { return config_; }
    [[nodiscard]] const ShutterModel& shutterModel() const noexcept override { return decodeShutter_; }

private:
    // ------------------------------------------------------------------
    // Threads
    // ------------------------------------------------------------------

    void captureLoop() noexcept {
        while (!stopFlag_.load(std::memory_order_acquire)) {
            FrameView frame;
            const Status s = source_->acquire(frame, kAcquireTimeoutNs);
            if (!s) {
                if (s.code() == ErrorCode::Timeout) {
                    continue;
                }
                pendingCaptureError_.store(static_cast<std::uint8_t>(s.code()), std::memory_order_relaxed);
                if (s.code() == ErrorCode::EndOfStream || s.code() == ErrorCode::NotStarted) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            framesAcquired_.fetch_add(1, std::memory_order_relaxed);
            CapturedFrame& slot = latest_.writeSlot();
            slot.frame = frame;
            slot.acquiredSteadyNs = steadyNowNs();
            CapturedFrame overwritten;
            if (latest_.publish(overwritten)) {
                source_->release(overwritten.frame.metadata().bufferToken);
                framesDroppedCapture_.fetch_add(1, std::memory_order_relaxed);
            }
            frameSignal_.fetch_add(1, std::memory_order_release);
            frameSignal_.notify_one();
        }
    }

    void detectLoop() noexcept {
        while (true) {
            const std::uint32_t seen = frameSignal_.load(std::memory_order_acquire);
            CapturedFrame* captured = latest_.tryAcquire();
            if (captured == nullptr) {
                if (stopFlag_.load(std::memory_order_acquire)) {
                    return;
                }
                frameSignal_.wait(seen, std::memory_order_acquire);
                continue;
            }
            const FrameView frame = captured->frame;
            DecodeJob job;
            const Status s = detectStep(frame, captured->acquiredSteadyNs, job);
            if (!s) {
                // Arena exhaustion or invalid frame: drop it, keep running.
                source_->release(frame.metadata().bufferToken);
                framesDroppedDecode_.fetch_add(1, std::memory_order_relaxed);
                continue;
            }
            job.ownsFrame = true;
            DecodeJob evicted;
            bool didEvict = false;
            const std::uint64_t token = job.frame.metadata().bufferToken;
            const bool pushed = queue_.push(std::move(job), config_.decodeOverflow, evicted, didEvict);
            if (didEvict && evicted.ownsFrame) {
                source_->release(evicted.frame.metadata().bufferToken);
                framesDroppedDecode_.fetch_add(1, std::memory_order_relaxed);
            }
            if (!pushed) {
                source_->release(token);
                framesDroppedDecode_.fetch_add(1, std::memory_order_relaxed);
                continue;
            }
            jobSignal_.fetch_add(1, std::memory_order_release);
            jobSignal_.notify_one();
        }
    }

    void decodeLoop() noexcept {
        DecodeJob job;
        while (true) {
            const std::uint32_t seen = jobSignal_.load(std::memory_order_acquire);
            if (!queue_.tryPop(job)) {
                if (stopFlag_.load(std::memory_order_acquire)) {
                    return;
                }
                jobSignal_.wait(seen, std::memory_order_acquire);
                continue;
            }
            decodeStep(job);
            if (job.ownsFrame) {
                source_->release(job.frame.metadata().bufferToken);
            }
        }
    }

    // ------------------------------------------------------------------
    // Stages
    // ------------------------------------------------------------------

    void resetState() noexcept {
        for (std::size_t i = 0; i < kMaxTrackedCodes; ++i) {
            slots_[i] = TrackSlot{};
            dedup_[i] = DedupEntry{};
            if (components_.trackers[i]) {
                components_.trackers[i]->reset();
            }
        }
        frameCounter_ = 0;
        decodeShutterSize_ = Size2i{};
        publishedRolling_.store(false, std::memory_order_relaxed);
        publishedLineDelayNs_.store(0.0, std::memory_order_relaxed);
    }

    /// Detect-stage view of the shutter: the configured model, with the
    /// AutoDetect decision published by the decode stage.
    [[nodiscard]] ShutterModel detectShutter(Size2i size) const noexcept {
        ShutterConfig cfg = activeShutter_;
        if (cfg.mode == ShutterMode::AutoDetect) {
            if (publishedRolling_.load(std::memory_order_relaxed)) {
                cfg.mode = ShutterMode::RollingShutter;
                cfg.lineDelayNs = publishedLineDelayNs_.load(std::memory_order_relaxed);
            } else {
                cfg.mode = ShutterMode::GlobalShutter;
            }
        }
        return ShutterModel{cfg, size};
    }

    [[nodiscard]] Status detectStep(const FrameView& frame, std::int64_t acquiredSteadyNs, DecodeJob& job) noexcept {
        const std::int64_t detectStart = steadyNowNs();
        job = DecodeJob{};
        job.frame = frame;
        job.acquiredSteadyNs = acquiredSteadyNs;
        job.detectStartSteadyNs = detectStart;
        job.stats.frameIndex = frame.metadata().frameIndex;
        job.stats.captureToDetectNs = detectStart - acquiredSteadyNs;

        const Size2i size = frame.size();
        const TimestampNs t0 = frame.metadata().timestampNs;
        const ShutterModel shutter = detectShutter(size);
        const std::size_t maxCodes = std::min(config_.maxCodesPerFrame, kMaxTrackedCodes);

        // 1. Predicted ROIs of the tracked codes, at the capture time of the
        // predicted centre line (one refinement step: the line moves little).
        ScanRequest request;
        request.maxPyramidLevels = config_.maxPyramidLevels;
        request.fullFrameFallback = true;
        bool anyTracked = false;
        Point2f motionHint{};
        for (std::size_t i = 0; i < kMaxTrackedCodes; ++i) {
            TrackSlot& slot = slots_[i];
            slot.roi = PredictedRoi{};
            if (!slot.active || !config_.enableTracking) {
                continue;
            }
            IMotionTracker& tracker = *components_.trackers[i];
            PredictedRoi roi = tracker.predict(t0, size);
            if (roi.valid) {
                roi = tracker.predict(shutter.captureTimeNs(t0, roi.center), size);
            }
            slot.roi = roi;
            if (roi.valid) {
                anyTracked = true;
                (void)request.regions.pushBack(roi.roi);
                const MotionEstimate m = tracker.motion();
                if (m.valid) {
                    motionHint = m.velocityPxPerSec;
                }
            }
        }
        const bool periodicFull = config_.fullScanIntervalFrames != 0 &&
                                  frameCounter_ % config_.fullScanIntervalFrames == 0;
        ++frameCounter_;
        if (!anyTracked || periodicFull) {
            request.regions.clear();
            // The tracked velocity says nothing about codes a full scan is
            // looking for: let the blur analyser estimate the axis itself
            // (forcing the tracked axis onto the whole frame triggered
            // needless full-frame deblurring in bench_pipeline).
            motionHint = Point2f{};
        }
        job.stats.usedPredictedRoi = !request.regions.empty();
        job.rois.clear();
        for (const Rect& r : request.regions) {
            (void)job.rois.pushBack(r);
        }

        // 2. Scan.
        detectArena_.reset();
        std::array<QrCandidate, kMaxCandidates> candidates{};
        const Result<std::size_t> n = components_.scanner->scan(frame, request, motionHint, candidates, detectArena_);
        if (!n) {
            if (n.error() == ErrorCode::OutOfMemory) {
                arenaExhaustions_.fetch_add(1, std::memory_order_relaxed);
            }
            if (n.error() == ErrorCode::OutOfMemory || n.error() == ErrorCode::InvalidArgument) {
                return n.status();
            }
        }
        const std::size_t count = n ? std::min(*n, maxCodes) : 0U;
        job.stats.fullFrameFallback = request.regions.empty();
        job.stats.candidates = static_cast<std::uint16_t>(count);

        // 3. Associate candidates with tracks (greedy, nearest predicted
        // centre inside the ROI radius).
        std::array<Point2f, kMaxCandidates> centres{};
        std::array<Quad, kMaxCandidates> outlines{};
        std::array<std::int8_t, kMaxCandidates> assigned{};
        assigned.fill(-1);
        std::array<bool, kMaxTrackedCodes> slotMatched{};
        for (std::size_t c = 0; c < count; ++c) {
            candidateGeometry(candidates[c], outlines[c], centres[c]);
        }
        if (config_.enableTracking) {
            while (true) {
                float best = 0.0F;
                std::size_t bestC = kMaxCandidates;
                std::size_t bestS = kMaxTrackedCodes;
                for (std::size_t c = 0; c < count; ++c) {
                    if (assigned[c] >= 0) {
                        continue;
                    }
                    for (std::size_t s = 0; s < kMaxTrackedCodes; ++s) {
                        if (!slots_[s].active || slotMatched[s] || !slots_[s].roi.valid) {
                            continue;
                        }
                        const float d = distance(centres[c], slots_[s].roi.center);
                        if (d <= slots_[s].roi.searchRadiusPx && (bestC == kMaxCandidates || d < best)) {
                            best = d;
                            bestC = c;
                            bestS = s;
                        }
                    }
                }
                if (bestC == kMaxCandidates) {
                    break;
                }
                assigned[bestC] = static_cast<std::int8_t>(bestS);
                slotMatched[bestS] = true;
            }
        }

        // 4. Tracker updates, misses and new tracks.
        for (std::size_t c = 0; c < count; ++c) {
            JobItem item;
            item.candidate = candidates[c];
            item.outline = outlines[c];
            TrackObservation obs;
            obs.corners = outlines[c];
            obs.center = centres[c];
            obs.moduleSize = candidates[c].moduleSize;
            obs.timestampNs = shutter.captureTimeNs(t0, centres[c]);
            obs.confidence = 1.0F;
            if (config_.enableTracking) {
                std::int32_t s = assigned[c];
                if (s >= 0) {
                    item.fromRoi = job.stats.usedPredictedRoi;
                } else {
                    for (std::size_t k = 0; k < kMaxTrackedCodes; ++k) {
                        if (!slots_[k].active) {
                            s = static_cast<std::int32_t>(k);
                            slots_[k].active = true;
                            slots_[k].trackId = nextTrackId_++;
                            if (nextTrackId_ == 0) {
                                nextTrackId_ = 1;
                            }
                            components_.trackers[k]->reset();
                            slotMatched[k] = true;
                            break;
                        }
                    }
                }
                if (s >= 0) {
                    const auto si = static_cast<std::size_t>(s);
                    IMotionTracker& tracker = *components_.trackers[si];
                    tracker.update(obs);
                    item.motion = tracker.motion();
                    item.trackId = slots_[si].trackId;
                    item.slot = static_cast<std::uint8_t>(si);
                } else {
                    item.slot = kNoSlot;
                }
            } else {
                item.slot = kNoSlot;
            }
            (void)job.items.pushBack(item);
        }
        if (config_.enableTracking) {
            for (std::size_t s = 0; s < kMaxTrackedCodes; ++s) {
                if (slots_[s].active && !slotMatched[s]) {
                    IMotionTracker& tracker = *components_.trackers[s];
                    tracker.markMissed(t0);
                    if (!tracker.isLocked()) {
                        slots_[s].active = false;
                        tracker.reset();
                    }
                }
            }
        }
        job.stats.detectNs = steadyNowNs() - detectStart;
        return Status::ok();
    }

    void decodeStep(DecodeJob& job) noexcept {
        const std::int64_t decodeStart = steadyNowNs();
        if (const auto err = pendingCaptureError_.exchange(0, std::memory_order_relaxed); err != 0) {
            notifyError(static_cast<ErrorCode>(err), job.stats.frameIndex);
        }
        const Size2i size = job.frame.size();
        if (!(decodeShutterSize_ == size)) {
            decodeShutter_ = ShutterModel{activeShutter_, size};
            decodeShutterSize_ = size;
        }
        std::uint16_t decoded = 0;
        annotations_.frameIndex = job.stats.frameIndex;
        annotations_.frameSize = size;
        annotations_.predictedRois.clear();
        for (const Rect& r : job.rois) {
            (void)annotations_.predictedRois.pushBack(r);
        }
        annotations_.symbols.clear();
        for (const JobItem& item : job.items) {
            SymbolAnnotation note;
            note.finders[0] = item.candidate.topLeft.center;
            note.finders[1] = item.candidate.topRight.center;
            note.finders[2] = item.candidate.bottomLeft.center;
            note.outline = item.outline;
            note.trackId = item.trackId;
            decodeArena_.reset();
            SymbolGeometry geometry;
            const Status s = reader_.read(job.frame, item.candidate, item.motion, decodeShutter_, decodeArena_,
                                          result_.decoded, &geometry);
            if (!s) {
                decodeFailures_.fetch_add(1, std::memory_order_relaxed);
                if (s.code() == ErrorCode::OutOfMemory) {
                    arenaExhaustions_.fetch_add(1, std::memory_order_relaxed);
                    notifyError(s.code(), job.stats.frameIndex);
                }
                (void)annotations_.symbols.pushBack(note);
                continue;
            }
            ++decoded;
            note.outline = geometry.corners;
            note.decoded = true;
            (void)annotations_.symbols.pushBack(note);
            codesDecoded_.fetch_add(1, std::memory_order_relaxed);

            // Rolling-shutter evidence for AutoDetect.
            if (activeShutter_.mode == ShutterMode::AutoDetect && item.motion.valid) {
                const Result<LineDelayObservation> e =
                    components_.shutterCompensator->estimateLineDelay(geometry.observation, item.motion, decodeShutter_);
                if (e && e->weight > 0.0) {
                    decodeShutter_.observeLineDelay(e->lineDelayNs, e->weight);
                    publishedLineDelayNs_.store(decodeShutter_.lineDelayNs(), std::memory_order_relaxed);
                    publishedRolling_.store(decodeShutter_.isRolling(), std::memory_order_relaxed);
                }
            }

            const bool tracked = item.slot != kNoSlot;
            const std::uint64_t hash = payloadHash(result_.decoded);
            if (config_.deduplicateResults && tracked) {
                DedupEntry& d = dedup_[item.slot];
                if (d.trackId == item.trackId && d.hash == hash) {
                    continue;
                }
                d.trackId = item.trackId;
                d.hash = hash;
            }
            result_.corners = geometry.corners;
            result_.trackId = item.trackId;
            result_.frameIndex = job.stats.frameIndex;
            result_.captureTimestampNs = decodeShutter_.captureTimeNs(job.frame.metadata().timestampNs, geometry.center);
            result_.decodeTimestampNs = steadyNowNs();
            result_.blur = geometry.blur;
            result_.fromPredictedRoi = item.fromRoi;
            for (IResultObserver* o : observers_) {
                o->onDetection(result_);
            }
        }
        const std::int64_t end = steadyNowNs();
        job.stats.decodeNs = end - decodeStart;
        job.stats.endToEndNs = end - job.acquiredSteadyNs;
        job.stats.decoded = decoded;
        framesProcessed_.fetch_add(1, std::memory_order_relaxed);
        for (IResultObserver* o : observers_) {
            o->onFrameAnnotated(annotations_);
        }
        for (IResultObserver* o : observers_) {
            o->onFrameProcessed(job.stats);
        }
    }

    void notifyError(ErrorCode code, std::uint64_t frameIndex) noexcept {
        for (IResultObserver* o : observers_) {
            o->onError(code, frameIndex);
        }
    }

    static constexpr std::uint8_t kNoSlot = 0xFF;

    PipelineConfig config_;
    PipelineComponents components_;
    QrSymbolReader reader_;
    StaticVector<IResultObserver*, kMaxObservers> observers_{};
    IFrameSource* source_ = nullptr;
    ShutterConfig activeShutter_{};

    // Threads and hand-off.
    std::thread captureThread_;
    std::thread detectThread_;
    std::thread decodeThread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stopFlag_{false};
    LatestValue<CapturedFrame> latest_;
    MpmcRingBuffer<DecodeJob, kDecodeQueueCapacity> queue_;
    alignas(kCacheLineSize) std::atomic<std::uint32_t> frameSignal_{0};
    alignas(kCacheLineSize) std::atomic<std::uint32_t> jobSignal_{0};
    std::atomic<std::uint8_t> pendingCaptureError_{0};

    // Detect stage (detect thread only).
    ArenaAllocator detectArena_;
    std::array<TrackSlot, kMaxTrackedCodes> slots_{};
    std::uint64_t frameCounter_ = 0;
    std::uint32_t nextTrackId_ = 1;

    // Decode stage (decode thread only).
    ArenaAllocator decodeArena_;
    ShutterModel decodeShutter_{};
    Size2i decodeShutterSize_{};
    std::array<DedupEntry, kMaxTrackedCodes> dedup_{};
    QrDetection result_{};
    FrameAnnotations annotations_{};
    static_assert(kMaxAnnotatedSymbols >= kMaxTrackedCodes);

    // Decode -> detect: AutoDetect decision.
    std::atomic<bool> publishedRolling_{false};
    std::atomic<double> publishedLineDelayNs_{0.0};

    // Statistics.
    std::atomic<std::uint64_t> framesAcquired_{0};
    std::atomic<std::uint64_t> framesProcessed_{0};
    std::atomic<std::uint64_t> framesDroppedCapture_{0};
    std::atomic<std::uint64_t> framesDroppedDecode_{0};
    std::atomic<std::uint64_t> codesDecoded_{0};
    std::atomic<std::uint64_t> decodeFailures_{0};
    std::atomic<std::uint64_t> arenaExhaustions_{0};
};

} // namespace

Status createPipeline(const PipelineConfig& config, std::unique_ptr<IQrPipeline>& out, PipelineComponents components,
                      IComponentFactory* factory) {
    if (const Status s = config.validate(); !s) {
        return s;
    }
    DefaultComponentFactory defaults;
    IComponentFactory& f = factory != nullptr ? *factory : defaults;
    if (const Status s = f.populate(config, components); !s) {
        return s;
    }
    if (!components.scanner || !components.preprocessor || !components.alignmentDetector ||
        !components.shutterCompensator || !components.moduleSampler || !components.decoder) {
        return ErrorCode::InvalidArgument;
    }
    for (const auto& t : components.trackers) {
        if (!t) {
            return ErrorCode::InvalidArgument;
        }
    }
    out = std::make_unique<StandardQrPipeline>(config, std::move(components));
    return Status::ok();
}

} // namespace pmvision
