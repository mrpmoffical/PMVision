// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/pipeline/symbol_reader.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "pmvision/core/static_vector.hpp"
#include "pmvision/decoding/qr_types.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kCells = static_cast<std::size_t>(kMaxDimension) * static_cast<std::size_t>(kMaxDimension);

[[nodiscard]] std::int32_t versionFromSpacing(const QrCandidate& c) noexcept {
    if (isValidVersion(c.estimatedVersion)) {
        return c.estimatedVersion;
    }
    if (!(c.moduleSize > 0.0F)) {
        return 0;
    }
    const float spacing =
        0.5F * (distance(c.topLeft.center, c.topRight.center) + distance(c.topLeft.center, c.bottomLeft.center));
    const float dim = spacing / c.moduleSize + 7.0F;
    const auto v = static_cast<std::int32_t>(std::lround((dim - 17.0F) / 4.0F));
    return std::clamp(v, kMinVersion, kMaxVersion);
}

/// Higher = the attempt got further through the chain.
[[nodiscard]] int rank(ErrorCode e) noexcept {
    switch (e) {
    case ErrorCode::TooManyErrors:
    case ErrorCode::BitstreamCorrupt:
    case ErrorCode::UnsupportedFeature:
        return 4;
    case ErrorCode::VersionInfoUnreadable:
        return 3;
    case ErrorCode::FormatInfoUnreadable:
        return 2;
    default:
        return 1;
    }
}

[[nodiscard]] Point2f toPoint(Point2i p) noexcept { return {static_cast<float>(p.x), static_cast<float>(p.y)}; }

void shiftCandidate(QrCandidate& c, Point2f d) noexcept {
    c.topLeft.center = c.topLeft.center + d;
    c.topRight.center = c.topRight.center + d;
    c.bottomLeft.center = c.bottomLeft.center + d;
}

[[nodiscard]] Rect decodeRegion(const QrCandidate& c, float marginModules, Rect frameBounds) noexcept {
    const Point2f br = c.topRight.center + c.bottomLeft.center - c.topLeft.center;
    const Point2f pts[4] = {c.topLeft.center, c.topRight.center, c.bottomLeft.center, br};
    float minX = pts[0].x;
    float maxX = pts[0].x;
    float minY = pts[0].y;
    float maxY = pts[0].y;
    for (const Point2f& p : pts) {
        minX = std::min(minX, p.x);
        maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
    }
    // Finder centres lie 3.5 modules inside the corners along both axes,
    // i.e. up to 3.5 * sqrt(2) ~ 5 modules from a corner.
    const float m = (5.0F + marginModules) * c.moduleSize;
    const auto x0 = static_cast<std::int32_t>(std::floor(minX - m));
    const auto y0 = static_cast<std::int32_t>(std::floor(minY - m));
    const auto x1 = static_cast<std::int32_t>(std::ceil(maxX + m));
    const auto y1 = static_cast<std::int32_t>(std::ceil(maxY + m));
    Rect r{x0, y0, x1 - x0 + 1, y1 - y0 + 1};
    if (!c.boundingBox.empty()) {
        const std::int32_t l = std::min(r.x, c.boundingBox.x);
        const std::int32_t t = std::min(r.y, c.boundingBox.y);
        const std::int32_t rr = std::max(r.right(), c.boundingBox.right());
        const std::int32_t b = std::max(r.bottom(), c.boundingBox.bottom());
        r = Rect{l, t, rr - l, b - t};
    }
    return r.intersect(frameBounds);
}

} // namespace

QrSymbolReader::QrSymbolReader(IPreprocessor& preprocessor, IAlignmentDetector& alignment,
                               IShutterCompensator& compensator, IModuleSampler& sampler, IQrDecoder& decoder,
                               const SymbolReaderParams& params, const GridRefinerParams& refinerParams) noexcept
    : preprocessor_(preprocessor),
      alignment_(alignment),
      compensator_(compensator),
      sampler_(sampler),
      decoder_(decoder),
      refiner_(alignment, refinerParams),
      params_(params) {}

Status QrSymbolReader::read(const FrameView& frame, const QrCandidate& candidate, const MotionEstimate& motion,
                            const ShutterModel& shutter, ArenaAllocator& arena, QrDecodeResult& out,
                            SymbolGeometry* geometry) noexcept {
    const std::int32_t estimate = versionFromSpacing(candidate);
    if (estimate == 0) {
        return ErrorCode::InvalidArgument;
    }
    const Rect region = decodeRegion(candidate, params_.regionMarginModules, frame.bounds());
    if (region.empty()) {
        return ErrorCode::InvalidArgument;
    }

    const ScopedArenaRewind guard(arena);
    PreprocessedFrame pre{};
    const Point2f hint = motion.valid ? motion.velocityPxPerSec : Point2f{};
    if (const Status s = preprocessor_.process(frame, region, hint, arena, pre); !s) {
        return s;
    }
    const std::span<ModuleMatrix> modules = arena.allocateConstructed<ModuleMatrix>(1);
    const std::span<std::uint8_t> confidence = arena.allocate<std::uint8_t>(kCells);
    if (modules.empty() || confidence.size() < kCells) {
        return ErrorCode::OutOfMemory;
    }

    // Version hypotheses: estimate, then +-1 .. +-r.
    StaticVector<std::int32_t, 2 * 8 + 2> queue;
    (void)queue.pushBack(estimate);
    const std::int32_t radius = std::clamp(params_.versionSearchRadius, 0, 8);
    for (std::int32_t d = 1; d <= radius; ++d) {
        for (const std::int32_t v : {estimate + d, estimate - d}) {
            if (isValidVersion(v)) {
                (void)queue.pushBack(v);
            }
        }
    }

    std::uint64_t tried = 0;
    Status best = ErrorCode::NotFound;
    SymbolGeometry local{};
    for (std::size_t qi = 0; qi < queue.size(); ++qi) {
        const std::int32_t version = queue[qi];
        if ((tried & (std::uint64_t{1} << static_cast<unsigned>(version))) != 0U) {
            continue;
        }
        tried |= std::uint64_t{1} << static_cast<unsigned>(version);
        const Status s = attempt(pre, candidate, version, motion, shutter, frame.metadata().timestampNs, frame.size(),
                                 modules[0], confidence, arena, out, local);
        if (s) {
            local.deblurred = pre.deblurred;
            local.blur = pre.blur;
            if (geometry != nullptr) {
                *geometry = local;
            }
            return s;
        }
        if (s.code() == ErrorCode::OutOfMemory) {
            return s;
        }
        if (rank(s.code()) >= rank(best.code())) {
            best = s;
        }
        // Version information was read but the matrix was sampled at another
        // dimension: try the decoded version next (inserted before the rest).
        if (s.code() == ErrorCode::VersionInfoUnreadable && isValidVersion(out.version) &&
            (tried & (std::uint64_t{1} << static_cast<unsigned>(out.version))) == 0U) {
            if (queue.full()) {
                queue.popBack();
            }
            (void)queue.pushBack(out.version);
            for (std::size_t i = queue.size() - 1; i > qi + 1; --i) {
                std::swap(queue[i], queue[i - 1]);
            }
        }
    }
    return best;
}

Status QrSymbolReader::attempt(const PreprocessedFrame& region, const QrCandidate& candidate, std::int32_t version,
                               const MotionEstimate& motion, const ShutterModel& shutter, TimestampNs t0,
                               Size2i frameSize, ModuleMatrix& modules, std::span<std::uint8_t> confidence,
                               ArenaAllocator& arena, QrDecodeResult& out, SymbolGeometry& geometry) noexcept {
    const std::int32_t dim = dimensionForVersion(version);
    const Point2f origin = toPoint({region.roi.x, region.roi.y});

    GeometryObservation obs{};
    obs.candidate = candidate;
    obs.version = version;
    obs.frameT0 = t0;
    obs.frameSize = frameSize;

    // Outer corners from the finder edges (captures perspective without an
    // alignment pattern).
    QrCandidate localCandidate = candidate;
    shiftCandidate(localCandidate, Point2f{} - origin);
    const Result<Quad> corners = edges_.locate(region.gray, localCandidate, version);
    if (corners) {
        for (std::size_t i = 0; i < 4; ++i) {
            obs.corners.corners[i] = corners->corners[i] + origin;
        }
        obs.cornersFound = true;
    }

    if (version >= 2) {
        // Bottom-right alignment centre (module dim - 6.5): projective
        // prediction through the measured corner, else affine.
        const auto fd = static_cast<float>(dim);
        const Point2f tl = candidate.topLeft.center;
        const auto k = (fd - 10.0F) / (fd - 7.0F);
        Point2f predicted = tl + (candidate.topRight.center - tl) * k + (candidate.bottomLeft.center - tl) * k;
        if (obs.cornersFound) {
            const Point2f src[4] = {{3.5F, 3.5F}, {fd - 3.5F, 3.5F}, {3.5F, fd - 3.5F}, {fd, fd}};
            const Point2f dst[4] = {candidate.topLeft.center, candidate.topRight.center,
                                    candidate.bottomLeft.center, obs.corners.corners[2]};
            if (const Result<Homography> h = Homography::fromCorrespondences(src, dst); h) {
                predicted = h->map({fd - 6.5F, fd - 6.5F});
            }
        }
        Result<AlignmentPattern> ap = alignment_.locate(region.binary, region.gray, predicted - origin,
                                                        candidate.moduleSize, params_.alignmentSearchModules);
        if (!ap) {
            ap = alignment_.locate(region.binary, region.gray, predicted - origin, candidate.moduleSize,
                                   params_.alignmentWideSearchModules);
        }
        if (ap) {
            obs.alignment = *ap;
            obs.alignment.center = obs.alignment.center + origin;
            obs.alignment.found = true;
        }
    }

    // Anchor models, strongest first: alignment pattern, measured corner,
    // parallelogram completion. A later model is tried when an earlier one
    // fails to decode (a spurious alignment hit, or a corner disturbed by
    // dirt on a finder edge).
    Status last = ErrorCode::NotFound;
    for (int pass = 0; pass < 3; ++pass) {
        if (pass == 1) {
            if (!obs.alignment.found) {
                continue;
            }
            obs.alignment = AlignmentPattern{};
        } else if (pass == 2) {
            if (!obs.cornersFound) {
                continue;
            }
            obs.cornersFound = false;
        }
        SamplingGrid grid{};
        if (const Status s = compensator_.buildGrid(obs, motion, shutter, grid); !s) {
            last = s;
            continue;
        }
        grid.translate(Point2f{} - origin);

        std::int32_t refined = 0;
        if (params_.refineGrid && version >= 7) {
            GeometryObservation localObs = obs;
            shiftCandidate(localObs.candidate, Point2f{} - origin);
            localObs.alignment.center = localObs.alignment.center - origin;
            const Result<std::int32_t> r = refiner_.refine(region.binary, region.gray, localObs, grid);
            refined = r ? *r : 0;
        }

        if (const Status s = sampler_.sample(region.gray, grid, modules, confidence); !s) {
            last = s;
            continue;
        }
        Status s;
        {
            const ScopedArenaRewind scratch(arena);
            s = decoder_.decode(modules, confidence, arena, out);
        }
        if (!s) {
            last = s;
            if (s.code() == ErrorCode::VersionInfoUnreadable || s.code() == ErrorCode::OutOfMemory) {
                return s; // A different dimension is needed; the anchor model is not the issue.
            }
            continue;
        }

        grid.translate(origin);
        geometry.observation = obs;
        geometry.grid = grid;
        const auto d = static_cast<float>(dim);
        geometry.corners.corners[0] = grid.map(0.0F, 0.0F);
        geometry.corners.corners[1] = grid.map(d, 0.0F);
        geometry.corners.corners[2] = grid.map(d, d);
        geometry.corners.corners[3] = grid.map(0.0F, d);
        geometry.center = grid.map(0.5F * d, 0.5F * d);
        geometry.moduleSizePx =
            0.25F * (distance(geometry.corners.corners[0], geometry.corners.corners[1]) +
                     distance(geometry.corners.corners[1], geometry.corners.corners[2]) +
                     distance(geometry.corners.corners[2], geometry.corners.corners[3]) +
                     distance(geometry.corners.corners[3], geometry.corners.corners[0])) /
            d;
        geometry.alignmentPatternsUsed = refined;
        return Status::ok();
    }
    return last;
}

} // namespace pmvision
