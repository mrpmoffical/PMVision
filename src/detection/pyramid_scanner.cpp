// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/detection/pyramid_scanner.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace pmvision {

namespace {

constexpr std::int32_t kMaxLevels = 6;

/// 2x2 box down-sampling (rounded mean).
void downsample2(GrayView src, MutableGrayView dst) noexcept {
    for (std::int32_t y = 0; y < dst.height(); ++y) {
        const std::uint8_t* a = src.row(2 * y).data();
        const std::uint8_t* b = src.row(2 * y + 1).data();
        std::uint8_t* d = dst.row(y).data();
        for (std::int32_t x = 0; x < dst.width(); ++x) {
            const std::uint32_t s = static_cast<std::uint32_t>(a[2 * x]) + a[2 * x + 1] + b[2 * x] + b[2 * x + 1];
            d[x] = static_cast<std::uint8_t>((s + 2U) >> 2U);
        }
    }
}

/// Zero-copy Gray8 FrameView over an image view.
[[nodiscard]] Result<FrameView> wrapGray(GrayView g, const FrameMetadata& meta) noexcept {
    const std::size_t bytes = static_cast<std::size_t>(g.stride()) * static_cast<std::size_t>(g.height() - 1) +
                              static_cast<std::size_t>(g.width());
    const std::array<PlaneView, 1> plane{PlaneView{std::span<const std::uint8_t>{g.data(), bytes}, g.stride()}};
    return FrameView::fromPlanes(plane, PixelFormat::Gray8, g.width(), g.height(), meta);
}

[[nodiscard]] Point2f scalePoint(Point2f p, float s, Point2f offset) noexcept {
    // Pixel-centre convention: x_full = (x_level + 0.5) * s - 0.5.
    return {(p.x + 0.5F) * s - 0.5F + offset.x, (p.y + 0.5F) * s - 0.5F + offset.y};
}

void scaleFinder(FinderPattern& f, float s, Point2f offset) noexcept {
    f.center = scalePoint(f.center, s, offset);
    f.moduleSize *= s;
    f.moduleSizeX *= s;
    f.moduleSizeY *= s;
}

void scaleCandidate(QrCandidate& c, float s, Point2f offset, std::int32_t level) noexcept {
    scaleFinder(c.topLeft, s, offset);
    scaleFinder(c.topRight, s, offset);
    scaleFinder(c.bottomLeft, s, offset);
    c.moduleSize *= s;
    c.pyramidLevel = level;
    const Point2f lo = scalePoint({static_cast<float>(c.boundingBox.x), static_cast<float>(c.boundingBox.y)}, s, offset);
    const Point2f hi = scalePoint({static_cast<float>(c.boundingBox.right()), static_cast<float>(c.boundingBox.bottom())},
                                  s, offset);
    const auto x0 = static_cast<std::int32_t>(std::floor(lo.x));
    const auto y0 = static_cast<std::int32_t>(std::floor(lo.y));
    c.boundingBox = Rect{x0, y0, static_cast<std::int32_t>(std::ceil(hi.x)) - x0,
                         static_cast<std::int32_t>(std::ceil(hi.y)) - y0};
}

[[nodiscard]] bool sameSymbol(const QrCandidate& a, const QrCandidate& b) noexcept {
    const float tol = 2.0F * std::max(a.moduleSize, b.moduleSize);
    return distance(a.topLeft.center, b.topLeft.center) < tol && distance(a.topRight.center, b.topRight.center) < tol &&
           distance(a.bottomLeft.center, b.bottomLeft.center) < tol;
}

/// Appends unless an equivalent candidate exists (keeps the higher score).
bool appendUnique(std::span<QrCandidate> out, std::size_t& count, const QrCandidate& c) noexcept {
    for (std::size_t i = 0; i < count; ++i) {
        if (sameSymbol(out[i], c)) {
            if (c.score > out[i].score) {
                out[i] = c;
            }
            return true;
        }
    }
    if (count == out.size()) {
        return false;
    }
    out[count++] = c;
    return true;
}

} // namespace

MultiScaleScanner::MultiScaleScanner(ILumaExtractor& luma, IPreprocessor& preprocessor, IFinderDetector& finder,
                                     IFinderGrouper& grouper, const ScannerOptions& options) noexcept
    : luma_(luma), preprocessor_(preprocessor), finder_(finder), grouper_(grouper), options_(options) {}

MultiScaleScanner::~MultiScaleScanner() = default;

Result<std::size_t> MultiScaleScanner::scanRegion(const FrameView& frame, const Rect& region, Point2f motionHint,
                                                  std::span<QrCandidate> out, ArenaAllocator& arena) noexcept {
    const ScopedArenaRewind rewind(arena);
    PreprocessedFrame pf;
    if (const Status s = preprocessor_.process(frame, region, motionHint, arena, pf); !s) {
        return s;
    }
    std::array<FinderPattern, kMaxFinderPatterns> finders{};
    const Result<std::size_t> nf = finder_.detect(pf.binary, pf.gray, pf.gray.bounds(), pf.blur, finders, arena);
    if (!nf) {
        return nf.status();
    }
    const Result<std::size_t> nc =
        grouper_.group(std::span<const FinderPattern>{finders.data(), *nf}, out);
    if (!nc) {
        return nc.status();
    }
    const Point2f offset{static_cast<float>(pf.roi.x), static_cast<float>(pf.roi.y)};
    for (std::size_t i = 0; i < *nc; ++i) {
        scaleCandidate(out[i], 1.0F, offset, 0);
    }
    return *nc;
}

Result<std::size_t> MultiScaleScanner::scan(const FrameView& frame, const ScanRequest& request, Point2f motionHint,
                                            std::span<QrCandidate> out, ArenaAllocator& arena) noexcept {
    if (frame.empty() || out.empty()) {
        return ErrorCode::InvalidArgument;
    }
    std::size_t count = 0;
    std::array<QrCandidate, kMaxCandidates> local{};

    // 1. Predicted regions at full resolution.
    for (const Rect& region : request.regions) {
        const Result<std::size_t> n = scanRegion(frame, region, motionHint, local, arena);
        if (!n) {
            if (n.error() == ErrorCode::OutOfMemory) {
                return n.status();
            }
            continue;
        }
        for (std::size_t i = 0; i < *n; ++i) {
            local[i].pyramidLevel = 0;
            (void)appendUnique(out, count, local[i]);
        }
    }
    if (count > 0 || (!request.regions.empty() && !request.fullFrameFallback)) {
        return count;
    }

    // 2. Full-frame pyramid, coarse to fine.
    const ScopedArenaRewind rewind(arena);
    GrayView level0{};
    if (const Status s = luma_.extract(frame, frame.bounds(), arena, level0); !s) {
        return s;
    }
    std::array<GrayView, kMaxLevels> levels{};
    levels[0] = level0;
    std::int32_t levelCount = 1;
    const std::int32_t maxLevels = std::clamp(request.maxPyramidLevels, 1, kMaxLevels);
    while (levelCount < maxLevels) {
        const GrayView prev = levels[static_cast<std::size_t>(levelCount - 1)];
        const std::int32_t w = prev.width() / 2;
        const std::int32_t h = prev.height() / 2;
        if (std::min(w, h) < options_.minLevelSize) {
            break;
        }
        const MutableGrayView next = arena.allocateImage<std::uint8_t>(w, h);
        if (next.empty()) {
            return ErrorCode::OutOfMemory;
        }
        downsample2(prev, next);
        levels[static_cast<std::size_t>(levelCount++)] = next;
    }

    // A coarse candidate counts as confirmed once it is re-detected at a
    // finer level (or found at level 0). Unconfirmed coarse candidates (e.g.
    // a triplet that pairs real finders with a finder-like data structure)
    // are kept with a reduced score but do not end the search.
    constexpr float kUnconfirmedScoreFactor = 0.25F;
    std::size_t confirmed = 0;
    for (std::int32_t level = levelCount - 1; level >= 0; --level) {
        const GrayView g = levels[static_cast<std::size_t>(level)];
        Result<FrameView> lf = level == 0 && frame.hasZeroCopyLuma() ? Result<FrameView>{frame} : wrapGray(g, frame.metadata());
        if (!lf) {
            return lf.status();
        }
        const Result<std::size_t> n = scanRegion(*lf, Rect{}, motionHint, local, arena);
        if (!n) {
            if (n.error() == ErrorCode::OutOfMemory) {
                return n.status();
            }
            continue;
        }
        const auto s = static_cast<float>(1 << level);
        for (std::size_t i = 0; i < *n; ++i) {
            QrCandidate c = local[i];
            scaleCandidate(c, s, {0.0F, 0.0F}, level);
            bool isConfirmed = level == 0 || !options_.refineAtFullResolution;
            if (level > 0 && options_.refineAtFullResolution) {
                // Re-detect inside the candidate's box at the finest level that
                // still resolves it (level 0 first; heavy motion blur may only
                // be resolvable at an intermediate level).
                for (std::int32_t fine = 0; fine < level; ++fine) {
                    const auto fs = static_cast<float>(1 << fine);
                    const GrayView fg = levels[static_cast<std::size_t>(fine)];
                    Result<FrameView> ff = fine == 0 && frame.hasZeroCopyLuma() ? Result<FrameView>{frame}
                                                                                : wrapGray(fg, frame.metadata());
                    if (!ff) {
                        continue;
                    }
                    const auto margin = static_cast<std::int32_t>(std::ceil(4.0F * c.moduleSize));
                    const Rect boxFull = c.boundingBox.inflated(margin, frame.bounds());
                    const Rect box = Rect{boxFull.x >> fine, boxFull.y >> fine, (boxFull.width >> fine) + 1,
                                          (boxFull.height >> fine) + 1}
                                         .intersect(ff->bounds());
                    std::array<QrCandidate, 4> refined{};
                    const Result<std::size_t> r = scanRegion(*ff, box, motionHint, refined, arena);
                    bool matched = false;
                    if (r) {
                        for (std::size_t k = 0; k < *r; ++k) {
                            QrCandidate rc = refined[k];
                            scaleCandidate(rc, fs, {0.0F, 0.0F}, level);
                            if (sameSymbol(rc, c)) {
                                c = rc;
                                matched = true;
                                break;
                            }
                        }
                    }
                    if (matched) {
                        isConfirmed = true;
                        break;
                    }
                }
            }
            if (!isConfirmed) {
                c.score *= kUnconfirmedScoreFactor;
            }
            if (appendUnique(out, count, c) && isConfirmed) {
                ++confirmed;
            }
        }
        if (confirmed > 0 && !options_.exhaustive) {
            break;
        }
    }
    // Best first.
    std::sort(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(count),
              [](const QrCandidate& a, const QrCandidate& b) { return a.score > b.score; });
    return count;
}

} // namespace pmvision
