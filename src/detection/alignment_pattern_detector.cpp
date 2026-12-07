// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/detection/alignment_pattern_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "pattern_math.hpp"

namespace pmvision {

namespace {

struct AlignHit {
    float cx = 0.0F;
    float cy = 0.0F;
    float error = 0.0F;
    std::int32_t hits = 0;
};

/// Light-dark-light core around a dark centre pixel along (dx, dy); the
/// light runs must be followed by dark (the outer ring). Returns false if
/// the runs do not match one module each within `tol`.
[[nodiscard]] bool coreCheck(BinaryView b, std::int32_t cx, std::int32_t cy, std::int32_t dx, std::int32_t dy,
                             float module, float tol, float& centerOffset, float& error) noexcept {
    if (!detail::inside(b, cx, cy) || b.at(cx, cy) != 1U) {
        return false;
    }
    const auto maxRun = static_cast<std::int32_t>(std::ceil(module * 3.0F)) + 2;
    const std::int32_t db = detail::runFrom(b, cx - dx, cy - dy, -dx, -dy, 1, maxRun);
    const std::int32_t df = detail::runFrom(b, cx + dx, cy + dy, dx, dy, 1, maxRun);
    const std::int32_t lb = detail::runFrom(b, cx - dx * (db + 1), cy - dy * (db + 1), -dx, -dy, 0, maxRun);
    const std::int32_t lf = detail::runFrom(b, cx + dx * (df + 1), cy + dy * (df + 1), dx, dy, 0, maxRun);
    if (lb == 0 || lf == 0) {
        return false;
    }
    // The light ring must be closed by dark.
    const std::int32_t ob = db + 1 + lb;
    const std::int32_t of = df + 1 + lf;
    if (!detail::inside(b, cx - dx * ob, cy - dy * ob) || b.at(cx - dx * ob, cy - dy * ob) != 1U ||
        !detail::inside(b, cx + dx * of, cy + dy * of) || b.at(cx + dx * of, cy + dy * of) != 1U) {
        return false;
    }
    const std::array<float, 3> runs{static_cast<float>(lb), static_cast<float>(db + 1 + df), static_cast<float>(lf)};
    float sum = 0.0F;
    for (const float r : runs) {
        const float dev = std::abs(r - module) / module;
        if (dev > tol) {
            return false;
        }
        sum += dev;
    }
    error = sum / 3.0F;
    centerOffset = 0.5F * static_cast<float>(df - db);
    return true;
}

} // namespace

AlignmentPatternDetector::AlignmentPatternDetector(const AlignmentDetectorParams& params) noexcept : params_(params) {}
AlignmentPatternDetector::~AlignmentPatternDetector() = default;

Result<AlignmentPattern> AlignmentPatternDetector::locate(BinaryView binary, GrayView gray, Point2f predicted,
                                                          float moduleSize, float searchRadiusModules) noexcept {
    if (binary.empty() || gray.width() != binary.width() || gray.height() != binary.height() ||
        !(moduleSize >= 1.0F) || !(searchRadiusModules > 0.0F) || !std::isfinite(predicted.x) ||
        !std::isfinite(predicted.y)) {
        return ErrorCode::InvalidArgument;
    }
    const float radius = std::max(2.0F, searchRadiusModules) * moduleSize;
    const Rect window = Rect{static_cast<std::int32_t>(std::floor(predicted.x - radius)),
                            static_cast<std::int32_t>(std::floor(predicted.y - radius)),
                            static_cast<std::int32_t>(std::ceil(2.0F * radius)) + 1,
                            static_cast<std::int32_t>(std::ceil(2.0F * radius)) + 1}
                           .intersect(binary.bounds());
    if (window.empty()) {
        return ErrorCode::NotFound;
    }
    const float tol = params_.runTolerance;
    StaticVector<AlignHit, 32> hits;
    for (std::int32_t y = window.y; y < window.bottom(); ++y) {
        const std::uint8_t* row = binary.row(y).data();
        std::int32_t x = window.x;
        while (x < window.right()) {
            if (row[x] != 1U) {
                ++x;
                continue;
            }
            // Dark run [x, e).
            std::int32_t e = x;
            while (e < window.right() && row[e] == 1U) {
                ++e;
            }
            const std::int32_t len = e - x;
            if (std::abs(static_cast<float>(len) - moduleSize) <= tol * moduleSize) {
                const auto cx = static_cast<std::int32_t>(std::lround(0.5F * static_cast<float>(x + e - 1)));
                float hOff = 0.0F;
                float hErr = 0.0F;
                float vOff = 0.0F;
                float vErr = 0.0F;
                if (coreCheck(binary, cx, y, 1, 0, moduleSize, tol, hOff, hErr) &&
                    coreCheck(binary, cx, y, 0, 1, moduleSize, tol, vOff, vErr)) {
                    AlignHit h{static_cast<float>(cx) + hOff, static_cast<float>(y) + vOff, 0.5F * (hErr + vErr), 1};
                    bool merged = false;
                    for (AlignHit& m : hits) {
                        if (std::hypot(m.cx - h.cx, m.cy - h.cy) <= 0.75F * moduleSize) {
                            const auto n = static_cast<float>(m.hits);
                            m.cx = (m.cx * n + h.cx) / (n + 1.0F);
                            m.cy = (m.cy * n + h.cy) / (n + 1.0F);
                            m.error = (m.error * n + h.error) / (n + 1.0F);
                            ++m.hits;
                            merged = true;
                            break;
                        }
                    }
                    if (!merged) {
                        (void)hits.pushBack(h);
                    }
                }
            }
            x = e;
        }
    }
    if (hits.empty()) {
        return ErrorCode::NotFound;
    }
    // Most confirmations first, then closeness to the prediction.
    // Index-based selection: always yields a valid hit, even if every score is negative.
    const auto scoreOf = [&](const AlignHit& h) noexcept {
        const float dist = std::hypot(h.cx - predicted.x, h.cy - predicted.y) / radius;
        return static_cast<float>(std::min(h.hits, 8)) * (1.0F - 0.5F * dist) * (1.0F - h.error);
    };
    std::size_t bestIndex = 0;
    float bestScore = scoreOf(hits[0]);
    for (std::size_t i = 1; i < hits.size(); ++i) {
        const float score = scoreOf(hits[i]);
        if (score > bestScore) {
            bestScore = score;
            bestIndex = i;
        }
    }
    const AlignHit bestHit = hits[bestIndex];
    const AlignHit* best = &bestHit;

    AlignmentPattern result;
    result.center = {best->cx, best->cy};
    result.moduleSize = moduleSize;
    result.score = std::clamp(1.0F - best->error / tol, 0.0F, 1.0F);
    result.found = true;

    // Sub-pixel refinement: two ring crossings per side on the gray image.
    const auto cx = static_cast<std::int32_t>(std::lround(best->cx));
    const auto cy = static_cast<std::int32_t>(std::lround(best->cy));
    const float dark = detail::mean3x3(gray, cx, cy);
    const auto ring = static_cast<std::int32_t>(std::lround(moduleSize));
    float light = 0.0F;
    std::int32_t n = 0;
    const std::array<std::array<std::int32_t, 2>, 4> dirs{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
    for (const auto& d : dirs) {
        const std::int32_t x = cx + d[0] * ring;
        const std::int32_t y = cy + d[1] * ring;
        if (detail::inside(gray, x, y)) {
            light += static_cast<float>(gray.at(x, y));
            ++n;
        }
    }
    if (n > 0 && light / static_cast<float>(n) - dark >= 10.0F) {
        const float threshold = 0.5F * (dark + light / static_cast<float>(n));
        const auto maxSteps = static_cast<std::int32_t>(std::ceil(3.0F * moduleSize)) + 3;
        std::array<float, 2> neg{};
        std::array<float, 2> pos{};
        float mod = 0.0F;
        std::int32_t modN = 0;
        if (detail::ringCrossings<2>(gray, cx, cy, 1, 0, threshold, 2, maxSteps, neg, pos)) {
            result.center.x = static_cast<float>(cx) + 0.25F * ((pos[0] - neg[0]) + (pos[1] - neg[1]));
            mod += (pos[0] + neg[0]) + (pos[1] + neg[1]) / 3.0F;
            modN += 2;
        }
        if (detail::ringCrossings<2>(gray, cx, cy, 0, 1, threshold, 2, maxSteps, neg, pos)) {
            result.center.y = static_cast<float>(cy) + 0.25F * ((pos[0] - neg[0]) + (pos[1] - neg[1]));
            mod += (pos[0] + neg[0]) + (pos[1] + neg[1]) / 3.0F;
            modN += 2;
        }
        if (modN > 0) {
            result.moduleSize = mod / static_cast<float>(modN);
        }
    }
    return result;
}

} // namespace pmvision
