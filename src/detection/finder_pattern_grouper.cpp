// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>

#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/detection/finder_pattern_detector.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kMaxConsidered = 48;

struct Triple {
    std::uint8_t tl = 0;
    std::uint8_t tr = 0;
    std::uint8_t bl = 0;
    float score = 0.0F;
    float module = 0.0F;
    std::int32_t version = 0;
};

/// True when `p` lies inside the symbol spanned by the finder centres
/// (affine model, module coordinates relative to the top-left centre).
/// QR symbols never overlap (and keep a 4-module quiet zone), so a finder of
/// a genuine second symbol is always at least 7.5 modules outside this area.
[[nodiscard]] bool insideSymbol(Point2f p, Point2f tl, Point2f tr, Point2f bl, std::int32_t dimension) noexcept {
    const float span = static_cast<float>(dimension - 7);
    const Point2f u = (tr - tl) * (1.0F / span);
    const Point2f v = (bl - tl) * (1.0F / span);
    const float det = u.x * v.y - u.y * v.x;
    if (std::abs(det) < 1e-6F) {
        return false;
    }
    const Point2f d = p - tl;
    const float a = (d.x * v.y - d.y * v.x) / det;
    const float b = (u.x * d.y - u.y * d.x) / det;
    const float lo = -3.5F;
    const float hi = static_cast<float>(dimension) - 3.5F;
    return a > lo && a < hi && b > lo && b < hi;
}

/// Mutual containment test between two candidate triplets.
[[nodiscard]] bool overlaps(const QrCandidate& c, Point2f tl, Point2f tr, Point2f bl, std::int32_t dimension) noexcept {
    const std::int32_t cDim = dimensionForVersion(c.estimatedVersion);
    for (const Point2f p : {tl, tr, bl}) {
        if (insideSymbol(p, c.topLeft.center, c.topRight.center, c.bottomLeft.center, cDim)) {
            return true;
        }
    }
    for (const Point2f p : {c.topLeft.center, c.topRight.center, c.bottomLeft.center}) {
        if (insideSymbol(p, tl, tr, bl, dimension)) {
            return true;
        }
    }
    return false;
}

/// Bounding box of the symbol (plus a one-module margin) from an affine
/// model through the three finder centres (centres sit at module 3.5).
[[nodiscard]] Rect symbolBounds(Point2f tl, Point2f tr, Point2f bl, std::int32_t dimension) noexcept {
    const float span = static_cast<float>(dimension - 7);
    const Point2f u = (tr - tl) * (1.0F / span);
    const Point2f v = (bl - tl) * (1.0F / span);
    const float lo = -3.5F - 1.0F;
    const float hi = static_cast<float>(dimension) - 3.5F + 1.0F;
    const std::array<std::array<float, 2>, 4> corners{{{lo, lo}, {hi, lo}, {lo, hi}, {hi, hi}}};
    float minX = 1e30F;
    float minY = 1e30F;
    float maxX = -1e30F;
    float maxY = -1e30F;
    for (const auto& c : corners) {
        const Point2f p = tl + u * c[0] + v * c[1];
        minX = std::min(minX, p.x);
        minY = std::min(minY, p.y);
        maxX = std::max(maxX, p.x);
        maxY = std::max(maxY, p.y);
    }
    const auto x0 = static_cast<std::int32_t>(std::floor(minX));
    const auto y0 = static_cast<std::int32_t>(std::floor(minY));
    const auto x1 = static_cast<std::int32_t>(std::ceil(maxX));
    const auto y1 = static_cast<std::int32_t>(std::ceil(maxY));
    return Rect{x0, y0, x1 - x0 + 1, y1 - y0 + 1};
}

} // namespace

FinderPatternGrouper::FinderPatternGrouper(const FinderGrouperParams& params) noexcept : params_(params) {}
FinderPatternGrouper::~FinderPatternGrouper() = default;

Result<std::size_t> FinderPatternGrouper::group(std::span<const FinderPattern> patterns,
                                                std::span<QrCandidate> out) noexcept {
    if (out.empty() || patterns.size() < 3) {
        return std::size_t{0};
    }
    // Indices of the best patterns (input is expected best-first, but do not rely on it).
    const std::size_t n = std::min({patterns.size(), params_.maxPatternsConsidered, kMaxConsidered});
    const std::size_t pool = std::min(patterns.size(), kMaxConsidered);
    std::array<std::uint8_t, kMaxConsidered> order{};
    for (std::size_t i = 0; i < pool; ++i) {
        order[i] = static_cast<std::uint8_t>(i);
    }
    auto rank = [&](std::uint8_t a, std::uint8_t b) noexcept {
        const FinderPattern& pa = patterns[a];
        const FinderPattern& pb = patterns[b];
        return pa.score * static_cast<float>(std::min<std::uint16_t>(pa.hits, 16)) >
               pb.score * static_cast<float>(std::min<std::uint16_t>(pb.hits, 16));
    };
    std::sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(pool), rank);

    StaticVector<Triple, 64> triples;
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1; j < n; ++j) {
            for (std::size_t k = j + 1; k < n; ++k) {
                std::array<std::uint8_t, 3> idx{order[i], order[j], order[k]};
                const Point2f a = patterns[idx[0]].center;
                const Point2f b = patterns[idx[1]].center;
                const Point2f c = patterns[idx[2]].center;
                // The corner (top-left) is opposite the longest side.
                const float ab = (a - b).squaredNorm();
                const float bc = (b - c).squaredNorm();
                const float ca = (c - a).squaredNorm();
                std::uint8_t tl = idx[2];
                std::uint8_t p1 = idx[0];
                std::uint8_t p2 = idx[1];
                if (bc >= ab && bc >= ca) {
                    tl = idx[0];
                    p1 = idx[1];
                    p2 = idx[2];
                } else if (ca >= ab && ca >= bc) {
                    tl = idx[1];
                    p1 = idx[2];
                    p2 = idx[0];
                }
                const Point2f o = patterns[tl].center;
                Point2f u = patterns[p1].center - o;
                Point2f v = patterns[p2].center - o;
                std::uint8_t tr = p1;
                std::uint8_t bl = p2;
                if (u.cross(v) < 0.0F) {
                    std::swap(u, v);
                    std::swap(tr, bl);
                }
                const float lu = u.norm();
                const float lv = v.norm();
                if (lu <= 0.0F || lv <= 0.0F) {
                    continue;
                }
                const float cosine = u.dot(v) / (lu * lv);
                if (std::abs(cosine) > params_.maxCosine) {
                    continue;
                }
                const float legRatio = lu > lv ? lu / lv : lv / lu;
                if (legRatio > params_.maxLegRatio) {
                    continue;
                }
                const float m0 = patterns[tl].moduleSize;
                const float m1 = patterns[tr].moduleSize;
                const float m2 = patterns[bl].moduleSize;
                const float mMax = std::max({m0, m1, m2});
                const float mMin = std::min({m0, m1, m2});
                if (mMin <= 0.0F || mMax / mMin > params_.maxModuleRatio) {
                    continue;
                }
                // Axis-aligned chords through a square rotated by θ are
                // longer by 1 / max(|cos θ|, |sin θ|): undo that.
                const float theta = std::atan2(u.y, u.x);
                const float rotFix = std::max(std::abs(std::cos(theta)), std::abs(std::sin(theta)));
                const float module = (m0 + m1 + m2) / 3.0F * rotFix;
                const float modulesApart = 0.5F * (lu + lv) / module;
                if (modulesApart < 12.0F) {
                    continue; // finders of one symbol are >= 14 modules apart
                }
                const float dimension = modulesApart + 7.0F;
                const float versionRaw = (dimension - 17.0F) / 4.0F;
                // The module-size estimate is good to ~2 %, so the spacing-derived
                // version is uncertain by ~0.005 * modulesApart (about +-1 at
                // version 40): clamp near the ends of the range and scale the
                // fit tolerance accordingly.
                const float versionTolerance = std::max(0.5F, 0.015F * modulesApart);
                if (versionRaw < static_cast<float>(kMinVersion) - versionTolerance ||
                    versionRaw > static_cast<float>(kMaxVersion) + versionTolerance) {
                    continue;
                }
                const std::int32_t version =
                    std::clamp(static_cast<std::int32_t>(std::lround(versionRaw)), kMinVersion, kMaxVersion);
                const float versionFit =
                    1.0F - std::min(1.0F, std::abs(versionRaw - static_cast<float>(version)) / versionTolerance);
                const float patternScore = std::cbrt(std::max(1e-3F, patterns[tl].score) *
                                                     std::max(1e-3F, patterns[tr].score) *
                                                     std::max(1e-3F, patterns[bl].score));
                const float score = patternScore * (1.0F - std::abs(cosine)) * (2.0F - legRatio) *
                                    (2.0F - mMax / mMin) * (0.5F + 0.5F * versionFit);

                Triple t{tl, tr, bl, score, module, version};
                if (!triples.pushBack(t)) {
                    // Keep the best 64: replace the weakest if this one is better.
                    auto weakest = std::min_element(triples.begin(), triples.end(),
                                                    [](const Triple& x, const Triple& y) { return x.score < y.score; });
                    if (weakest->score < t.score) {
                        *weakest = t;
                    }
                }
            }
        }
    }
    std::sort(triples.begin(), triples.end(), [](const Triple& x, const Triple& y) { return x.score > y.score; });

    std::array<bool, 256> used{};
    std::size_t count = 0;
    for (const Triple& t : triples) {
        if (count == out.size()) {
            break;
        }
        if (used[t.tl] || used[t.tr] || used[t.bl]) {
            continue;
        }
        // Reject triplets that overlap a stronger, already accepted symbol
        // (typically finder-like structures inside its data region).
        const std::int32_t dim = dimensionForVersion(t.version);
        bool conflict = false;
        for (std::size_t i = 0; i < count && !conflict; ++i) {
            conflict = overlaps(out[i], patterns[t.tl].center, patterns[t.tr].center, patterns[t.bl].center, dim);
        }
        if (conflict) {
            continue;
        }
        used[t.tl] = used[t.tr] = used[t.bl] = true;
        QrCandidate& c = out[count++];
        c = QrCandidate{};
        c.topLeft = patterns[t.tl];
        c.topRight = patterns[t.tr];
        c.bottomLeft = patterns[t.bl];
        c.moduleSize = t.module;
        c.estimatedVersion = t.version;
        c.score = t.score;
        c.pyramidLevel = 0;
        c.boundingBox = symbolBounds(c.topLeft.center, c.topRight.center, c.bottomLeft.center,
                                     dimensionForVersion(t.version));
    }
    return count;
}

} // namespace pmvision
