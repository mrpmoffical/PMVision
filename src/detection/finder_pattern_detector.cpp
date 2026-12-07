// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/detection/finder_pattern_detector.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "pattern_math.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kWorkCapacity = 2 * kMaxFinderPatterns;
constexpr float kMaxTolerance = 0.9F;

struct Hit {
    float cx = 0.0F;
    float cy = 0.0F;
    float msx = 0.0F;
    float msy = 0.0F;
    float error = 0.0F;
    std::uint16_t hits = 0;
};

[[nodiscard]] float blurTolerance(const FinderDetectorParams& p, const BlurEstimate& blur, float projection,
                                  float module) noexcept {
    float tol = p.ratioTolerance;
    if (p.adaptiveBlurTolerance && blur.lengthPx > 0.0F && module > 0.0F) {
        tol += 0.5F * blur.lengthPx * std::abs(projection) / module;
    }
    return std::min(tol, kMaxTolerance);
}

/// Full validation of a horizontal hit centred near (cx, row).
[[nodiscard]] bool confirm(BinaryView binary, float cxIn, std::int32_t row, float hModule,
                           const FinderDetectorParams& p, const BlurEstimate& blur, Hit& hit) noexcept {
    const float cosA = std::cos(blur.angleRad);
    const float sinA = std::sin(blur.angleRad);
    const auto maxRun = static_cast<std::int32_t>(std::ceil(hModule * 7.0F)) + 4;

    // Vertical cross-check.
    const auto cx = static_cast<std::int32_t>(std::lround(cxIn));
    const detail::CrossCheck5 v = detail::crossCheck5(binary, cx, row, 0, 1, maxRun);
    if (!v.ok) {
        return false;
    }
    float vModule = 0.0F;
    float vError = 0.0F;
    if (!detail::finderRatioOk(v.runs, blurTolerance(p, blur, sinA, hModule), vModule, vError)) {
        return false;
    }
    if (vModule > 2.0F * hModule || hModule > 2.0F * vModule) {
        return false;
    }
    const float cyF = static_cast<float>(row) + v.centerOffset;
    const auto cy = static_cast<std::int32_t>(std::lround(cyF));

    // Horizontal re-check through the vertical centre.
    const detail::CrossCheck5 h = detail::crossCheck5(binary, cx, cy, 1, 0, maxRun);
    if (!h.ok) {
        return false;
    }
    float hModule2 = 0.0F;
    float hError = 0.0F;
    if (!detail::finderRatioOk(h.runs, blurTolerance(p, blur, cosA, hModule), hModule2, hError)) {
        return false;
    }
    const float cxF = static_cast<float>(cx) + h.centerOffset;

    // Diagonal check (looser): rejects text strokes and periodic textures.
    const auto dcx = static_cast<std::int32_t>(std::lround(cxF));
    const detail::CrossCheck5 d = detail::crossCheck5(binary, dcx, cy, 1, 1, maxRun);
    if (!d.ok) {
        return false;
    }
    float dModule = 0.0F;
    float dError = 0.0F;
    const float diagTol = std::min(kMaxTolerance, 1.5F * blurTolerance(p, blur, 0.7071F, hModule));
    if (!detail::finderRatioOk(d.runs, diagTol, dModule, dError)) {
        return false;
    }

    hit.cx = cxF;
    hit.cy = cyF;
    hit.msx = hModule2;
    hit.msy = vModule;
    hit.error = (hError + vError + dError) / 3.0F;
    hit.hits = 1;
    return true;
}

/// First index in [x, end) whose byte differs from `value`, or `end`.
/// Eight bytes per step: XOR against the replicated value, then the lowest
/// differing byte from the trailing (little-endian) or leading (big-endian)
/// zero count. Most rows of a scene are long uniform runs, so this replaces
/// one compare-and-branch per pixel with one per eight.
[[nodiscard]] std::int32_t nextChange(const std::uint8_t* row, std::int32_t x, std::int32_t end,
                                      std::uint8_t value) noexcept {
    const std::uint64_t pattern = std::uint64_t{0x0101010101010101U} * value;
    for (; x + 8 <= end; x += 8) {
        std::uint64_t word = 0;
        std::memcpy(&word, row + x, sizeof(word));
        const std::uint64_t diff = word ^ pattern;
        if (diff != 0U) {
            if constexpr (std::endian::native == std::endian::little) {
                return x + std::countr_zero(diff) / 8;
            } else {
                return x + std::countl_zero(diff) / 8;
            }
        }
    }
    while (x < end && row[x] == value) {
        ++x;
    }
    return x;
}

void mergeHit(StaticVector<Hit, kWorkCapacity>& hits, const Hit& h) noexcept {
    const float m = 0.5F * (h.msx + h.msy);
    for (Hit& e : hits) {
        const float em = 0.5F * (e.msx + e.msy);
        const float dist = std::hypot(e.cx - h.cx, e.cy - h.cy);
        const float ratio = em > m ? em / m : m / em;
        if (dist <= 1.5F * std::max(em, m) && ratio < 1.6F) {
            const float n = static_cast<float>(e.hits);
            const float inv = 1.0F / (n + 1.0F);
            e.cx = (e.cx * n + h.cx) * inv;
            e.cy = (e.cy * n + h.cy) * inv;
            e.msx = (e.msx * n + h.msx) * inv;
            e.msy = (e.msy * n + h.msy) * inv;
            e.error = (e.error * n + h.error) * inv;
            if (e.hits < 0xFFFFU) {
                ++e.hits;
            }
            return;
        }
    }
    (void)hits.pushBack(h);
}

/// Sub-pixel refinement along both axes using gray-level ring crossings.
void refine(GrayView gray, Hit& h) noexcept {
    const auto cx = static_cast<std::int32_t>(std::lround(h.cx));
    const auto cy = static_cast<std::int32_t>(std::lround(h.cy));
    const float m = 0.5F * (h.msx + h.msy);
    const auto ring = static_cast<std::int32_t>(std::lround(2.0F * m));
    const float dark = detail::mean3x3(gray, cx, cy);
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
    if (n == 0) {
        return;
    }
    light /= static_cast<float>(n);
    if (light - dark < 10.0F) {
        return;
    }
    const float threshold = 0.5F * (dark + light);
    const auto maxSteps = static_cast<std::int32_t>(std::ceil(5.0F * m)) + 3;
    constexpr std::array<float, 3> widths{3.0F, 5.0F, 7.0F};

    // Per axis: centre from the consistent ring boundaries; module
    // size only when all three boundaries are visible on both sides. Under
    // heavy blur the outer ring may vanish next to dark data modules; the
    // 3-module core boundary alone still gives the centre.
    auto refineAxis = [&](std::int32_t dx, std::int32_t dy, float& centre, float& module) noexcept {
        std::array<float, 3> neg{};
        std::array<float, 3> pos{};
        const std::int32_t found = detail::ringCrossingCount<3>(gray, cx, cy, dx, dy, threshold, 3, maxSteps, neg, pos);
        if (found < 1) {
            return;
        }
        // The core boundary always counts; an outer boundary joins only if
        // its midpoint agrees with the core's (blur next to dark data
        // modules shifts outer boundaries asymmetrically).
        const float coreMid = 0.5F * (pos[0] - neg[0]);
        float off = coreMid;
        std::int32_t used = 1;
        for (std::int32_t i = 1; i < found; ++i) {
            const float mid = 0.5F * (pos[static_cast<std::size_t>(i)] - neg[static_cast<std::size_t>(i)]);
            if (std::abs(mid - coreMid) <= 0.3F * module) {
                off += mid;
                ++used;
            }
        }
        off /= static_cast<float>(used);
        const float coreModule = (pos[0] + neg[0]) / widths[0];
        if (coreModule < 0.5F * module || coreModule > 2.0F * module) {
            return; // crossing belongs to something else
        }
        centre = static_cast<float>(dx != 0 ? cx : cy) + off;
        if (found == 3) {
            float mod = 0.0F;
            for (std::size_t i = 0; i < 3; ++i) {
                mod += (pos[i] + neg[i]) / widths[i];
            }
            mod /= 3.0F;
            if (mod > 0.5F * module && mod < 2.0F * module) {
                module = mod;
            }
        }
    };
    refineAxis(1, 0, h.cx, h.msx);
    refineAxis(0, 1, h.cy, h.msy);
}

} // namespace

FinderPatternDetector::FinderPatternDetector(const FinderDetectorParams& params) noexcept : params_(params) {}
FinderPatternDetector::~FinderPatternDetector() = default;

Result<std::size_t> FinderPatternDetector::detect(BinaryView binary, GrayView gray, const Rect& roi,
                                                  const BlurEstimate& blur, std::span<FinderPattern> out,
                                                  ArenaAllocator& /*scratch*/) noexcept {
    if (binary.empty() || gray.width() != binary.width() || gray.height() != binary.height()) {
        return ErrorCode::InvalidArgument;
    }
    if (params_.rowStep < 1 || !(params_.ratioTolerance > 0.0F) || !(params_.minModuleSizePx > 0.0F) ||
        params_.maxModuleSizePx < params_.minModuleSizePx) {
        return ErrorCode::InvalidArgument;
    }
    const Rect region = (roi.empty() ? binary.bounds() : roi).intersect(binary.bounds());
    if (region.empty() || out.empty()) {
        return std::size_t{0};
    }
    const float cosA = std::cos(blur.angleRad);

    StaticVector<Hit, kWorkCapacity> hits;
    for (std::int32_t y = region.y; y < region.bottom(); y += params_.rowStep) {
        const std::uint8_t* row = binary.row(y).data();
        // Ring of the last five closed runs (value, start, length).
        std::array<std::int32_t, 5> len{};
        std::array<std::int32_t, 5> start{};
        std::array<std::uint8_t, 5> val{};
        std::int32_t count = 0;
        std::int32_t runStart = region.x;
        std::uint8_t runVal = row[region.x];

        auto closeRun = [&](std::int32_t endExclusive) noexcept {
            for (std::size_t i = 0; i < 4; ++i) {
                len[i] = len[i + 1];
                start[i] = start[i + 1];
                val[i] = val[i + 1];
            }
            len[4] = endExclusive - runStart;
            start[4] = runStart;
            val[4] = runVal;
            count = std::min(count + 1, 5);
            if (count < 5 || val[4] != 1U || val[0] != 1U) {
                return;
            }
            float module = 0.0F;
            float error = 0.0F;
            const float roughModule =
                static_cast<float>(len[0] + len[1] + len[2] + len[3] + len[4]) / 7.0F;
            if (roughModule < params_.minModuleSizePx || roughModule > params_.maxModuleSizePx) {
                return;
            }
            if (!detail::finderRatioOk(len, blurTolerance(params_, blur, cosA, roughModule), module, error)) {
                return;
            }
            const float cx =
                0.5F * static_cast<float>(start[0] + (start[4] + len[4] - 1));
            Hit h;
            if (confirm(binary, cx, y, module, params_, blur, h)) {
                mergeHit(hits, h);
            }
        };

        const std::int32_t end = region.right();
        for (std::int32_t x = nextChange(row, region.x + 1, end, runVal); x < end;
             x = nextChange(row, x + 1, end, runVal)) {
            closeRun(x);
            runStart = x;
            runVal = row[x];
        }
        closeRun(end);
    }

    for (Hit& h : hits) {
        refine(gray, h);
    }

    // Single-row hits are accepted only for small patterns that span few
    // scanned rows; otherwise at least two rows must agree.
    StaticVector<FinderPattern, kWorkCapacity> accepted;
    for (const Hit& h : hits) {
        const float m = 0.5F * (h.msx + h.msy);
        const std::uint16_t minHits = (3.0F * m >= 2.0F * static_cast<float>(params_.rowStep)) ? 2 : 1;
        if (h.hits < minHits) {
            continue;
        }
        FinderPattern fp;
        fp.center = {h.cx, h.cy};
        fp.moduleSizeX = h.msx;
        fp.moduleSizeY = h.msy;
        fp.moduleSize = m;
        fp.score = std::clamp(1.0F - h.error / std::max(params_.ratioTolerance, 1e-3F), 0.0F, 1.0F);
        fp.hits = h.hits;
        (void)accepted.pushBack(fp);
    }
    std::sort(accepted.begin(), accepted.end(), [](const FinderPattern& a, const FinderPattern& b) noexcept {
        const float sa = a.score * static_cast<float>(std::min<std::uint16_t>(a.hits, 16));
        const float sb = b.score * static_cast<float>(std::min<std::uint16_t>(b.hits, 16));
        return sa > sb;
    });
    const std::size_t n = std::min(accepted.size(), out.size());
    for (std::size_t i = 0; i < n; ++i) {
        out[i] = accepted[i];
    }
    return n;
}

} // namespace pmvision
