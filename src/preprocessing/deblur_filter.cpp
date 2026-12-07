// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/deblur_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "pmvision/core/parallel.hpp"

namespace pmvision {

namespace {

// ---------------------------------------------------------------------------
// Directional box kernel and its Landweber deconvolution in a sheared frame.
//
// The image is processed in "major/minor" coordinates where the major axis is
// the one closest to the blur direction (x, after a transpose when the blur
// is closer to vertical), so the blur line has slope s = d_minor / d_major
// with |s| <= 1.
//
//   1. Shear:   S(j, m) = I(m, j + s*m)    (linear interpolation across rows)
//      Every blur line becomes one row j of S, and K becomes a 1-D box of
//      half-width r = L*|cos(theta_major)|/2 along that row.
//      (8-bit, computed in 64-column strips for cache/TLB locality).
//   2. Per bundle of 8 sheared rows (interleaved, so every step is one 8-wide
//      vector operation and the prefix-sum dependency chain is shared by 8
//      rows): the 1-D box via a prefix sum with fractional end cells (O(1)
//      per sample, independent of L) and, for deblurring, all Landweber
//      iterations on that bundle while it is cache-resident.
//   3. Unshear: out(m, n) = lerp over sheared rows j = n - s*m.
//
// Interpolation is applied once on the way in and once on the way out, not
// once per kernel evaluation. Outside the image the row index is clamped and
// each sheared row is extended with its edge samples (replicated border).
// ---------------------------------------------------------------------------

/// Number of columns processed together by the shear/unshear passes: one
/// strip touches at most kStrip*|s| + 2 image rows, which stay cache- and
/// TLB-resident (row-by-row traversal would touch a new row every 1/|s| px).
constexpr std::int32_t kStrip = 64;

/// Geometry of the sheared frame.
struct ShearPlan {
    std::int32_t width = 0;    ///< Major-axis length (columns).
    std::int32_t height = 0;   ///< Minor-axis length (rows).
    std::int32_t rowFirst = 0; ///< First sheared row index j.
    std::int32_t rowCount = 0; ///< Number of sheared rows.
    std::int32_t pad = 0;      ///< Replicated samples on each side of a row buffer.
    std::int32_t kPlus = 0;    ///< floor(r + 0.5)
    std::int32_t kMinus = 0;   ///< floor(-r + 0.5)
    float fPlus = 0.0F;        ///< (r + 0.5) - kPlus
    float fMinus = 0.0F;       ///< (-r + 0.5) - kMinus
    float invWidth = 0.0F;     ///< 1 / (2r)
};

/// Maximal column range with a constant integer row offset.
struct Run {
    std::int32_t begin = 0;
    std::int32_t end = 0;
    std::int32_t offset = 0;
};

/// Per-column shear tables (major index m) and their constant-offset runs.
/// Inside a run the two source rows are fixed, so loads are contiguous and
/// the loop vectorises; |s| <= 1 gives runs of about 1/|s| columns.
struct ShearTables {
    std::span<std::int32_t> shearOffset;   ///< floor(s*m)
    std::span<float> shearWeight;          ///< frac(s*m)
    std::span<std::int32_t> unshearOffset; ///< floor(-s*m)
    std::span<float> unshearWeight;        ///< frac(-s*m)
    std::span<Run> shearRuns;
    std::span<Run> unshearRuns;
    std::size_t shearRunCount = 0;
    std::size_t unshearRunCount = 0;
};

/// Splits [0, offsets.size()) into runs of equal offset, never crossing a
/// multiple of `strip` (so a strip is an exact range of runs).
[[nodiscard]] std::size_t buildRuns(std::span<const std::int32_t> offsets, std::int32_t strip,
                                    std::span<Run> runs) noexcept {
    std::size_t count = 0;
    const auto n = static_cast<std::int32_t>(offsets.size());
    std::int32_t begin = 0;
    for (std::int32_t m = 1; m <= n; ++m) {
        if (m == n || offsets[static_cast<std::size_t>(m)] != offsets[static_cast<std::size_t>(begin)] ||
            m % strip == 0) {
            runs[count++] = Run{begin, m, offsets[static_cast<std::size_t>(begin)]};
            begin = m;
        }
    }
    return count;
}

/// Rows processed together. Sheared rows are independent, so the serial
/// dependency of the prefix sum (one add per sample) is spread over kLanes
/// interleaved rows and every step becomes one kLanes-wide vector operation.
constexpr std::int32_t kLanes = 8;
constexpr std::size_t kLaneCount = static_cast<std::size_t>(kLanes);

/// Interleaved bundle buffers: element (k, lane) at [k * kLanes + lane],
/// k over the padded row (width + 2*pad; prefix one longer).
struct RowBuffers {
    std::span<float> observed; ///< sheared g
    std::span<float> estimate; ///< sheared u
    std::span<float> work;     ///< K u, then the residual
    std::span<float> blurred;  ///< K applied to the residual
    std::span<float> prefix;
};

/// Upper bound on concurrent bundle workers (one RowBuffers set each).
constexpr std::size_t kMaxBundleWorkers = 64;

struct KernelContext {
    bool transposed = false;
    ShearPlan plan;
    ShearTables tables;
    std::array<RowBuffers, kMaxBundleWorkers> rows{};
    std::size_t workers = 1;  ///< Valid entries of `rows`.
    MutableGrayView sheared; ///< rowCount x width result in the sheared frame.
};

[[nodiscard]] bool validKernel(float length, float angle) noexcept {
    return std::isfinite(length) && std::isfinite(angle) && length >= 0.0F;
}

/// Builds the plan, tables and buffers for a box kernel of `length` px along
/// `angle` on a width x height image. Memory comes from `scratch`.
[[nodiscard]] bool allocateRows(std::size_t padded, ArenaAllocator& scratch, RowBuffers& r) noexcept {
    r.observed = scratch.allocate<float>(padded, kCacheLineSize);
    r.estimate = scratch.allocate<float>(padded, kCacheLineSize);
    r.work = scratch.allocate<float>(padded, kCacheLineSize);
    r.blurred = scratch.allocate<float>(padded, kCacheLineSize);
    r.prefix = scratch.allocate<float>(padded + kLaneCount, kCacheLineSize);
    return r.observed.size() == padded && r.estimate.size() == padded && r.work.size() == padded &&
           r.blurred.size() == padded && r.prefix.size() == padded + kLaneCount;
}

[[nodiscard]] Status makeKernelContext(std::int32_t width, std::int32_t height, float length, float angle,
                                       std::size_t workers, ArenaAllocator& scratch, KernelContext& ctx) noexcept {
    const float cs = std::cos(angle);
    const float sn = std::sin(angle);
    ctx.transposed = std::abs(sn) > std::abs(cs);
    const float major = ctx.transposed ? sn : cs;
    const float minor = ctx.transposed ? cs : sn;
    const float slope = minor / major; // |slope| <= 1
    const float radius = 0.5F * length * std::abs(major);
    const std::int32_t w = ctx.transposed ? height : width;
    const std::int32_t h = ctx.transposed ? width : height;

    ShearPlan& plan = ctx.plan;
    plan.width = w;
    plan.height = h;
    const float shearSpan = slope * static_cast<float>(w - 1);
    const float spanMin = std::min(0.0F, shearSpan);
    const float spanMax = std::max(0.0F, shearSpan);
    plan.rowFirst = static_cast<std::int32_t>(std::floor(-spanMax)) - 1;
    const std::int32_t rowLast = static_cast<std::int32_t>(std::ceil(static_cast<float>(h - 1) - spanMin)) + 2;
    plan.rowCount = rowLast - plan.rowFirst + 1;
    plan.kPlus = static_cast<std::int32_t>(std::floor(radius + 0.5F));
    plan.kMinus = static_cast<std::int32_t>(std::floor(-radius + 0.5F));
    plan.fPlus = radius + 0.5F - static_cast<float>(plan.kPlus);
    plan.fMinus = -radius + 0.5F - static_cast<float>(plan.kMinus);
    plan.pad = plan.kPlus + 2;
    plan.invWidth = 1.0F / (2.0F * radius);

    const auto cols = static_cast<std::size_t>(w);
    const auto padded = static_cast<std::size_t>(w + 2 * plan.pad) * kLaneCount;
    ShearTables& t = ctx.tables;
    t.shearOffset = scratch.allocate<std::int32_t>(cols);
    t.shearWeight = scratch.allocate<float>(cols);
    t.unshearOffset = scratch.allocate<std::int32_t>(cols);
    t.unshearWeight = scratch.allocate<float>(cols);
    t.shearRuns = scratch.allocate<Run>(cols);
    t.unshearRuns = scratch.allocate<Run>(cols);
    const auto bundles = static_cast<std::size_t>((plan.rowCount + kLanes - 1) / kLanes);
    ctx.workers = std::clamp<std::size_t>(std::min(workers, bundles), 1, kMaxBundleWorkers);
    for (std::size_t i = 0; i < ctx.workers; ++i) {
        if (!allocateRows(padded, scratch, ctx.rows[i])) {
            return ErrorCode::OutOfMemory;
        }
    }
    ctx.sheared = scratch.allocateImage<std::uint8_t>(w, plan.rowCount);
    if (t.shearOffset.size() != cols || t.shearWeight.size() != cols || t.unshearOffset.size() != cols ||
        t.unshearWeight.size() != cols || t.shearRuns.size() != cols || t.unshearRuns.size() != cols ||
        ctx.sheared.empty()) {
        return ErrorCode::OutOfMemory;
    }
    for (std::int32_t m = 0; m < w; ++m) {
        const auto i = static_cast<std::size_t>(m);
        const float sm = slope * static_cast<float>(m);
        const float fl = std::floor(sm);
        t.shearOffset[i] = static_cast<std::int32_t>(fl);
        t.shearWeight[i] = sm - fl;
        const float ufl = std::floor(-sm);
        t.unshearOffset[i] = static_cast<std::int32_t>(ufl);
        t.unshearWeight[i] = -sm - ufl;
    }
    t.shearRunCount = buildRuns(t.shearOffset, kStrip, t.shearRuns);
    t.unshearRunCount = buildRuns(t.unshearOffset, kStrip, t.unshearRuns);
    return Status::ok();
}

/// Replicates the first/last interior sample of every lane into the pads.
void replicateEdges(std::span<float> bundle, std::int32_t pad, std::int32_t width) noexcept {
    float* const b = bundle.data();
    const float* const first = b + static_cast<std::ptrdiff_t>(pad) * kLanes;
    const float* const last = b + static_cast<std::ptrdiff_t>(pad + width - 1) * kLanes;
    for (std::int32_t k = 0; k < pad; ++k) {
        float* const lo = b + static_cast<std::ptrdiff_t>(k) * kLanes;
        float* const hi = b + static_cast<std::ptrdiff_t>(pad + width + k) * kLanes;
        for (std::size_t l = 0; l < kLaneCount; ++l) {
            lo[l] = first[l];
            hi[l] = last[l];
        }
    }
}


/// S(j, m) = I(m, j + s*m) for every sheared row, strip by strip and run by run.
void shearImage(GrayView img, const ShearPlan& plan, const ShearTables& t, MutableGrayView sheared,
                std::int32_t rowBegin, std::int32_t rowEnd) noexcept {
    const std::int32_t maxRow = plan.height - 1;
    const float* const weight = t.shearWeight.data();
    std::size_t stripFirst = 0;
    while (stripFirst < t.shearRunCount) {
        const std::int32_t stripEnd = t.shearRuns[stripFirst].begin + kStrip;
        std::size_t stripLast = stripFirst;
        while (stripLast < t.shearRunCount && t.shearRuns[stripLast].end <= stripEnd) {
            ++stripLast;
        }
        for (std::int32_t r = rowBegin; r < rowEnd; ++r) {
            const std::int32_t j = plan.rowFirst + r;
            std::uint8_t* const o = sheared.row(r).data();
            for (std::size_t k = stripFirst; k < stripLast; ++k) {
                const Run& run = t.shearRuns[k];
                const std::uint8_t* const p0 = img.row(std::clamp(j + run.offset, 0, maxRow)).data();
                const std::uint8_t* const p1 = img.row(std::clamp(j + run.offset + 1, 0, maxRow)).data();
                for (std::int32_t m = run.begin; m < run.end; ++m) {
                    const auto a = static_cast<float>(p0[m]);
                    const auto b = static_cast<float>(p1[m]);
                    o[m] = static_cast<std::uint8_t>(a + weight[m] * (b - a) + 0.5F);
                }
            }
        }
        stripFirst = stripLast;
    }
}

/// Sheared rows r0 .. r0+kLanes-1 into an interleaved bundle; lanes past the
/// last row repeat it (their results are discarded).
void loadBundle(GrayView sheared, std::int32_t r0, const ShearPlan& plan, std::span<float> out) noexcept {
    for (std::size_t l = 0; l < kLaneCount; ++l) {
        const std::int32_t r = std::min(r0 + static_cast<std::int32_t>(l), plan.rowCount - 1);
        const std::uint8_t* s = sheared.row(r).data();
        float* o = out.data() + static_cast<std::ptrdiff_t>(plan.pad) * kLanes + static_cast<std::ptrdiff_t>(l);
        for (std::int32_t m = 0; m < plan.width; ++m) {
            o[static_cast<std::ptrdiff_t>(m) * kLanes] = static_cast<float>(s[m]);
        }
    }
    replicateEdges(out, plan.pad, plan.width);
}

/// out(m) = mean of `in` over [m - r, m + r] (cells of width 1 centred on
/// the samples) for every interior m and lane; `in` must have its pads filled.
/// Lane loops work on local arrays so that they vectorise without alias checks.
void boxBundle(std::span<const float> in, std::span<float> out, std::span<float> prefix,
               const ShearPlan& p) noexcept {
    using Lanes = std::array<float, kLaneCount>;
    const std::size_t samples = in.size() / kLaneCount;
    float* const c = prefix.data();
    const float* const v = in.data();
    Lanes acc{};
    std::copy(acc.begin(), acc.end(), c);
    for (std::size_t k = 0; k < samples; ++k) {
        const float* const src = v + k * kLaneCount;
        for (std::size_t l = 0; l < kLaneCount; ++l) {
            acc[l] += src[l];
        }
        std::copy(acc.begin(), acc.end(), c + (k + 1) * kLaneCount);
    }
    float* const o = out.data() + static_cast<std::ptrdiff_t>(p.pad) * kLanes;
    const std::ptrdiff_t offPlus = static_cast<std::ptrdiff_t>(p.kPlus + p.pad) * kLanes;
    const std::ptrdiff_t offMinus = static_cast<std::ptrdiff_t>(p.kMinus + p.pad) * kLanes;
    const float fPlus = p.fPlus;
    const float fMinus = p.fMinus;
    const float inv = p.invWidth;
    for (std::int32_t m = 0; m < p.width; ++m) {
        const std::ptrdiff_t base = static_cast<std::ptrdiff_t>(m) * kLanes;
        Lanes cp{};
        Lanes cm{};
        Lanes vp{};
        Lanes vm{};
        std::copy_n(c + base + offPlus, kLaneCount, cp.begin());
        std::copy_n(c + base + offMinus, kLaneCount, cm.begin());
        std::copy_n(v + base + offPlus, kLaneCount, vp.begin());
        std::copy_n(v + base + offMinus, kLaneCount, vm.begin());
        Lanes r{};
        for (std::size_t l = 0; l < kLaneCount; ++l) {
            r[l] = ((cp[l] + fPlus * vp[l]) - (cm[l] + fMinus * vm[l])) * inv;
        }
        std::copy(r.begin(), r.end(), o + base);
    }
}

[[nodiscard]] inline std::uint8_t toPixel(float v) noexcept {
    return static_cast<std::uint8_t>(std::clamp(v, 0.0F, 255.0F) + 0.5F);
}

/// Writes the valid lanes of a bundle back into sheared rows r0 ...
void storeBundle(std::span<const float> bundle, std::int32_t r0, const ShearPlan& plan,
                 MutableGrayView sheared) noexcept {
    const std::int32_t lanes = std::min(kLanes, plan.rowCount - r0);
    for (std::int32_t l = 0; l < lanes; ++l) {
        const float* s = bundle.data() + static_cast<std::ptrdiff_t>(plan.pad) * kLanes + l;
        std::uint8_t* d = sheared.row(r0 + l).data();
        for (std::int32_t m = 0; m < plan.width; ++m) {
            d[m] = toPixel(s[static_cast<std::ptrdiff_t>(m) * kLanes]);
        }
    }
}

/// dst(m, n) = lerp of the sheared result over rows j = n - s*m, strip by
/// strip and run by run.
void unshear(const KernelContext& ctx, MutableGrayView dst, std::int32_t rowBegin, std::int32_t rowEnd) noexcept {
    const ShearPlan& plan = ctx.plan;
    const ShearTables& t = ctx.tables;
    const float* const weight = t.unshearWeight.data();
    std::size_t stripFirst = 0;
    while (stripFirst < t.unshearRunCount) {
        const std::int32_t stripEnd = t.unshearRuns[stripFirst].begin + kStrip;
        std::size_t stripLast = stripFirst;
        while (stripLast < t.unshearRunCount && t.unshearRuns[stripLast].end <= stripEnd) {
            ++stripLast;
        }
        for (std::int32_t n = rowBegin; n < rowEnd; ++n) {
            std::uint8_t* const d = dst.row(n).data();
            for (std::size_t k = stripFirst; k < stripLast; ++k) {
                const Run& run = t.unshearRuns[k];
                const std::int32_t j = n + run.offset - plan.rowFirst;
                const std::uint8_t* const p0 = ctx.sheared.row(j).data();
                const std::uint8_t* const p1 = ctx.sheared.row(j + 1).data();
                for (std::int32_t m = run.begin; m < run.end; ++m) {
                    const auto a = static_cast<float>(p0[m]);
                    const auto b = static_cast<float>(p1[m]);
                    d[m] = toPixel(a + weight[m] * (b - a));
                }
            }
        }
        stripFirst = stripLast;
    }
}

/// Landweber iterations on one bundle: u <- clamp(u + beta K (g - K u)).
/// K is symmetric, so this is gradient descent on |g - K u|^2: a frequency
/// with response H is restored by 1 - (1 - beta H^2)^k and never inverted.
void deconvolveBundle(RowBuffers& rb, const ShearPlan& plan, std::int32_t iterations, float beta) noexcept {
    std::copy(rb.observed.begin(), rb.observed.end(), rb.estimate.begin());
    const std::ptrdiff_t first = static_cast<std::ptrdiff_t>(plan.pad) * kLanes;
    const std::ptrdiff_t count = static_cast<std::ptrdiff_t>(plan.width) * kLanes;
    float* const u = rb.estimate.data() + first;
    const float* const g = rb.observed.data() + first;
    float* const work = rb.work.data() + first;
    const float* const kr = rb.blurred.data() + first;
    for (std::int32_t it = 0; it < iterations; ++it) {
        boxBundle(rb.estimate, rb.work, rb.prefix, plan);
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            work[i] = g[i] - work[i];
        }
        replicateEdges(rb.work, plan.pad, plan.width);
        boxBundle(rb.work, rb.blurred, rb.prefix, plan);
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            u[i] = std::clamp(u[i] + beta * kr[i], 0.0F, 255.0F);
        }
        replicateEdges(rb.estimate, plan.pad, plan.width);
    }
}

/// Cache-blocked transpose: dst(y, x) = src(x, y).
/// Source row blocks [blockBegin, blockEnd) write disjoint destination columns.
constexpr std::int32_t kTransposeBlock = 32;

void transpose(GrayView src, MutableGrayView dst, std::int32_t blockBegin, std::int32_t blockEnd) noexcept {
    constexpr std::int32_t kBlock = kTransposeBlock;
    for (std::int32_t y0 = blockBegin * kBlock; y0 < std::min(blockEnd * kBlock, src.height()); y0 += kBlock) {
        const std::int32_t y1 = std::min(y0 + kBlock, src.height());
        for (std::int32_t x0 = 0; x0 < src.width(); x0 += kBlock) {
            const std::int32_t x1 = std::min(x0 + kBlock, src.width());
            for (std::int32_t y = y0; y < y1; ++y) {
                const std::uint8_t* s = src.row(y).data();
                for (std::int32_t x = x0; x < x1; ++x) {
                    dst.row(x)[static_cast<std::size_t>(y)] = s[x];
                }
            }
        }
    }
}

void transposeParallel(GrayView src, MutableGrayView dst, IParallelExecutor* executor) noexcept {
    const std::int32_t blocks = (src.height() + kTransposeBlock - 1) / kTransposeBlock;
    parallelRanges(executor, blocks, grainRows(src.width() * kTransposeBlock),
                   [&](std::int32_t b0, std::int32_t b1) noexcept { transpose(src, dst, b0, b1); });
}

void copyImage(GrayView src, MutableGrayView dst) noexcept {
    for (std::int32_t y = 0; y < src.height(); ++y) {
        const auto s = src.row(y);
        std::copy(s.begin(), s.end(), dst.row(y).begin());
    }
}

enum class Operation : std::uint8_t { Blur, Deconvolve };

/// Shared driver: shear (with optional transpose), per-row operation, unshear.
/// Every pass is split over the executor: sheared rows (shear), bundles of
/// kLanes sheared rows with one RowBuffers set per worker (kernel), output
/// rows (unshear) and source row blocks (transpose). The work per item is
/// identical to the serial order, so the result is bit-identical.
[[nodiscard]] Status runSheared(GrayView src, MutableGrayView dst, float length, float angle, Operation op,
                                std::int32_t iterations, float beta, ArenaAllocator& scratch,
                                IParallelExecutor* executor) noexcept {
    const ScopedArenaRewind rewind(scratch);
    KernelContext ctx;
    const std::size_t threads = executor == nullptr ? 1 : executor->concurrency();
    if (const Status s = makeKernelContext(src.width(), src.height(), length, angle, threads, scratch, ctx); !s) {
        return s;
    }
    IParallelExecutor* const exec = threads > 1 ? executor : nullptr;
    GrayView in = src;
    MutableGrayView out = dst;
    if (ctx.transposed) {
        const MutableGrayView t = scratch.allocateImage<std::uint8_t>(ctx.plan.width, ctx.plan.height);
        out = scratch.allocateImage<std::uint8_t>(ctx.plan.width, ctx.plan.height);
        if (t.empty() || out.empty()) {
            return ErrorCode::OutOfMemory;
        }
        transposeParallel(src, t, exec);
        in = t;
    }
    parallelRanges(exec, ctx.plan.rowCount, grainRows(ctx.plan.width), [&](std::int32_t r0, std::int32_t r1) noexcept {
        shearImage(in, ctx.plan, ctx.tables, ctx.sheared, r0, r1);
    });

    const std::int32_t bundles = (ctx.plan.rowCount + kLanes - 1) / kLanes;
    const auto workers = static_cast<std::int32_t>(ctx.workers);
    auto bundleTask = [&](std::size_t w) noexcept {
        const auto k = static_cast<std::int64_t>(w);
        const auto b0 = static_cast<std::int32_t>(k * bundles / workers);
        const auto b1 = static_cast<std::int32_t>((k + 1) * bundles / workers);
        RowBuffers& rows = ctx.rows[w];
        for (std::int32_t b = b0; b < b1; ++b) {
            const std::int32_t r = b * kLanes;
            loadBundle(ctx.sheared, r, ctx.plan, rows.observed);
            if (op == Operation::Blur) {
                boxBundle(rows.observed, rows.work, rows.prefix, ctx.plan);
                storeBundle(rows.work, r, ctx.plan, ctx.sheared);
            } else {
                deconvolveBundle(rows, ctx.plan, iterations, beta);
                storeBundle(rows.estimate, r, ctx.plan, ctx.sheared);
            }
        }
    };
    if (exec == nullptr || workers == 1) {
        for (std::size_t w = 0; w < ctx.workers; ++w) {
            bundleTask(w);
        }
    } else {
        exec->forEach(ctx.workers, TaskRef{bundleTask});
    }

    parallelRanges(exec, ctx.plan.height, grainRows(ctx.plan.width),
                   [&](std::int32_t n0, std::int32_t n1) noexcept { unshear(ctx, out, n0, n1); });
    if (ctx.transposed) {
        transposeParallel(out, dst, exec);
    }
    return Status::ok();
}

} // namespace

DirectionalDeblurFilter::DirectionalDeblurFilter(const DeblurParams& params, IParallelExecutor* executor) noexcept
    : params_(params), executor_(executor) {}
DirectionalDeblurFilter::~DirectionalDeblurFilter() = default;

Status DirectionalDeblurFilter::apply(GrayView src, MutableGrayView dst, const BlurEstimate& blur,
                                      ArenaAllocator& scratch) noexcept {
    if (src.empty() || dst.empty() || dst.width() != src.width() || dst.height() != src.height()) {
        return ErrorCode::InvalidArgument;
    }
    if (params_.iterations < 1 || params_.iterations > kMaxIterations || !(params_.relaxation > 0.0F) ||
        !(params_.relaxation < 2.0F) || !validKernel(blur.lengthPx, blur.angleRad)) {
        return ErrorCode::InvalidArgument;
    }
    const float length = std::min(blur.lengthPx, kMaxKernelLengthPx);
    if (length < kMinKernelLengthPx) {
        copyImage(src, dst);
        return Status::ok();
    }
    return runSheared(src, dst, length, blur.angleRad, Operation::Deconvolve, params_.iterations,
                      params_.relaxation, scratch, executor_);
}

Status applyMotionKernel(GrayView src, MutableGrayView dst, float lengthPx, float angleRad,
                         ArenaAllocator& scratch) noexcept {
    if (src.empty() || dst.empty() || dst.width() != src.width() || dst.height() != src.height() ||
        !validKernel(lengthPx, angleRad)) {
        return ErrorCode::InvalidArgument;
    }
    const float length = std::min(lengthPx, DirectionalDeblurFilter::kMaxKernelLengthPx);
    if (length < 1.0F) {
        copyImage(src, dst); // a box narrower than one pixel is the identity on the pixel grid
        return Status::ok();
    }
    return runSheared(src, dst, length, angleRad, Operation::Blur, 0, 0.0F, scratch, nullptr);
}

} // namespace pmvision
