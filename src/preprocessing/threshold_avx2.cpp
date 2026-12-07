// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Compiled with AVX2 code generation enabled (see CMakeLists.txt). Only
// reached through runtime dispatch on CPUs that report AVX2 + OS YMM support.

#include <immintrin.h>

#include <cstring>

#include "threshold_kernels.hpp"

namespace pmvision::detail {

void bradleySegmentAvx2(const BradleySegment& s) noexcept {
    const __m256 rows = _mm256_set1_ps(s.rows);
    const __m256 scale = _mm256_set1_ps(s.scale);
    const __m256 halfContrast = _mm256_set1_ps(s.halfContrast);
    const __m256i lane = _mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7);
    const __m256i width = _mm256_set1_epi32(s.width);
    const __m256i radius = _mm256_set1_epi32(s.radius);
    const __m256i radius1 = _mm256_set1_epi32(s.radius + 1);
    const __m256i b0 = _mm256_set1_epi32(static_cast<std::int32_t>(s.bottom[0]));
    const __m256i t0 = _mm256_set1_epi32(static_cast<std::int32_t>(s.top[0]));
    const __m256i bw = _mm256_set1_epi32(static_cast<std::int32_t>(s.bottom[s.width]));
    const __m256i tw = _mm256_set1_epi32(static_cast<std::int32_t>(s.top[s.width]));
    const std::int32_t r = s.radius;

    std::int32_t x = s.xBegin;
    for (; x + 8 <= s.xEnd; x += 8) {
        const __m256i xs = _mm256_add_epi32(_mm256_set1_epi32(x), lane);
        __m256i bHi;
        __m256i tHi;
        __m256i hi;
        if (s.hiFixed) {
            bHi = bw;
            tHi = tw;
            hi = width;
        } else {
            bHi = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(s.bottom + x + r + 1));
            tHi = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(s.top + x + r + 1));
            hi = _mm256_add_epi32(xs, radius1);
        }
        __m256i bLo;
        __m256i tLo;
        __m256i lo;
        if (s.loFixed) {
            bLo = b0;
            tLo = t0;
            lo = _mm256_setzero_si256();
        } else {
            bLo = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(s.bottom + x - r));
            tLo = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(s.top + x - r));
            lo = _mm256_sub_epi32(xs, radius);
        }
        // Modular uint32 arithmetic, identical to the scalar path.
        const __m256i sum = _mm256_add_epi32(_mm256_sub_epi32(_mm256_sub_epi32(bHi, bLo), tHi), tLo);
        const __m256 fs = _mm256_cvtepi32_ps(sum); // window sums < 2^24: exact
        const __m256 area = _mm256_mul_ps(rows, _mm256_cvtepi32_ps(_mm256_sub_epi32(hi, lo)));

        std::int64_t pix8 = 0;
        std::memcpy(&pix8, s.src + x, sizeof(pix8));
        const __m256i p32 = _mm256_cvtepu8_epi32(_mm_cvtsi64_si128(pix8));
        const __m256 pa = _mm256_mul_ps(_mm256_cvtepi32_ps(p32), area);
        const __m256 d = _mm256_sub_ps(fs, pa);

        const __m256 classic = _mm256_cmp_ps(pa, _mm256_mul_ps(fs, scale), _CMP_LT_OQ);
        const __m256 ranged = _mm256_cmp_ps(d, _mm256_mul_ps(_mm256_loadu_ps(s.rangeOffset + x), area), _CMP_GT_OQ);
        const __m256 gate = _mm256_cmp_ps(d, _mm256_mul_ps(halfContrast, area), _CMP_GE_OQ);
        const __m256 dark = _mm256_and_ps(_mm256_or_ps(classic, ranged), gate);
        const auto mask = static_cast<unsigned>(_mm256_movemask_ps(dark));
        const std::uint64_t bytes = kMaskToBytes[mask & 0xFFU];
        std::memcpy(s.dst + x, &bytes, sizeof(bytes));
    }
    if (x < s.xEnd) {
        BradleySegment tail = s;
        tail.xBegin = x;
        bradleySegmentScalar(tail);
    }
}

} // namespace pmvision::detail
