// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// AVX2 integral-image row kernel (compiled with AVX2 code generation, reached
// through runtime dispatch only).
//
// Sixteen pixels per iteration as two 8-lane in-register prefix sums. The
// block totals are broadcast independently of the running carry, so the
// loop-carried dependency is one vector add per 16 pixels instead of one
// scalar add per pixel.

#include <immintrin.h>

#include "integral_kernels.hpp"

namespace pmvision::detail {

namespace {

/// Inclusive prefix sum of 8 uint32 lanes.
inline __m256i prefix8(__m256i v) noexcept {
    v = _mm256_add_epi32(v, _mm256_slli_si256(v, 4));
    v = _mm256_add_epi32(v, _mm256_slli_si256(v, 8));
    // High 128-bit half += last element of the low half.
    const __m256i lowToHigh = _mm256_permute2x128_si256(v, v, 0x08); // [0, low]
    return _mm256_add_epi32(v, _mm256_shuffle_epi32(lowToHigh, 0xFF));
}

} // namespace

std::uint32_t integralRowAvx2(const std::uint8_t* s, const std::uint32_t* prev, std::uint32_t* cur, std::int32_t n,
                              std::uint32_t run) noexcept {
    const __m256i last = _mm256_set1_epi32(7);
    __m256i carry = _mm256_set1_epi32(static_cast<std::int32_t>(run));
    std::int32_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const __m128i bytes = _mm_loadu_si128(reinterpret_cast<const __m128i*>(s + i));
        const __m256i a = prefix8(_mm256_cvtepu8_epi32(bytes));
        const __m256i b = prefix8(_mm256_cvtepu8_epi32(_mm_srli_si128(bytes, 8)));
        const __m256i ta = _mm256_permutevar8x32_epi32(a, last);
        const __m256i tb = _mm256_permutevar8x32_epi32(b, last);
        const __m256i ra = _mm256_add_epi32(a, carry);
        const __m256i rb = _mm256_add_epi32(b, _mm256_add_epi32(carry, ta));
        carry = _mm256_add_epi32(carry, _mm256_add_epi32(ta, tb));
        const __m256i pa = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(prev + i));
        const __m256i pb = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(prev + i + 8));
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(cur + i), _mm256_add_epi32(ra, pa));
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(cur + i + 8), _mm256_add_epi32(rb, pb));
    }
    run = static_cast<std::uint32_t>(_mm_cvtsi128_si32(_mm256_castsi256_si128(carry)));
    return integralRowScalar(s + i, prev + i, cur + i, n - i, run);
}

} // namespace pmvision::detail
