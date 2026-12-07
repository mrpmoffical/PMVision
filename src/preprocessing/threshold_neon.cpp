// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// NEON Bradley-Roth kernel (AArch64 / ARMv7 with NEON). Mirrors the AVX2
// kernel lane for lane; four pixels per vector, two vectors per iteration.

#include "threshold_kernels.hpp"

#if defined(PMVISION_HAVE_NEON_KERNELS)

#include <arm_neon.h>

namespace pmvision::detail {

namespace {

inline uint32x4_t darkMask(const BradleySegment& s, std::int32_t x, uint32x4_t p32, float32x4_t rows,
                           float32x4_t scale, float32x4_t halfContrast) noexcept {
    const float32x4_t rangeOffset = vld1q_f32(s.rangeOffset + x);
    const std::int32_t r = s.radius;
    const int32x4_t lanes = {0, 1, 2, 3};
    const int32x4_t xs = vaddq_s32(vdupq_n_s32(x), lanes);
    uint32x4_t bHi;
    uint32x4_t tHi;
    int32x4_t hi;
    if (s.hiFixed) {
        bHi = vdupq_n_u32(s.bottom[s.width]);
        tHi = vdupq_n_u32(s.top[s.width]);
        hi = vdupq_n_s32(s.width);
    } else {
        bHi = vld1q_u32(s.bottom + x + r + 1);
        tHi = vld1q_u32(s.top + x + r + 1);
        hi = vaddq_s32(xs, vdupq_n_s32(r + 1));
    }
    uint32x4_t bLo;
    uint32x4_t tLo;
    int32x4_t lo;
    if (s.loFixed) {
        bLo = vdupq_n_u32(s.bottom[0]);
        tLo = vdupq_n_u32(s.top[0]);
        lo = vdupq_n_s32(0);
    } else {
        bLo = vld1q_u32(s.bottom + x - r);
        tLo = vld1q_u32(s.top + x - r);
        lo = vsubq_s32(xs, vdupq_n_s32(r));
    }
    const uint32x4_t sum = vaddq_u32(vsubq_u32(vsubq_u32(bHi, bLo), tHi), tLo); // modular, as scalar
    const float32x4_t fs = vcvtq_f32_u32(sum);
    const float32x4_t area = vmulq_f32(rows, vcvtq_f32_s32(vsubq_s32(hi, lo)));
    const float32x4_t pa = vmulq_f32(vcvtq_f32_u32(p32), area);
    const float32x4_t d = vsubq_f32(fs, pa);
    // Separate multiply and compare (no fused multiply-add): bit-identical to scalar.
    const uint32x4_t classic = vcltq_f32(pa, vmulq_f32(fs, scale));
    const uint32x4_t ranged = vcgtq_f32(d, vmulq_f32(rangeOffset, area));
    const uint32x4_t gate = vcgeq_f32(d, vmulq_f32(halfContrast, area));
    return vandq_u32(vorrq_u32(classic, ranged), gate);
}

} // namespace

void bradleySegmentNeon(const BradleySegment& s) noexcept {
    const float32x4_t rows = vdupq_n_f32(s.rows);
    const float32x4_t scale = vdupq_n_f32(s.scale);
    const float32x4_t halfContrast = vdupq_n_f32(s.halfContrast);
    std::int32_t x = s.xBegin;
    for (; x + 8 <= s.xEnd; x += 8) {
        const uint8x8_t p8 = vld1_u8(s.src + x);
        const uint16x8_t p16 = vmovl_u8(p8);
        const uint32x4_t pLo = vmovl_u16(vget_low_u16(p16));
        const uint32x4_t pHi = vmovl_u16(vget_high_u16(p16));
        const uint32x4_t m0 = darkMask(s, x, pLo, rows, scale, halfContrast);
        const uint32x4_t m1 = darkMask(s, x + 4, pHi, rows, scale, halfContrast);
        // 0xFFFFFFFF / 0 lanes -> 1 / 0 bytes.
        const uint16x8_t m16 = vcombine_u16(vmovn_u32(m0), vmovn_u32(m1));
        const uint8x8_t bytes = vand_u8(vmovn_u16(m16), vdup_n_u8(1));
        vst1_u8(s.dst + x, bytes);
    }
    if (x < s.xEnd) {
        BradleySegment tail = s;
        tail.xBegin = x;
        bradleySegmentScalar(tail);
    }
}

} // namespace pmvision::detail

#endif
