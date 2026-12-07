// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// NEON integral-image row kernel (AArch64 / ARMv7 with NEON).
//
// Sixteen pixels per iteration as four 4-lane in-register prefix sums. Block
// totals are broadcast independently of the running carry, so the
// loop-carried dependency is one vector add per 16 pixels.

#include "integral_kernels.hpp"

#if defined(PMVISION_HAVE_NEON_KERNELS)

#include <arm_neon.h>

namespace pmvision::detail {

namespace {

/// Inclusive prefix sum of 4 uint32 lanes.
inline uint32x4_t prefix4(uint32x4_t v) noexcept {
    const uint32x4_t zero = vdupq_n_u32(0);
    v = vaddq_u32(v, vextq_u32(zero, v, 3)); // v + [0, v0, v1, v2]
    v = vaddq_u32(v, vextq_u32(zero, v, 2)); // v + [0, 0, v0, v1]
    return v;
}

inline uint32x4_t lastLane(uint32x4_t v) noexcept { return vdupq_n_u32(vgetq_lane_u32(v, 3)); }

} // namespace

std::uint32_t integralRowNeon(const std::uint8_t* s, const std::uint32_t* prev, std::uint32_t* cur, std::int32_t n,
                              std::uint32_t run) noexcept {
    uint32x4_t carry = vdupq_n_u32(run);
    std::int32_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const uint8x16_t bytes = vld1q_u8(s + i);
        const uint16x8_t lo16 = vmovl_u8(vget_low_u8(bytes));
        const uint16x8_t hi16 = vmovl_u8(vget_high_u8(bytes));
        const uint32x4_t a = prefix4(vmovl_u16(vget_low_u16(lo16)));
        const uint32x4_t b = prefix4(vmovl_u16(vget_high_u16(lo16)));
        const uint32x4_t c = prefix4(vmovl_u16(vget_low_u16(hi16)));
        const uint32x4_t d = prefix4(vmovl_u16(vget_high_u16(hi16)));
        const uint32x4_t ta = lastLane(a);
        const uint32x4_t tab = vaddq_u32(ta, lastLane(b));
        const uint32x4_t tabc = vaddq_u32(tab, lastLane(c));
        const uint32x4_t tabcd = vaddq_u32(tabc, lastLane(d));
        vst1q_u32(cur + i, vaddq_u32(vaddq_u32(a, carry), vld1q_u32(prev + i)));
        vst1q_u32(cur + i + 4, vaddq_u32(vaddq_u32(b, vaddq_u32(carry, ta)), vld1q_u32(prev + i + 4)));
        vst1q_u32(cur + i + 8, vaddq_u32(vaddq_u32(c, vaddq_u32(carry, tab)), vld1q_u32(prev + i + 8)));
        vst1q_u32(cur + i + 12, vaddq_u32(vaddq_u32(d, vaddq_u32(carry, tabc)), vld1q_u32(prev + i + 12)));
        carry = vaddq_u32(carry, tabcd);
    }
    run = vgetq_lane_u32(carry, 0);
    return integralRowScalar(s + i, prev + i, cur + i, n - i, run);
}

} // namespace pmvision::detail

#endif // PMVISION_HAVE_NEON_KERNELS
