// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Internal (not installed): one integral-image row,
//     cur[i] = (run + s[0] + ... + s[i]) + prev[i],   i in [0, n)
// returning the final running row sum. Integer arithmetic modulo 2^32, so
// the scalar, AVX2 and NEON paths are bit-identical by construction.

#include <cstdint>

namespace pmvision::detail {

using IntegralRowKernel = std::uint32_t (*)(const std::uint8_t* s, const std::uint32_t* prev, std::uint32_t* cur,
                                            std::int32_t n, std::uint32_t run) noexcept;

[[nodiscard]] inline std::uint32_t integralRowScalar(const std::uint8_t* s, const std::uint32_t* prev,
                                                     std::uint32_t* cur, std::int32_t n,
                                                     std::uint32_t run) noexcept {
    for (std::int32_t i = 0; i < n; ++i) {
        run += s[i];
        cur[i] = run + prev[i];
    }
    return run;
}

#if defined(PMVISION_HAVE_AVX2_KERNELS)
[[nodiscard]] std::uint32_t integralRowAvx2(const std::uint8_t* s, const std::uint32_t* prev, std::uint32_t* cur,
                                            std::int32_t n, std::uint32_t run) noexcept;
#endif
#if defined(PMVISION_HAVE_NEON_KERNELS)
[[nodiscard]] std::uint32_t integralRowNeon(const std::uint8_t* s, const std::uint32_t* prev, std::uint32_t* cur,
                                            std::int32_t n, std::uint32_t run) noexcept;
#endif

} // namespace pmvision::detail
