// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string_view>

#include "pmvision/export.hpp"

// ---------------------------------------------------------------------------
// Compile-time SIMD availability. Kernels are written as:
//
//   #if PMVISION_HAS_AVX2      -> AVX2 path (only if compiled with -mavx2 / /arch:AVX2)
//   #elif PMVISION_HAS_NEON    -> NEON path
//   #else                      -> scalar path (always compiled, reference + fallback)
//
// AVX2 kernels additionally live in separately compiled translation units
// and are selected at runtime through cpuFeatures(), so a generic x86-64
// binary still runs on CPUs without AVX2.
// ---------------------------------------------------------------------------

#if !defined(PMVISION_SIMD_ENABLED)
#  define PMVISION_SIMD_ENABLED 1
#endif

#if PMVISION_SIMD_ENABLED && defined(__AVX2__)
#  define PMVISION_HAS_AVX2 1
#else
#  define PMVISION_HAS_AVX2 0
#endif

#if PMVISION_SIMD_ENABLED && (defined(__ARM_NEON) || defined(__ARM_NEON__))
#  define PMVISION_HAS_NEON 1
#else
#  define PMVISION_HAS_NEON 0
#endif

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#  define PMVISION_ARCH_X86 1
#else
#  define PMVISION_ARCH_X86 0
#endif

#if defined(__aarch64__) || defined(_M_ARM64) || defined(__arm__) || defined(_M_ARM)
#  define PMVISION_ARCH_ARM 1
#else
#  define PMVISION_ARCH_ARM 0
#endif

namespace pmvision::simd {

enum class SimdLevel : std::uint8_t {
    Scalar = 0,
    Sse41,
    Avx2,
    Neon
};

struct CpuFeatures {
    bool sse41 = false;
    bool avx2 = false;     ///< CPU and OS (XSAVE/YMM) support.
    bool fma = false;
    bool neon = false;
};

/// Runtime CPU feature detection; computed once, thread-safe, noexcept.
[[nodiscard]] PMVISION_API const CpuFeatures& cpuFeatures() noexcept;

/// Best level that is both compiled in and supported by this CPU, taking
/// PMVISION_SIMD_ENABLED and forceScalar() into account.
[[nodiscard]] PMVISION_API SimdLevel activeLevel() noexcept;

/// Forces the scalar path at runtime (tests compare SIMD vs scalar output).
PMVISION_API void forceScalar(bool enabled) noexcept;

[[nodiscard]] PMVISION_API std::string_view toString(SimdLevel level) noexcept;

/// Preferred vector width in bytes for buffer padding decisions.
inline constexpr std::size_t kMaxVectorBytes = 32;

/// Typed wrapper around std::assume_aligned for 64-byte aligned arena memory.
template <std::size_t Alignment, typename T>
[[nodiscard]] constexpr T* assumeAligned(T* p) noexcept {
    return std::assume_aligned<Alignment>(p);
}

/// Rounds `n` up to a multiple of `multiple` (power of two).
[[nodiscard]] constexpr std::size_t roundUp(std::size_t n, std::size_t multiple) noexcept {
    return (n + multiple - 1) & ~(multiple - 1);
}

} // namespace pmvision::simd
