// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/simd.hpp"

#include <atomic>

#if PMVISION_ARCH_X86
#  if defined(_MSC_VER) && !defined(__clang__)
#    include <intrin.h>
#  else
#    include <cpuid.h>
#  endif
#endif

namespace pmvision::simd {

namespace {

std::atomic<bool> gForceScalar{false};

#if PMVISION_ARCH_X86
struct CpuidRegs {
    unsigned eax = 0;
    unsigned ebx = 0;
    unsigned ecx = 0;
    unsigned edx = 0;
};

[[nodiscard]] CpuidRegs cpuid(unsigned leaf, unsigned subleaf) noexcept {
    CpuidRegs r;
#  if defined(_MSC_VER) && !defined(__clang__)
    int regs[4] = {0, 0, 0, 0};
    __cpuidex(regs, static_cast<int>(leaf), static_cast<int>(subleaf));
    r.eax = static_cast<unsigned>(regs[0]);
    r.ebx = static_cast<unsigned>(regs[1]);
    r.ecx = static_cast<unsigned>(regs[2]);
    r.edx = static_cast<unsigned>(regs[3]);
#  else
    if (__get_cpuid_count(leaf, subleaf, &r.eax, &r.ebx, &r.ecx, &r.edx) == 0) {
        return CpuidRegs{};
    }
#  endif
    return r;
}

/// XCR0: which register states the OS saves on context switch.
[[nodiscard]] unsigned long long readXcr0() noexcept {
#  if defined(_MSC_VER) && !defined(__clang__)
    return _xgetbv(0);
#  else
    unsigned lo = 0;
    unsigned hi = 0;
    __asm__ volatile("xgetbv" : "=a"(lo), "=d"(hi) : "c"(0));
    return (static_cast<unsigned long long>(hi) << 32U) | lo;
#  endif
}
#endif

[[nodiscard]] CpuFeatures detect() noexcept {
    CpuFeatures f;
#if PMVISION_ARCH_X86
    const CpuidRegs leaf0 = cpuid(0, 0);
    if (leaf0.eax >= 1) {
        const CpuidRegs leaf1 = cpuid(1, 0);
        f.sse41 = (leaf1.ecx & (1U << 19U)) != 0;
        const bool osxsave = (leaf1.ecx & (1U << 27U)) != 0;
        const bool avx = (leaf1.ecx & (1U << 28U)) != 0;
        const bool fma = (leaf1.ecx & (1U << 12U)) != 0;
        bool ymmEnabled = false;
        if (osxsave && avx) {
            ymmEnabled = (readXcr0() & 0x6ULL) == 0x6ULL; // XMM and YMM state
        }
        if (leaf0.eax >= 7 && ymmEnabled) {
            const CpuidRegs leaf7 = cpuid(7, 0);
            f.avx2 = (leaf7.ebx & (1U << 5U)) != 0;
            f.fma = fma;
        }
    }
#elif PMVISION_ARCH_ARM
#  if defined(__aarch64__) || defined(_M_ARM64)
    f.neon = true; // Advanced SIMD is mandatory on AArch64.
#  else
    f.neon = PMVISION_HAS_NEON != 0;
#  endif
#endif
    return f;
}

} // namespace

const CpuFeatures& cpuFeatures() noexcept {
    static const CpuFeatures features = detect();
    return features;
}

SimdLevel activeLevel() noexcept {
#if !PMVISION_SIMD_ENABLED
    return SimdLevel::Scalar;
#else
    if (gForceScalar.load(std::memory_order_relaxed)) {
        return SimdLevel::Scalar;
    }
    const CpuFeatures& f = cpuFeatures();
    if (f.avx2) {
        return SimdLevel::Avx2;
    }
    if (f.sse41) {
        return SimdLevel::Sse41;
    }
    if (f.neon) {
        return SimdLevel::Neon;
    }
    return SimdLevel::Scalar;
#endif
}

void forceScalar(bool enabled) noexcept { gForceScalar.store(enabled, std::memory_order_relaxed); }

std::string_view toString(SimdLevel level) noexcept {
    switch (level) {
        case SimdLevel::Scalar: return "Scalar";
        case SimdLevel::Sse41:  return "SSE4.1";
        case SimdLevel::Avx2:   return "AVX2";
        case SimdLevel::Neon:   return "NEON";
    }
    return "Unknown";
}

} // namespace pmvision::simd
