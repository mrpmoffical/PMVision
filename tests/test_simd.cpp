// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/simd.hpp"

#include "test_framework.hpp"

using namespace pmvision;

QRV_TEST(Simd, DetectionIsConsistent) {
    const simd::CpuFeatures& f = simd::cpuFeatures();
    QRV_CHECK(&f == &simd::cpuFeatures()); // computed once
    const simd::SimdLevel level = simd::activeLevel();
#if PMVISION_ARCH_X86
    QRV_CHECK(!f.neon);
    if (level == simd::SimdLevel::Avx2) {
        QRV_CHECK(f.avx2);
    }
#endif
    simd::forceScalar(true);
    QRV_CHECK(simd::activeLevel() == simd::SimdLevel::Scalar);
    simd::forceScalar(false);
    QRV_CHECK(simd::activeLevel() == level);
    QRV_CHECK(!simd::toString(level).empty());
    static_assert(simd::roundUp(65, 64) == 128);
}
