// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 2 benchmarks: error-correction core (GF(2^8), BCH, Reed-Solomon).

#include <array>
#include <cstdint>
#include <cstdio>

#include "bench_harness.hpp"
#include "pmvision/decoding/bch.hpp"
#include "pmvision/decoding/gf256.hpp"
#include "pmvision/decoding/reed_solomon_codec.hpp"

using namespace pmvision;

namespace {

/// Version 40-H block shape: 15 data + 30 EC codewords (t = 15).
constexpr std::size_t kData = 15;
constexpr std::size_t kEcc = 30;
constexpr std::size_t kN = kData + kEcc;

std::array<std::uint8_t, kN> makeBlock() {
    std::array<std::uint8_t, kN> b{};
    for (std::size_t i = 0; i < kData; ++i) {
        b[i] = static_cast<std::uint8_t>(i * 37U + 11U);
    }
    ReedSolomonEncoder enc;
    (void)enc.encode(std::span<const std::uint8_t>{b.data(), kData}, std::span<std::uint8_t>{b.data() + kData, kEcc});
    return b;
}

} // namespace

int main() {
    std::printf("pmvision error-correction benchmarks\n\n");

    std::uint8_t acc = 1;
    bench::run("gf256: table multiply", 2000, 4096, 10, [&] {
        acc = gf256::mul(acc, 0x53);
        acc = static_cast<std::uint8_t>(acc | 1U);
        bench::doNotOptimize(acc);
    });

    const BchDecoder format(BchDecoder::Code::FormatInfo);
    const std::uint32_t fw = format.encode(0b01101) ^ 0b100000010000001U;
    bench::run("bch(15,5): decode pair, 3 errors", 2000, 1024, 10, [&] {
        const auto r = format.decodePair(fw, fw ^ 0x1U);
        bench::doNotOptimize(r);
    });

    const BchDecoder version(BchDecoder::Code::VersionInfo);
    const std::uint32_t vw = version.encode(33) ^ 0b100000000100000001U;
    bench::run("bch(18,6): decode, 3 errors", 2000, 1024, 10, [&] {
        const auto r = version.decode(vw);
        bench::doNotOptimize(r);
    });

    const std::array<std::uint8_t, kN> clean = makeBlock();
    ReedSolomonDecoder dec;
    ReedSolomonEncoder enc;

    std::array<std::uint8_t, kEcc> ecc{};
    bench::run("rs encode 15+30", 2000, 256, 10, [&] {
        const Status s = enc.encode(std::span<const std::uint8_t>{clean.data(), kData}, ecc);
        bench::doNotOptimize(s);
        bench::doNotOptimize(ecc);
    });

    bench::run("rs decode 15+30, clean", 2000, 256, 10, [&] {
        std::array<std::uint8_t, kN> b = clean;
        const auto r = dec.decode(b, kEcc, {});
        bench::doNotOptimize(r);
    });

    bench::run("rs decode 15+30, 15 errors (max)", 2000, 64, 10, [&] {
        std::array<std::uint8_t, kN> b = clean;
        for (std::size_t i = 0; i < 15; ++i) {
            b[i * 3] ^= static_cast<std::uint8_t>(0xA5U ^ i);
        }
        const auto r = dec.decode(b, kEcc, {});
        bench::doNotOptimize(r);
    });

    const std::array<std::uint16_t, 30> erasures{0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14,
                                                 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29};
    bench::run("rs decode 15+30, 30 erasures (max)", 2000, 64, 10, [&] {
        std::array<std::uint8_t, kN> b = clean;
        for (const std::uint16_t p : erasures) {
            b[p] = 0;
        }
        const auto r = dec.decode(b, kEcc, erasures);
        bench::doNotOptimize(r);
    });
    return 0;
}
