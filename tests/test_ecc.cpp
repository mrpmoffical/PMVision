// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include <array>
#include <bit>
#include <cstdint>
#include <vector>

#include "pmvision/decoding/bch.hpp"
#include "pmvision/decoding/gf256.hpp"
#include "pmvision/decoding/reed_solomon_codec.hpp"

#include "test_framework.hpp"

using namespace pmvision;

namespace {

/// Deterministic xorshift64* generator (tests must be reproducible).
class Rng {
public:
    explicit Rng(std::uint64_t seed) noexcept : s_(seed == 0 ? 0x9E3779B97F4A7C15ULL : seed) {}
    std::uint64_t next() noexcept {
        s_ ^= s_ >> 12U;
        s_ ^= s_ << 25U;
        s_ ^= s_ >> 27U;
        return s_ * 0x2545F4914F6CDD1DULL;
    }
    std::uint32_t below(std::uint32_t n) noexcept { return static_cast<std::uint32_t>(next() % n); }
    std::uint8_t byte() noexcept { return static_cast<std::uint8_t>(next() >> 56U); }
    std::uint8_t nonZeroByte() noexcept {
        std::uint8_t b = 0;
        while (b == 0) {
            b = byte();
        }
        return b;
    }

private:
    std::uint64_t s_;
};

/// Picks `count` distinct positions in [0, n).
std::vector<std::uint16_t> distinctPositions(Rng& rng, std::size_t n, std::size_t count) {
    std::vector<std::uint16_t> all(n);
    for (std::size_t i = 0; i < n; ++i) {
        all[i] = static_cast<std::uint16_t>(i);
    }
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t j = i + rng.below(static_cast<std::uint32_t>(n - i));
        std::swap(all[i], all[j]);
    }
    all.resize(count);
    return all;
}

std::vector<std::uint8_t> encodeRandom(Rng& rng, std::size_t dataLen, std::size_t ecc) {
    std::vector<std::uint8_t> block(dataLen + ecc);
    for (std::size_t i = 0; i < dataLen; ++i) {
        block[i] = rng.byte();
    }
    ReedSolomonEncoder enc;
    const Status s = enc.encode(std::span<const std::uint8_t>{block.data(), dataLen},
                                std::span<std::uint8_t>{block.data() + dataLen, ecc});
    (void)s;
    return block;
}

} // namespace

// ---------------------------------------------------------------------------
// GF(2^8)
// ---------------------------------------------------------------------------

QRV_TEST(Gf256, FieldAxiomsExhaustive) {
    std::size_t bad = 0;
    for (std::uint32_t a = 0; a < 256; ++a) {
        const auto x = static_cast<std::uint8_t>(a);
        for (std::uint32_t b = 0; b < 256; ++b) {
            const auto y = static_cast<std::uint8_t>(b);
            if (gf256::mul(x, y) != gf256::multiplySlow(x, y) || gf256::mul(x, y) != gf256::mul(y, x)) {
                ++bad;
            }
            if (y != 0 && gf256::mul(gf256::div(x, y), y) != x) {
                ++bad;
            }
        }
    }
    QRV_CHECK_EQ(bad, 0U);
}

QRV_TEST(Gf256, ExpLogPowInverse) {
    QRV_CHECK_EQ(gf256::exp(0), 1);
    QRV_CHECK_EQ(gf256::exp(255), 1);
    QRV_CHECK_EQ(gf256::exp(-1), gf256::inv(2));
    QRV_CHECK_EQ(gf256::exp(8), 0x1D);
    for (std::uint32_t a = 1; a < 256; ++a) {
        const auto x = static_cast<std::uint8_t>(a);
        QRV_CHECK_EQ(gf256::exp(gf256::log(x)), x);
        QRV_CHECK_EQ(gf256::pow(x, 255), 1);
        QRV_CHECK_EQ(gf256::pow(x, -1), gf256::inv(x));
        QRV_CHECK_EQ(gf256::pow(x, 3), gf256::mul(x, gf256::mul(x, x)));
    }
    QRV_CHECK_EQ(gf256::pow(0, 0), 1);
    QRV_CHECK_EQ(gf256::pow(0, 5), 0);
    QRV_CHECK(!gf256::makeTables(0x11B).primitive); // AES polynomial: irreducible but 2 is not a generator
    QRV_CHECK(gf256::makeTables(0x11D).primitive);
}

QRV_TEST(Gf256, InterfaceMatchesFreeFunctions) {
    const IGaloisField& f = GaloisField256::instance();
    QRV_CHECK_EQ(f.primitivePolynomial(), 0x11D);
    QRV_CHECK_EQ(f.generatorBase(), 0);
    QRV_CHECK_EQ(f.multiply(0x53, 0xCA), gf256::mul(0x53, 0xCA));
    QRV_CHECK_EQ(f.divide(0x53, 0xCA), gf256::div(0x53, 0xCA));
    QRV_CHECK_EQ(f.inverse(0x53), gf256::inv(0x53));
    QRV_CHECK_EQ(f.expTable()[300], gf256::exp(300));
    QRV_CHECK_EQ(f.logTable()[0x1D], 8);
    QRV_CHECK_EQ(IGaloisField::add(0x0F, 0xF0), 0xFF);
}

// ---------------------------------------------------------------------------
// BCH
// ---------------------------------------------------------------------------

QRV_TEST(Bch, FormatInfoAllErrorPatternsUpToThree) {
    const BchDecoder dec(BchDecoder::Code::FormatInfo);
    QRV_CHECK_EQ(dec.codeLength(), 15);
    QRV_CHECK_EQ(dec.dataLength(), 5);
    std::size_t failures = 0;
    std::size_t checked = 0;
    for (std::uint32_t data = 0; data < 32; ++data) {
        const std::uint32_t cw = dec.encode(data);
        for (std::uint32_t pattern = 0; pattern < (1U << 15U); ++pattern) {
            const int w = std::popcount(pattern);
            if (w > 3) {
                continue;
            }
            const auto r = dec.decode(cw ^ pattern);
            ++checked;
            if (!r || r->data != data || r->bitErrors != w) {
                ++failures;
            }
        }
    }
    QRV_CHECK_EQ(checked, 32U * 576U); // 1 + 15 + 105 + 455 patterns per codeword
    QRV_CHECK_EQ(failures, 0U);
}

QRV_TEST(Bch, FormatInfoKnownWordsAndRejection) {
    const BchDecoder dec(BchDecoder::Code::FormatInfo);
    QRV_CHECK_EQ(dec.encode(0b01000), 0x77C4U); // L, mask 0
    const auto r = dec.decode(0x77C4U ^ 0b100000100000001U);
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->data, 0b01000U);
    QRV_CHECK_EQ(r->bitErrors, 3);
    // Some 15-bit words are > 3 bits from every codeword and must be rejected.
    std::size_t rejected = 0;
    for (std::uint32_t w = 0; w < (1U << 15U); ++w) {
        if (!dec.decode(w)) {
            ++rejected;
        }
    }
    QRV_CHECK_EQ(rejected, (1U << 15U) - 32U * 576U); // perfect accounting of decoding spheres
}

QRV_TEST(Bch, FormatInfoPairUsesBetterCopy) {
    const BchDecoder dec(BchDecoder::Code::FormatInfo);
    const std::uint32_t cw = dec.encode(0b10110);
    const auto r = dec.decodePair(cw ^ 0b111110000000000U /* 5 errors */, cw ^ 0b10U /* 1 error */);
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->data, 0b10110U);
    QRV_CHECK_EQ(r->bitErrors, 1);
    QRV_CHECK(!dec.decodePair(cw ^ 0x7C00U, cw ^ 0x03E0U)); // both copies have 5 errors
}

QRV_TEST(Bch, VersionInfoAllVersionsWithThreeErrors) {
    const BchDecoder dec(BchDecoder::Code::VersionInfo);
    QRV_CHECK_EQ(dec.encode(7), 0x07C94U);
    QRV_CHECK_EQ(dec.encode(40), 0x28C69U);
    Rng rng(7);
    std::size_t failures = 0;
    for (std::uint32_t v = 7; v <= 40; ++v) {
        const std::uint32_t cw = dec.encode(v);
        for (int trial = 0; trial < 200; ++trial) {
            std::uint32_t pattern = 0;
            const std::uint32_t errors = rng.below(4);
            while (static_cast<std::uint32_t>(std::popcount(pattern)) < errors) {
                pattern |= 1U << rng.below(18);
            }
            const auto r = dec.decode(cw ^ pattern);
            if (!r || r->data != v) {
                ++failures;
            }
        }
    }
    QRV_CHECK_EQ(failures, 0U);
}

QRV_TEST(Bch, VersionRestrictionRejectsNonexistentVersions) {
    BchDecoder dec(BchDecoder::Code::VersionInfo);
    const std::uint32_t v3 = bch::encode(bch::kVersionCode, 3);
    QRV_CHECK(!dec.decode(v3)); // version 3 carries no version block
    dec.setRestrictToValidVersions(false);
    const auto r = dec.decode(v3);
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->data, 3U);
}

// ---------------------------------------------------------------------------
// Reed-Solomon
// ---------------------------------------------------------------------------

QRV_TEST(ReedSolomon, IsoAnnexExampleVersion1M) {
    // ISO/IEC 18004 Annex I: "01234567", version 1-M: 16 data + 10 EC codewords.
    const std::array<std::uint8_t, 16> data{0x10, 0x20, 0x0C, 0x56, 0x61, 0x80, 0xEC, 0x11,
                                            0xEC, 0x11, 0xEC, 0x11, 0xEC, 0x11, 0xEC, 0x11};
    const std::array<std::uint8_t, 10> expected{0xA5, 0x24, 0xD4, 0xC1, 0xED, 0x36, 0xC7, 0x87, 0x2C, 0x55};
    std::array<std::uint8_t, 10> ecc{};
    ReedSolomonEncoder enc;
    QRV_REQUIRE(enc.encode(data, ecc).isOk());
    QRV_CHECK(ecc == expected);

    std::array<std::uint8_t, 26> block{};
    for (std::size_t i = 0; i < 16; ++i) {
        block[i] = data[i];
    }
    for (std::size_t i = 0; i < 10; ++i) {
        block[16 + i] = ecc[i];
    }
    const std::array<std::uint8_t, 26> original = block;
    block[0] ^= 0xFF;
    block[7] ^= 0x01;
    block[18] ^= 0x5A;
    block[25] ^= 0x80;
    block[12] ^= 0x33;
    ReedSolomonDecoder dec;
    const auto r = dec.decode(block, 10, {});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->errorsCorrected, 5);
    QRV_CHECK(block == original);
}

QRV_TEST(ReedSolomon, GeneratorPolynomialRoots) {
    std::array<std::uint8_t, 31> g{};
    QRV_REQUIRE(rs::generatorPolynomial(30, g));
    QRV_CHECK_EQ(g[0], 1);
    for (std::int32_t i = 0; i < 30; ++i) {
        QRV_CHECK_EQ(gf256::evalHighFirst(g, gf256::exp(i)), 0);
    }
    QRV_CHECK(gf256::evalHighFirst(g, gf256::exp(30)) != 0);
    // Known 7-EC generator (ISO/IEC 18004 Annex A): α exponents 0,87,229,146,149,238,102,21.
    std::array<std::uint8_t, 8> g7{};
    QRV_REQUIRE(rs::generatorPolynomial(7, g7));
    const std::array<std::int32_t, 8> exps{0, 87, 229, 146, 149, 238, 102, 21};
    for (std::size_t i = 0; i < 8; ++i) {
        QRV_CHECK_EQ(g7[i], gf256::exp(exps[i]));
    }
}

QRV_TEST(ReedSolomon, RandomErrorsAndErasuresWithinCapacity) {
    // QR block shapes: (n, ecc) covering the extremes of ISO/IEC 18004 Table 9.
    const std::array<std::array<std::size_t, 2>, 7> shapes{{{26, 7}, {26, 17}, {44, 28}, {100, 26},
                                                            {122, 30}, {153, 30}, {255, 32}}};
    Rng rng(2026);
    ReedSolomonDecoder dec;
    std::size_t failures = 0;
    std::size_t trials = 0;
    for (const auto& shape : shapes) {
        const std::size_t n = shape[0];
        const std::size_t ecc = shape[1];
        for (int t = 0; t < 300; ++t) {
            const std::vector<std::uint8_t> clean = encodeRandom(rng, n - ecc, ecc);
            const std::size_t f = rng.below(static_cast<std::uint32_t>(ecc + 1));
            const std::size_t maxE = (ecc - f) / 2;
            const std::size_t e = rng.below(static_cast<std::uint32_t>(maxE + 1));
            const std::vector<std::uint16_t> pos = distinctPositions(rng, n, e + f);
            std::vector<std::uint8_t> block = clean;
            std::vector<std::uint16_t> erasures(pos.begin(), pos.begin() + static_cast<std::ptrdiff_t>(f));
            for (const std::uint16_t p : erasures) {
                block[p] = rng.byte(); // erased value may coincidentally be correct
            }
            for (std::size_t i = f; i < pos.size(); ++i) {
                block[pos[i]] ^= rng.nonZeroByte();
            }
            const auto r = dec.decode(block, ecc, erasures);
            ++trials;
            if (!r || block != clean || r->errorsCorrected != e) {
                ++failures;
            }
        }
    }
    QRV_CHECK_EQ(trials, 2100U);
    QRV_CHECK_EQ(failures, 0U);
}

QRV_TEST(ReedSolomon, BeyondCapacityNeverLeavesNonCodeword) {
    Rng rng(99);
    ReedSolomonDecoder dec;
    std::size_t rejected = 0;
    std::size_t corruptedOutput = 0;
    for (int t = 0; t < 1000; ++t) {
        const std::size_t n = 70;
        const std::size_t ecc = 18; // t = 9
        const std::vector<std::uint8_t> clean = encodeRandom(rng, n - ecc, ecc);
        std::vector<std::uint8_t> block = clean;
        const std::vector<std::uint16_t> pos = distinctPositions(rng, n, 10 + rng.below(20));
        for (const std::uint16_t p : pos) {
            block[p] ^= rng.nonZeroByte();
        }
        const std::vector<std::uint8_t> received = block;
        const auto r = dec.decode(block, ecc, {});
        if (!r) {
            ++rejected;
            if (block != received) {
                ++corruptedOutput; // must be restored on failure
            }
        } else {
            std::array<std::uint8_t, 18> syn{};
            if (!rs::computeSyndromes(block, syn)) {
                ++corruptedOutput; // "success" must always be a valid codeword
            }
        }
    }
    QRV_CHECK_EQ(corruptedOutput, 0U);
    QRV_CHECK(rejected > 950U); // miscorrection probability for t = 9 is tiny
}

QRV_TEST(ReedSolomon, ErasuresOnlyUpToEcc) {
    Rng rng(5);
    ReedSolomonDecoder dec;
    const std::vector<std::uint8_t> clean = encodeRandom(rng, 40, 20);
    std::vector<std::uint8_t> block = clean;
    const std::vector<std::uint16_t> erasures = distinctPositions(rng, 60, 20);
    for (const std::uint16_t p : erasures) {
        block[p] = 0;
    }
    const auto r = dec.decode(block, 20, erasures);
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK(block == clean);
    QRV_CHECK_EQ(r->errorsCorrected, 0);
}

QRV_TEST(ReedSolomon, CleanBlockAndInvalidArguments) {
    Rng rng(11);
    ReedSolomonDecoder dec;
    std::vector<std::uint8_t> block = encodeRandom(rng, 19, 7);
    const auto r = dec.decode(block, 7, {});
    QRV_REQUIRE(r.hasValue());
    QRV_CHECK_EQ(r->errorsCorrected, 0);
    QRV_CHECK(dec.decode(block, 0, {}).error() == ErrorCode::InvalidArgument);
    QRV_CHECK(dec.decode(block, 26, {}).error() == ErrorCode::InvalidArgument);
    const std::array<std::uint16_t, 2> dup{3, 3};
    QRV_CHECK(dec.decode(block, 7, dup).error() == ErrorCode::InvalidArgument);
    const std::array<std::uint16_t, 1> outOfRange{26};
    QRV_CHECK(dec.decode(block, 7, outOfRange).error() == ErrorCode::InvalidArgument);
    std::vector<std::uint8_t> tooLong(256, 0);
    QRV_CHECK(dec.decode(tooLong, 10, {}).error() == ErrorCode::InvalidArgument);
    ReedSolomonEncoder enc;
    std::array<std::uint8_t, 10> ecc{};
    QRV_CHECK(enc.encode(std::span<const std::uint8_t>{tooLong.data(), 250}, ecc).code() == ErrorCode::InvalidArgument);
}
