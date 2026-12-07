// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

#include "pmvision/decoding/bch_decoder.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

namespace bch {

/// Parameters of a short systematic binary BCH code as used by QR metadata.
struct CodeParams {
    std::uint8_t n = 0;          ///< Code length in bits.
    std::uint8_t k = 0;          ///< Data length in bits.
    std::uint32_t generator = 0; ///< Generator polynomial, degree n - k, bit i = coefficient of x^i.
    std::uint32_t xorMask = 0;   ///< Applied after encoding (format info only).
};

/// ISO/IEC 18004 §7.9: G(x) = x^10 + x^8 + x^5 + x^4 + x^2 + x + 1, mask 101010000010010.
inline constexpr CodeParams kFormatCode{15, 5, 0x537U, 0x5412U};
/// ISO/IEC 18004 §7.10: G(x) = x^12 + x^11 + x^10 + x^9 + x^8 + x^5 + x^2 + 1, no mask.
inline constexpr CodeParams kVersionCode{18, 6, 0x1F25U, 0U};

/// Polynomial remainder of `value` modulo `generator` over GF(2).
[[nodiscard]] constexpr std::uint32_t remainder(std::uint32_t value, std::uint32_t generator) noexcept {
    const int genDegree = std::bit_width(generator) - 1;
    while (value != 0 && std::bit_width(value) - 1 >= genDegree) {
        value ^= generator << static_cast<unsigned>(std::bit_width(value) - 1 - genDegree);
    }
    return value;
}

/// Systematic encoding: data bits in the high positions, parity below, then mask.
[[nodiscard]] constexpr std::uint32_t encode(const CodeParams& p, std::uint32_t data) noexcept {
    const unsigned parityBits = static_cast<unsigned>(p.n - p.k);
    const std::uint32_t d = data & ((1U << p.k) - 1U);
    const std::uint32_t shifted = d << parityBits;
    return (shifted | remainder(shifted, p.generator)) ^ p.xorMask;
}

/// All 2^k codewords (k <= 6), indexed by data value.
template <std::size_t Count>
[[nodiscard]] constexpr std::array<std::uint32_t, Count> codewordTable(const CodeParams& p) noexcept {
    std::array<std::uint32_t, Count> t{};
    for (std::size_t i = 0; i < Count; ++i) {
        t[i] = encode(p, static_cast<std::uint32_t>(i));
    }
    return t;
}

inline constexpr auto kFormatCodewords = codewordTable<32>(kFormatCode);
inline constexpr auto kVersionCodewords = codewordTable<64>(kVersionCode);

/// Minimum pairwise Hamming distance of a codeword table (compile-time check).
template <std::size_t Count>
[[nodiscard]] constexpr int minimumDistance(const std::array<std::uint32_t, Count>& t) noexcept {
    int best = 64;
    for (std::size_t i = 0; i < Count; ++i) {
        for (std::size_t j = i + 1; j < Count; ++j) {
            const int d = std::popcount(t[i] ^ t[j]);
            best = d < best ? d : best;
        }
    }
    return best;
}

// Known values from ISO/IEC 18004 Annex C / D.
static_assert(kFormatCodewords[0b01000] == 0x77C4U, "format L / mask 0");
static_assert(kFormatCodewords[0b00000] == 0x5412U, "format M / mask 0");
static_assert(kVersionCodewords[7] == 0x07C94U, "version 7");
static_assert(kVersionCodewords[40] == 0x28C69U, "version 40");
static_assert(minimumDistance(kFormatCodewords) >= 7);
static_assert(minimumDistance(kVersionCodewords) >= 7);

} // namespace bch

/// Maximum-likelihood decoder for the QR metadata BCH codes.
///
/// With 32 (format) or 64 (version) codewords, exhaustive nearest-codeword
/// search over a constexpr table is both optimal (it finds the true minimum
/// Hamming distance decision, which an algebraic bounded-distance decoder
/// cannot improve on) and branch-light: 32-64 XOR+popcount operations.
/// Words farther than 3 bits from every codeword are rejected (d_min = 7).
class PMVISION_API BchDecoder final : public IBchDecoder {
public:
    enum class Code : std::uint8_t { FormatInfo, VersionInfo };

    explicit BchDecoder(Code code) noexcept;
    ~BchDecoder() override;

    [[nodiscard]] std::uint8_t codeLength() const noexcept override;
    [[nodiscard]] std::uint8_t dataLength() const noexcept override;
    [[nodiscard]] std::uint8_t correctableErrors() const noexcept override;
    [[nodiscard]] std::uint32_t encode(std::uint32_t data) const noexcept override;
    [[nodiscard]] Result<BchDecodeResult> decode(std::uint32_t received) const noexcept override;
    [[nodiscard]] Result<BchDecodeResult> decodePair(std::uint32_t copyA, std::uint32_t copyB) const noexcept override;

    /// Restricts version decoding to 7..40 (versions 1..6 carry no version
    /// block, and 0, 41..63 do not exist). Enabled by default for VersionInfo.
    void setRestrictToValidVersions(bool enabled) noexcept { restrictVersions_ = enabled; }

private:
    [[nodiscard]] bool candidateAllowed(std::uint32_t data) const noexcept;

    Code code_;
    bool restrictVersions_ = true;
};

} // namespace pmvision
