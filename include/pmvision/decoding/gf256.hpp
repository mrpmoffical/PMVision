// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/decoding/galois_field.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

namespace gf256 {

/// QR code primitive polynomial: x^8 + x^4 + x^3 + x^2 + 1.
inline constexpr std::uint16_t kQrPrimitive = 0x11D;
/// Multiplicative group order.
inline constexpr std::int32_t kOrder = 255;

/// exp table is doubled (512 entries) so exp[log a + log b] needs no modulo;
/// log[0] is 0 by convention and must never be used.
struct Tables {
    std::array<std::uint8_t, 512> exp{};
    std::array<std::uint8_t, 256> log{};
    bool primitive = false; ///< True if α = 2 generates all 255 non-zero elements.
};

/// Builds exp/log tables for GF(2^8) with the given reduction polynomial.
/// Fully constexpr: the QR tables below are computed by the compiler.
[[nodiscard]] constexpr Tables makeTables(std::uint16_t polynomial) noexcept {
    Tables t{};
    std::array<bool, 256> seen{};
    std::uint32_t x = 1;
    bool ok = (polynomial & 0x100U) != 0;
    for (std::int32_t i = 0; i < kOrder; ++i) {
        const auto value = static_cast<std::uint8_t>(x);
        if (value == 0 || seen[value]) {
            ok = false;
        }
        seen[value] = true;
        t.exp[static_cast<std::size_t>(i)] = value;
        t.log[value] = static_cast<std::uint8_t>(i);
        x <<= 1U;
        if ((x & 0x100U) != 0) {
            x ^= polynomial;
        }
    }
    if (x != 1) {
        ok = false; // α^255 must equal 1
    }
    for (std::size_t i = static_cast<std::size_t>(kOrder); i < t.exp.size(); ++i) {
        t.exp[i] = t.exp[i - static_cast<std::size_t>(kOrder)];
    }
    t.log[0] = 0;
    t.primitive = ok;
    return t;
}

inline constexpr Tables kTables = makeTables(kQrPrimitive);
static_assert(kTables.primitive, "0x11D must be primitive over GF(2)");
static_assert(kTables.exp[8] == 0x1D && kTables.exp[255] == 1 && kTables.log[2] == 1);

/// Reference carry-less multiply + reduction (no tables). Used to verify the
/// table-driven arithmetic at compile time and in tests.
[[nodiscard]] constexpr std::uint8_t multiplySlow(std::uint8_t a, std::uint8_t b,
                                                  std::uint16_t polynomial = kQrPrimitive) noexcept {
    std::uint32_t r = 0;
    std::uint32_t aa = a;
    std::uint32_t bb = b;
    while (bb != 0) {
        if ((bb & 1U) != 0) {
            r ^= aa;
        }
        bb >>= 1U;
        aa <<= 1U;
        if ((aa & 0x100U) != 0) {
            aa ^= polynomial;
        }
    }
    return static_cast<std::uint8_t>(r);
}

[[nodiscard]] constexpr std::uint8_t add(std::uint8_t a, std::uint8_t b) noexcept {
    return static_cast<std::uint8_t>(a ^ b);
}

[[nodiscard]] constexpr std::uint8_t mul(std::uint8_t a, std::uint8_t b) noexcept {
    if (a == 0 || b == 0) {
        return 0;
    }
    return kTables.exp[static_cast<std::size_t>(kTables.log[a]) + kTables.log[b]];
}

/// α^e for any integer e.
[[nodiscard]] constexpr std::uint8_t exp(std::int32_t e) noexcept {
    std::int32_t m = e % kOrder;
    if (m < 0) {
        m += kOrder;
    }
    return kTables.exp[static_cast<std::size_t>(m)];
}

/// Precondition a != 0 (returns 0 for a == 0).
[[nodiscard]] constexpr std::uint8_t log(std::uint8_t a) noexcept { return kTables.log[a]; }

/// Precondition a != 0 (returns 0 for a == 0).
[[nodiscard]] constexpr std::uint8_t inv(std::uint8_t a) noexcept {
    if (a == 0) {
        return 0;
    }
    return kTables.exp[static_cast<std::size_t>(kOrder - kTables.log[a])];
}

/// Precondition b != 0 (returns 0 for b == 0).
[[nodiscard]] constexpr std::uint8_t div(std::uint8_t a, std::uint8_t b) noexcept {
    if (a == 0 || b == 0) {
        return 0;
    }
    return kTables.exp[static_cast<std::size_t>(kTables.log[a]) + static_cast<std::size_t>(kOrder) -
                       kTables.log[b]];
}

/// a^e (0^0 = 1, 0^e = 0 for e != 0); negative exponents invert.
[[nodiscard]] constexpr std::uint8_t pow(std::uint8_t a, std::int32_t e) noexcept {
    if (e == 0) {
        return 1;
    }
    if (a == 0) {
        return 0;
    }
    const std::int64_t le = static_cast<std::int64_t>(kTables.log[a]) * e;
    std::int64_t m = le % kOrder;
    if (m < 0) {
        m += kOrder;
    }
    return kTables.exp[static_cast<std::size_t>(m)];
}

/// Horner evaluation of a polynomial stored highest degree first.
[[nodiscard]] constexpr std::uint8_t evalHighFirst(std::span<const std::uint8_t> poly, std::uint8_t x) noexcept {
    std::uint8_t r = 0;
    for (const std::uint8_t c : poly) {
        r = static_cast<std::uint8_t>(mul(r, x) ^ c);
    }
    return r;
}

/// Horner evaluation of a polynomial stored lowest degree first.
[[nodiscard]] constexpr std::uint8_t evalLowFirst(std::span<const std::uint8_t> poly, std::uint8_t x) noexcept {
    std::uint8_t r = 0;
    for (std::size_t i = poly.size(); i-- > 0;) {
        r = static_cast<std::uint8_t>(mul(r, x) ^ poly[i]);
    }
    return r;
}

namespace detail {
[[nodiscard]] constexpr bool verifyTables() noexcept {
    for (std::uint32_t a = 0; a < 256; a += 7) {
        for (std::uint32_t b = 0; b < 256; b += 5) {
            const auto x = static_cast<std::uint8_t>(a);
            const auto y = static_cast<std::uint8_t>(b);
            if (mul(x, y) != multiplySlow(x, y)) {
                return false;
            }
        }
    }
    for (std::uint32_t a = 1; a < 256; ++a) {
        const auto x = static_cast<std::uint8_t>(a);
        if (mul(x, inv(x)) != 1) {
            return false;
        }
    }
    return true;
}
static_assert(verifyTables(), "GF(2^8) tables disagree with reference arithmetic");
} // namespace detail

} // namespace gf256

/// IGaloisField implementation over the constexpr QR tables (stateless).
class PMVISION_API GaloisField256 final : public IGaloisField {
public:
    GaloisField256() noexcept = default;
    ~GaloisField256() override;

    [[nodiscard]] std::uint16_t primitivePolynomial() const noexcept override;
    [[nodiscard]] std::uint8_t generatorBase() const noexcept override;
    [[nodiscard]] std::uint8_t multiply(std::uint8_t a, std::uint8_t b) const noexcept override;
    [[nodiscard]] std::uint8_t divide(std::uint8_t a, std::uint8_t b) const noexcept override;
    [[nodiscard]] std::uint8_t inverse(std::uint8_t a) const noexcept override;
    [[nodiscard]] std::uint8_t exp(std::int32_t e) const noexcept override;
    [[nodiscard]] std::uint8_t log(std::uint8_t a) const noexcept override;
    [[nodiscard]] std::uint8_t pow(std::uint8_t a, std::int32_t e) const noexcept override;
    [[nodiscard]] std::span<const std::uint8_t, 512> expTable() const noexcept override;
    [[nodiscard]] std::span<const std::uint8_t, 256> logTable() const noexcept override;

    /// Shared stateless instance.
    [[nodiscard]] static const GaloisField256& instance() noexcept;
};

} // namespace pmvision
