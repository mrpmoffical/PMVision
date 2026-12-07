// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/export.hpp"

namespace pmvision {

/// Arithmetic in GF(2^8). The production implementation (Phase 2) is
/// generated entirely at compile time (constexpr exp/log tables for the QR
/// primitive polynomial x^8 + x^4 + x^3 + x^2 + 1 = 0x11D, generator α = 2).
///
/// The virtual interface exists for dependency injection and testing; hot
/// loops in the Reed-Solomon decoder use the table spans directly to avoid
/// per-element virtual dispatch.
class PMVISION_API IGaloisField {
public:
    virtual ~IGaloisField();
    IGaloisField(const IGaloisField&) = delete;
    IGaloisField& operator=(const IGaloisField&) = delete;
    IGaloisField(IGaloisField&&) = delete;
    IGaloisField& operator=(IGaloisField&&) = delete;

    [[nodiscard]] virtual std::uint16_t primitivePolynomial() const noexcept = 0;
    [[nodiscard]] virtual std::uint8_t generatorBase() const noexcept = 0; ///< b in g(x) = Π (x - α^(b+i)); 0 for QR.

    [[nodiscard]] virtual std::uint8_t multiply(std::uint8_t a, std::uint8_t b) const noexcept = 0;
    /// Precondition b != 0; returns 0 for b == 0.
    [[nodiscard]] virtual std::uint8_t divide(std::uint8_t a, std::uint8_t b) const noexcept = 0;
    /// Precondition a != 0; returns 0 for a == 0.
    [[nodiscard]] virtual std::uint8_t inverse(std::uint8_t a) const noexcept = 0;
    /// α^e for any e (reduced mod 255).
    [[nodiscard]] virtual std::uint8_t exp(std::int32_t e) const noexcept = 0;
    /// log_α(a); precondition a != 0; returns 0 for a == 0.
    [[nodiscard]] virtual std::uint8_t log(std::uint8_t a) const noexcept = 0;
    [[nodiscard]] virtual std::uint8_t pow(std::uint8_t a, std::int32_t e) const noexcept = 0;

    /// exp table doubled to 512 entries so exp[log a + log b] needs no modulo.
    [[nodiscard]] virtual std::span<const std::uint8_t, 512> expTable() const noexcept = 0;
    [[nodiscard]] virtual std::span<const std::uint8_t, 256> logTable() const noexcept = 0;

    /// Addition and subtraction are XOR in characteristic 2.
    [[nodiscard]] static constexpr std::uint8_t add(std::uint8_t a, std::uint8_t b) noexcept {
        return static_cast<std::uint8_t>(a ^ b);
    }

protected:
    IGaloisField() = default;
};

} // namespace pmvision
