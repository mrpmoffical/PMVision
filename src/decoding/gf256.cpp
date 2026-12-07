// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/gf256.hpp"

namespace pmvision {

GaloisField256::~GaloisField256() = default;

std::uint16_t GaloisField256::primitivePolynomial() const noexcept { return gf256::kQrPrimitive; }
std::uint8_t GaloisField256::generatorBase() const noexcept { return 0; }
std::uint8_t GaloisField256::multiply(std::uint8_t a, std::uint8_t b) const noexcept { return gf256::mul(a, b); }
std::uint8_t GaloisField256::divide(std::uint8_t a, std::uint8_t b) const noexcept { return gf256::div(a, b); }
std::uint8_t GaloisField256::inverse(std::uint8_t a) const noexcept { return gf256::inv(a); }
std::uint8_t GaloisField256::exp(std::int32_t e) const noexcept { return gf256::exp(e); }
std::uint8_t GaloisField256::log(std::uint8_t a) const noexcept { return gf256::log(a); }
std::uint8_t GaloisField256::pow(std::uint8_t a, std::int32_t e) const noexcept { return gf256::pow(a, e); }

std::span<const std::uint8_t, 512> GaloisField256::expTable() const noexcept {
    return std::span<const std::uint8_t, 512>{gf256::kTables.exp};
}
std::span<const std::uint8_t, 256> GaloisField256::logTable() const noexcept {
    return std::span<const std::uint8_t, 256>{gf256::kTables.log};
}

const GaloisField256& GaloisField256::instance() noexcept {
    static const GaloisField256 field;
    return field;
}

} // namespace pmvision
