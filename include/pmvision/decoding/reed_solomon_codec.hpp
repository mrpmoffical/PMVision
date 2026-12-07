// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/decoding/reed_solomon.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Longest RS code over GF(2^8).
inline constexpr std::size_t kRsMaxCodeLength = 255;

/// Reed-Solomon errors-and-erasures decoder over GF(2^8)/0x11D with
/// generator g(x) = Π_{i=0}^{ecc-1} (x - α^i) (QR convention, b = 0).
///
/// Pipeline:
///   1. Syndromes S_j = r(α^j), j = 0..ecc-1 (Horner, table multiply).
///   2. Erasure locator Γ(x) = Π (1 - X_k x), X_k = α^(n-1-pos).
///   3. Berlekamp-Massey initialised with Γ (errata locator Λ, Blahut's form).
///   4. Chien search over the n valid positions; root count must equal deg Λ.
///   5. Error evaluator Ω(x) = S(x) Λ(x) mod x^ecc; Forney magnitudes
///      e_k = X_k Ω(X_k^-1) / Λ'(X_k^-1).
///   6. Correction is verified by recomputing the syndromes; on any failure the
///      block is restored and TooManyErrors is returned (no miscorrection
///      leaves a non-codeword behind).
///
/// Capacity: 2e + f <= ecc. Stateless, thread-safe, allocation-free
/// (all work arrays are fixed-size locals, ~2 KB of stack).
class PMVISION_API ReedSolomonDecoder final : public IReedSolomonDecoder {
public:
    ReedSolomonDecoder() noexcept = default;
    ~ReedSolomonDecoder() override;

    /// Preconditions (else InvalidArgument): 0 < eccCount < block.size() <= 255,
    /// erasures unique, in range, and erasures.size() <= eccCount.
    [[nodiscard]] Result<RsDecodeStats> decode(std::span<std::uint8_t> block, std::size_t eccCount,
                                               std::span<const std::uint16_t> erasures) noexcept override;
};

/// Systematic RS encoder matching ReedSolomonDecoder (QR generator, b = 0).
class PMVISION_API ReedSolomonEncoder final : public IReedSolomonEncoder {
public:
    ReedSolomonEncoder() noexcept = default;
    ~ReedSolomonEncoder() override;

    /// Preconditions (else InvalidArgument): ecc non-empty, data non-empty,
    /// data.size() + ecc.size() <= 255.
    [[nodiscard]] Status encode(std::span<const std::uint8_t> data, std::span<std::uint8_t> ecc) noexcept override;
};

namespace rs {

/// Writes g(x) = Π_{i=0}^{eccCount-1} (x - α^i), highest degree first, into
/// out[0..eccCount] (out[0] == 1). Returns false if out is too small or
/// eccCount is 0 or > 254.
[[nodiscard]] PMVISION_API bool generatorPolynomial(std::size_t eccCount, std::span<std::uint8_t> out) noexcept;

/// Computes S_j = block(α^j) for j < syndromes.size(); returns true if all are zero.
[[nodiscard]] PMVISION_API bool computeSyndromes(std::span<const std::uint8_t> block,
                                                 std::span<std::uint8_t> syndromes) noexcept;

} // namespace rs

} // namespace pmvision
