// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/reed_solomon_codec.hpp"

#include <array>

#include "pmvision/decoding/gf256.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kPolyCapacity = 256; // degree <= 255

/// Polynomial with coefficients stored lowest degree first.
struct Poly {
    std::array<std::uint8_t, kPolyCapacity> c{};
    std::size_t size = 0; // number of stored coefficients (degree + 1, may contain leading zeros)

    [[nodiscard]] std::size_t degree() const noexcept {
        std::size_t d = size;
        while (d > 0 && c[d - 1] == 0) {
            --d;
        }
        return d == 0 ? 0 : d - 1;
    }
    [[nodiscard]] std::uint8_t eval(std::uint8_t x) const noexcept {
        return gf256::evalLowFirst(std::span<const std::uint8_t>{c.data(), size}, x);
    }
};

/// Λ'(x) evaluated at x (formal derivative in characteristic 2: only odd terms survive).
[[nodiscard]] std::uint8_t evalDerivative(const Poly& p, std::uint8_t x) noexcept {
    std::uint8_t r = 0;
    const std::uint8_t x2 = gf256::mul(x, x);
    std::uint8_t xp = 1; // x^(i-1) for odd i, stepping by x^2
    for (std::size_t i = 1; i < p.size; i += 2) {
        r = static_cast<std::uint8_t>(r ^ gf256::mul(p.c[i], xp));
        xp = gf256::mul(xp, x2);
    }
    return r;
}

[[nodiscard]] std::uint8_t positionLocator(std::size_t n, std::size_t pos) noexcept {
    return gf256::exp(static_cast<std::int32_t>(n - 1 - pos));
}

} // namespace

namespace rs {

bool generatorPolynomial(std::size_t eccCount, std::span<std::uint8_t> out) noexcept {
    if (eccCount == 0 || eccCount >= kRsMaxCodeLength || out.size() < eccCount + 1) {
        return false;
    }
    for (std::size_t i = 0; i <= eccCount; ++i) {
        out[i] = 0;
    }
    out[0] = 1;
    std::size_t len = 1;
    for (std::size_t i = 0; i < eccCount; ++i) {
        const std::uint8_t root = gf256::exp(static_cast<std::int32_t>(i));
        // g(x) <- g(x) * (x + root), highest degree first.
        for (std::size_t j = len; j > 0; --j) {
            out[j] = static_cast<std::uint8_t>(out[j] ^ gf256::mul(out[j - 1], root));
        }
        ++len;
    }
    return true;
}

bool computeSyndromes(std::span<const std::uint8_t> block, std::span<std::uint8_t> syndromes) noexcept {
    // S_j = Σ_i c_i α^(j·p_i), p_i = n-1-i, evaluated in the log domain.
    // Non-zero codewords are compacted first; then each syndrome is one pass of
    // independent (lookup, XOR, add, conditional-subtract) steps, which gives
    // the CPU instruction-level parallelism a Horner chain cannot.
    const std::size_t n = block.size() < kPolyCapacity ? block.size() : kPolyCapacity;
    const auto& expT = gf256::kTables.exp;
    const auto& logT = gf256::kTables.log;

    std::array<std::uint16_t, kPolyCapacity> cur{};  // log(c_i) + j * p_i (mod 255)
    std::array<std::uint16_t, kPolyCapacity> step{}; // p_i mod 255
    std::size_t count = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint8_t c = block[i];
        if (c != 0) {
            cur[count] = logT[c];
            step[count] = static_cast<std::uint16_t>((n - 1 - i) % 255U);
            ++count;
        }
    }
    std::uint8_t any = 0;
    for (std::size_t j = 0; j < syndromes.size(); ++j) {
        std::uint8_t acc = 0;
        for (std::size_t k = 0; k < count; ++k) {
            acc = static_cast<std::uint8_t>(acc ^ expT[cur[k]]);
            std::uint16_t e = static_cast<std::uint16_t>(cur[k] + step[k]);
            e = static_cast<std::uint16_t>(e >= 255U ? e - 255U : e);
            cur[k] = e;
        }
        syndromes[j] = acc;
        any = static_cast<std::uint8_t>(any | acc);
    }
    return any == 0;
}

} // namespace rs

// ---------------------------------------------------------------------------
// Decoder
// ---------------------------------------------------------------------------

ReedSolomonDecoder::~ReedSolomonDecoder() = default;

Result<RsDecodeStats> ReedSolomonDecoder::decode(std::span<std::uint8_t> block, std::size_t eccCount,
                                                 std::span<const std::uint16_t> erasures) noexcept {
    const std::size_t n = block.size();
    if (n == 0 || n > kRsMaxCodeLength || eccCount == 0 || eccCount >= n || erasures.size() > eccCount) {
        return ErrorCode::InvalidArgument;
    }
    std::array<bool, kPolyCapacity> isErasure{};
    for (const std::uint16_t e : erasures) {
        if (e >= n || isErasure[e]) {
            return ErrorCode::InvalidArgument;
        }
        isErasure[e] = true;
    }

    // 1. Syndromes.
    std::array<std::uint8_t, kPolyCapacity> syn{};
    if (rs::computeSyndromes(block, std::span<std::uint8_t>{syn.data(), eccCount})) {
        return RsDecodeStats{};
    }

    // 2. Erasure locator Γ(x).
    const std::size_t f = erasures.size();
    Poly lambda;
    lambda.c[0] = 1;
    lambda.size = 1;
    for (const std::uint16_t e : erasures) {
        const std::uint8_t x = positionLocator(n, e);
        for (std::size_t i = lambda.size; i > 0; --i) {
            lambda.c[i] = static_cast<std::uint8_t>(lambda.c[i] ^ gf256::mul(x, lambda.c[i - 1]));
        }
        ++lambda.size;
    }

    // 3. Berlekamp-Massey with erasure initialisation.
    Poly b = lambda;
    std::size_t l = f;
    for (std::size_t k = f; k < eccCount; ++k) {
        std::uint8_t delta = 0;
        for (std::size_t i = 0; i < lambda.size && i <= k; ++i) {
            delta = static_cast<std::uint8_t>(delta ^ gf256::mul(lambda.c[i], syn[k - i]));
        }
        // B <- x * B
        if (b.size >= kPolyCapacity) {
            return ErrorCode::TooManyErrors;
        }
        for (std::size_t i = b.size; i > 0; --i) {
            b.c[i] = b.c[i - 1];
        }
        b.c[0] = 0;
        ++b.size;

        if (delta == 0) {
            continue;
        }
        Poly t = lambda;
        if (b.size > t.size) {
            t.size = b.size;
        }
        for (std::size_t i = 0; i < b.size; ++i) {
            t.c[i] = static_cast<std::uint8_t>(t.c[i] ^ gf256::mul(delta, b.c[i]));
        }
        if (2 * l <= k + f) {
            const std::uint8_t invDelta = gf256::inv(delta);
            b = lambda;
            for (std::size_t i = 0; i < b.size; ++i) {
                b.c[i] = gf256::mul(b.c[i], invDelta);
            }
            l = k + 1 + f - l;
        }
        lambda = t;
    }

    const std::size_t degree = lambda.degree();
    if (degree != l || l > eccCount || l < f || 2 * (l - f) + f > eccCount) {
        return ErrorCode::TooManyErrors;
    }

    // 4. Chien search.
    std::array<std::uint16_t, kPolyCapacity> positions{};
    std::size_t rootCount = 0;
    for (std::size_t pos = 0; pos < n; ++pos) {
        const std::uint8_t xInv = gf256::exp(-static_cast<std::int32_t>(n - 1 - pos));
        if (lambda.eval(xInv) == 0) {
            positions[rootCount++] = static_cast<std::uint16_t>(pos);
        }
    }
    if (rootCount != degree) {
        return ErrorCode::TooManyErrors;
    }

    // 5. Ω(x) = S(x) Λ(x) mod x^ecc, then Forney.
    Poly omega;
    omega.size = eccCount;
    for (std::size_t i = 0; i < eccCount; ++i) {
        std::uint8_t acc = 0;
        for (std::size_t j = 0; j <= i && j < lambda.size; ++j) {
            acc = static_cast<std::uint8_t>(acc ^ gf256::mul(lambda.c[j], syn[i - j]));
        }
        omega.c[i] = acc;
    }

    std::array<std::uint8_t, kPolyCapacity> magnitudes{};
    for (std::size_t r = 0; r < rootCount; ++r) {
        const std::size_t pos = positions[r];
        const std::uint8_t x = positionLocator(n, pos);
        const std::uint8_t xInv = gf256::inv(x);
        const std::uint8_t denom = evalDerivative(lambda, xInv);
        if (denom == 0) {
            return ErrorCode::TooManyErrors;
        }
        magnitudes[r] = gf256::mul(x, gf256::div(omega.eval(xInv), denom));
    }

    // 6. Apply, verify, roll back on failure.
    RsDecodeStats stats;
    for (std::size_t r = 0; r < rootCount; ++r) {
        const std::size_t pos = positions[r];
        block[pos] = static_cast<std::uint8_t>(block[pos] ^ magnitudes[r]);
        if (magnitudes[r] != 0) {
            if (isErasure[pos]) {
                ++stats.erasuresCorrected;
            } else {
                ++stats.errorsCorrected;
            }
        }
    }
    if (!rs::computeSyndromes(block, std::span<std::uint8_t>{syn.data(), eccCount})) {
        for (std::size_t r = 0; r < rootCount; ++r) {
            const std::size_t pos = positions[r];
            block[pos] = static_cast<std::uint8_t>(block[pos] ^ magnitudes[r]);
        }
        return ErrorCode::TooManyErrors;
    }
    return stats;
}

// ---------------------------------------------------------------------------
// Encoder
// ---------------------------------------------------------------------------

ReedSolomonEncoder::~ReedSolomonEncoder() = default;

Status ReedSolomonEncoder::encode(std::span<const std::uint8_t> data, std::span<std::uint8_t> ecc) noexcept {
    const std::size_t m = ecc.size();
    if (m == 0 || data.empty() || data.size() + m > kRsMaxCodeLength) {
        return ErrorCode::InvalidArgument;
    }
    std::array<std::uint8_t, kPolyCapacity> gen{};
    if (!rs::generatorPolynomial(m, gen)) {
        return ErrorCode::InvalidArgument;
    }
    for (std::uint8_t& r : ecc) {
        r = 0;
    }
    // LFSR division of data(x) * x^m by g(x); g is monic (gen[0] == 1).
    for (const std::uint8_t d : data) {
        const auto factor = static_cast<std::uint8_t>(d ^ ecc[0]);
        for (std::size_t j = 0; j + 1 < m; ++j) {
            ecc[j] = static_cast<std::uint8_t>(ecc[j + 1] ^ gf256::mul(gen[j + 1], factor));
        }
        ecc[m - 1] = gf256::mul(gen[m], factor);
    }
    return Status::ok();
}

} // namespace pmvision
