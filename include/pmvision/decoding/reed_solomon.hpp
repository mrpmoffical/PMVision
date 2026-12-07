// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/core/status.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Maximum EC codewords in one QR block (ISO/IEC 18004 Table 9: 30).
inline constexpr std::size_t kMaxEcCodewordsPerBlock = 30;
/// Maximum total codewords in one QR block (data + EC).
inline constexpr std::size_t kMaxBlockCodewords = 153;

struct RsDecodeStats {
    std::uint16_t errorsCorrected = 0;
    std::uint16_t erasuresCorrected = 0;
};

/// Reed-Solomon decoder over GF(2^8): syndromes, Berlekamp-Massey (with
/// erasure initialisation), Chien search and Forney. Corrects up to
/// 2e + f <= eccCount (e errors, f erasures). In-place, allocation-free.
class PMVISION_API IReedSolomonDecoder {
public:
    virtual ~IReedSolomonDecoder();
    IReedSolomonDecoder(const IReedSolomonDecoder&) = delete;
    IReedSolomonDecoder& operator=(const IReedSolomonDecoder&) = delete;
    IReedSolomonDecoder(IReedSolomonDecoder&&) = delete;
    IReedSolomonDecoder& operator=(IReedSolomonDecoder&&) = delete;

    /// `block` = data codewords followed by `eccCount` EC codewords, highest
    /// degree first (QR order). `erasures` are indices into `block`.
    /// Returns TooManyErrors if the block is uncorrectable; `block` is left
    /// unmodified in that case.
    [[nodiscard]] virtual Result<RsDecodeStats> decode(std::span<std::uint8_t> block, std::size_t eccCount,
                                                       std::span<const std::uint16_t> erasures) noexcept = 0;

protected:
    IReedSolomonDecoder() = default;
};

/// Systematic RS encoder (used by the synthetic test generator and tests).
class PMVISION_API IReedSolomonEncoder {
public:
    virtual ~IReedSolomonEncoder();
    IReedSolomonEncoder(const IReedSolomonEncoder&) = delete;
    IReedSolomonEncoder& operator=(const IReedSolomonEncoder&) = delete;
    IReedSolomonEncoder(IReedSolomonEncoder&&) = delete;
    IReedSolomonEncoder& operator=(IReedSolomonEncoder&&) = delete;

    /// Writes ecc.size() EC codewords for `data`.
    [[nodiscard]] virtual Status encode(std::span<const std::uint8_t> data,
                                        std::span<std::uint8_t> ecc) noexcept = 0;

protected:
    IReedSolomonEncoder() = default;
};

} // namespace pmvision
