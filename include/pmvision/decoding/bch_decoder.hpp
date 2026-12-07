// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/status.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

struct BchDecodeResult {
    std::uint32_t data = 0;      ///< Recovered data bits (5 for format, 6 for version).
    std::uint8_t bitErrors = 0;  ///< Hamming distance to the chosen codeword.
};

/// Decoder for the short BCH codes protecting QR metadata:
///   * BCH(15,5), generator 0x537, XOR mask 0x5412 — format information.
///   * BCH(18,6), generator 0x1F25 — version information (versions 7..40).
/// Both have minimum distance >= 7 and correct up to 3 bit errors.
class PMVISION_API IBchDecoder {
public:
    virtual ~IBchDecoder();
    IBchDecoder(const IBchDecoder&) = delete;
    IBchDecoder& operator=(const IBchDecoder&) = delete;
    IBchDecoder(IBchDecoder&&) = delete;
    IBchDecoder& operator=(IBchDecoder&&) = delete;

    [[nodiscard]] virtual std::uint8_t codeLength() const noexcept = 0;
    [[nodiscard]] virtual std::uint8_t dataLength() const noexcept = 0;
    [[nodiscard]] virtual std::uint8_t correctableErrors() const noexcept = 0;

    /// Encodes `data` (including the format mask where applicable).
    [[nodiscard]] virtual std::uint32_t encode(std::uint32_t data) const noexcept = 0;
    /// Decodes one received word. NotFound if more than correctableErrors().
    [[nodiscard]] virtual Result<BchDecodeResult> decode(std::uint32_t received) const noexcept = 0;
    /// Decodes two independent copies (QR stores format/version info twice)
    /// and returns the best joint match.
    [[nodiscard]] virtual Result<BchDecodeResult> decodePair(std::uint32_t copyA,
                                                             std::uint32_t copyB) const noexcept = 0;

protected:
    IBchDecoder() = default;
};

} // namespace pmvision
