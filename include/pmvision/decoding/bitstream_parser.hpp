// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <span>

#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// ISO/IEC 18004 data bitstream parser (clause 7.4): Numeric, Alphanumeric,
/// Byte, Kanji, ECI (1/2/3-byte designators), Structured Append, FNC1 in
/// first and second position. Text is converted to UTF-8 through the
/// injected ICharsetConverter; in FNC1 mode '%' in Alphanumeric segments
/// becomes GS (0x1D) and "%%" becomes '%' (clause 7.4.8.1).
///
/// Strict: an illegal mode indicator, an out-of-range digit group, a
/// character count running past the end of the data, or Structured Append
/// not in first position yields BitstreamCorrupt. A missing terminator at
/// the very end of the data is legal. Fills segments, payload,
/// structuredAppend and fnc1 of `out` (other fields are left untouched).
class PMVISION_API BitstreamParser final : public IBitstreamParser {
public:
    explicit BitstreamParser(const ICharsetConverter& charset) noexcept;
    ~BitstreamParser() override;

    [[nodiscard]] Status parse(std::span<const std::uint8_t> dataCodewords, std::int32_t version,
                               QrDecodeResult& out) noexcept override;

private:
    const ICharsetConverter& charset_;
};

} // namespace pmvision
