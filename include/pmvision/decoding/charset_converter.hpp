// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Pseudo designator: no ECI header precedes the segment.
inline constexpr std::uint32_t kEciNone = 0xFFFFFFFFU;
/// ECI 000899: 8-bit binary data, passed through unchanged.
inline constexpr std::uint32_t kEciBinary = 899U;

/// Interpretation of Byte-mode data when no ECI is in effect.
enum class DefaultByteCharset : std::uint8_t {
    Iso8859_1,   ///< Strict ISO/IEC 18004:2015 reading.
    Utf8IfValid  ///< UTF-8 when the bytes form valid UTF-8, otherwise ISO 8859-1.
};

struct CharsetConverterOptions {
    /// Most encoders in the field write UTF-8 without an ECI header, so the
    /// tolerant reading is the default; ISO 8859-1 text that happens to be
    /// valid UTF-8 (non-ASCII sequences such as "Ã©") is the only ambiguity.
    DefaultByteCharset defaultByteCharset = DefaultByteCharset::Utf8IfValid;
};

/// Table-driven ECI -> UTF-8 converter. Supported designators:
///   0, 2 (CP437), 1, 3 (ISO 8859-1), 4..13, 15..18 (ISO 8859-2..11, 13..16),
///   20 (Shift JIS), 21..24 (Windows-1250/1251/1252/1256), 25 (UTF-16BE),
///   26 (UTF-8), 27 (ISO 646 / ASCII), 28 (Big5), 29 (GBK subset of
///   GB 18030; four-byte GB 18030 sequences are not mapped), 30 (EUC-KR),
///   899 (binary, unchanged).
/// 28..30 require PMVISION_CJK_CHARSETS (default ON); otherwise, and for
/// any other designator, UnsupportedFeature is returned.
/// Unmappable bytes become U+FFFD. Stateless, thread-safe, no allocation.
class PMVISION_API CharsetConverter final : public ICharsetConverter {
public:
    explicit CharsetConverter(const CharsetConverterOptions& options = {}) noexcept;
    ~CharsetConverter() override;

    [[nodiscard]] Result<std::size_t> toUtf8(std::uint32_t eciDesignator, std::span<const std::uint8_t> input,
                                             std::span<std::uint8_t> output) const noexcept override;
    [[nodiscard]] Result<std::size_t> kanjiToUtf8(std::uint16_t qrKanjiValue,
                                                  std::span<std::uint8_t> output) const noexcept override;

    /// True if `designator` can be converted by this build.
    [[nodiscard]] static bool supports(std::uint32_t designator) noexcept;
    /// Shift JIS code of a 13-bit QR Kanji value (ISO/IEC 18004 8.4.5), 0 if invalid.
    [[nodiscard]] static std::uint16_t kanjiToShiftJis(std::uint16_t qrKanjiValue) noexcept;
    /// True if `bytes` is well-formed UTF-8 (no overlongs, surrogates or > U+10FFFF).
    [[nodiscard]] static bool isValidUtf8(std::span<const std::uint8_t> bytes) noexcept;

private:
    CharsetConverterOptions options_;
};

} // namespace pmvision
