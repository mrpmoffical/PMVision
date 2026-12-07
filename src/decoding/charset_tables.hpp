// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Internal: code page tables for CharsetConverter (generated data in
// charset_tables.cpp, see tools/gen_charset_tables.py).

#include <cstdint>

#ifndef PMVISION_CJK_CHARSETS
#define PMVISION_CJK_CHARSETS 1
#endif

namespace pmvision::charset {

/// High half (0x80..0xFF) of a single-byte code page -> UTF-16 (0 = unmapped).
using SingleByteTable = std::uint16_t[128];

enum class SingleByteCharset : std::uint8_t {
    Cp437,
    Iso8859_2, Iso8859_3, Iso8859_4, Iso8859_5, Iso8859_6, Iso8859_7, Iso8859_8, Iso8859_9,
    Iso8859_10, Iso8859_11, Iso8859_13, Iso8859_14, Iso8859_15, Iso8859_16,
    Cp1250, Cp1251, Cp1252, Cp1256
};

enum class DoubleByteCharset : std::uint8_t { ShiftJis, Gbk, Big5, EucKr };

/// Dense two-byte table: values[(lead - leadMin) * rowLength + (trail - trailMin)].
struct DoubleByteTable {
    const std::uint16_t* values = nullptr;
    std::uint8_t leadMin = 0;
    std::uint8_t leadMax = 0;
    std::uint8_t trailMin = 0;
    std::uint8_t trailMax = 0;
    std::int32_t rowLength = 0;

    [[nodiscard]] bool available() const noexcept { return values != nullptr; }
    [[nodiscard]] bool isLead(std::uint8_t b) const noexcept { return available() && b >= leadMin && b <= leadMax; }
    /// UTF-16 code unit of (lead, trail), 0 if unmapped or out of range.
    [[nodiscard]] std::uint16_t lookup(std::uint8_t lead, std::uint8_t trail) const noexcept {
        if (!available() || lead < leadMin || lead > leadMax || trail < trailMin || trail > trailMax) {
            return 0;
        }
        return values[(lead - leadMin) * rowLength + (trail - trailMin)];
    }
};

[[nodiscard]] const SingleByteTable* singleByteTable(SingleByteCharset c) noexcept;
/// Empty table when the charset was compiled out (PMVISION_CJK_CHARSETS=0;
/// Shift JIS is always present because QR Kanji mode needs it).
[[nodiscard]] DoubleByteTable doubleByteTable(DoubleByteCharset c) noexcept;

} // namespace pmvision::charset
