// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/charset_converter.hpp"

#include "charset_tables.hpp"

namespace pmvision {

namespace {

constexpr std::uint32_t kReplacement = 0xFFFDU;

/// Bounded UTF-8 writer: records overflow instead of writing past the end.
class Utf8Writer {
public:
    explicit Utf8Writer(std::span<std::uint8_t> out) noexcept : out_(out) {}

    void put(std::uint32_t cp) noexcept {
        if (cp > 0x10FFFFU || (cp >= 0xD800U && cp <= 0xDFFFU)) {
            cp = kReplacement;
        }
        if (cp < 0x80U) {
            byte(cp);
        } else if (cp < 0x800U) {
            byte(0xC0U | (cp >> 6U));
            byte(0x80U | (cp & 0x3FU));
        } else if (cp < 0x10000U) {
            byte(0xE0U | (cp >> 12U));
            byte(0x80U | ((cp >> 6U) & 0x3FU));
            byte(0x80U | (cp & 0x3FU));
        } else {
            byte(0xF0U | (cp >> 18U));
            byte(0x80U | ((cp >> 12U) & 0x3FU));
            byte(0x80U | ((cp >> 6U) & 0x3FU));
            byte(0x80U | (cp & 0x3FU));
        }
    }
    void raw(std::uint8_t b) noexcept { byte(b); }

    [[nodiscard]] Result<std::size_t> result() const noexcept {
        if (overflow_) {
            return ErrorCode::OutOfMemory;
        }
        return size_;
    }

private:
    void byte(std::uint32_t v) noexcept {
        if (size_ >= out_.size()) {
            overflow_ = true;
            return;
        }
        out_[size_++] = static_cast<std::uint8_t>(v);
    }

    std::span<std::uint8_t> out_;
    std::size_t size_ = 0;
    bool overflow_ = false;
};

/// Length of the well-formed UTF-8 sequence at `in[i]`, 0 if ill-formed.
[[nodiscard]] std::size_t utf8SequenceLength(std::span<const std::uint8_t> in, std::size_t i) noexcept {
    const std::uint8_t b0 = in[i];
    if (b0 < 0x80U) {
        return 1;
    }
    std::size_t len = 0;
    std::uint8_t lo = 0x80U;
    std::uint8_t hi = 0xBFU;
    if (b0 >= 0xC2U && b0 <= 0xDFU) {
        len = 2;
    } else if (b0 >= 0xE0U && b0 <= 0xEFU) {
        len = 3;
        lo = b0 == 0xE0U ? 0xA0U : 0x80U; // no overlongs
        hi = b0 == 0xEDU ? 0x9FU : 0xBFU; // no surrogates
    } else if (b0 >= 0xF0U && b0 <= 0xF4U) {
        len = 4;
        lo = b0 == 0xF0U ? 0x90U : 0x80U;
        hi = b0 == 0xF4U ? 0x8FU : 0xBFU; // <= U+10FFFF
    } else {
        return 0;
    }
    if (i + len > in.size()) {
        return 0;
    }
    if (in[i + 1] < lo || in[i + 1] > hi) {
        return 0;
    }
    for (std::size_t k = 2; k < len; ++k) {
        if (in[i + k] < 0x80U || in[i + k] > 0xBFU) {
            return 0;
        }
    }
    return len;
}

void convertUtf8(std::span<const std::uint8_t> in, Utf8Writer& w) noexcept {
    std::size_t i = 0;
    while (i < in.size()) {
        const std::size_t len = utf8SequenceLength(in, i);
        if (len == 0) {
            w.put(kReplacement);
            ++i;
            continue;
        }
        for (std::size_t k = 0; k < len; ++k) {
            w.raw(in[i + k]);
        }
        i += len;
    }
}

void convertLatin1(std::span<const std::uint8_t> in, Utf8Writer& w) noexcept {
    for (const std::uint8_t b : in) {
        w.put(b);
    }
}

void convertAscii(std::span<const std::uint8_t> in, Utf8Writer& w) noexcept {
    for (const std::uint8_t b : in) {
        w.put(b < 0x80U ? b : kReplacement);
    }
}

void convertSingleByte(const charset::SingleByteTable& table, std::span<const std::uint8_t> in,
                       Utf8Writer& w) noexcept {
    for (const std::uint8_t b : in) {
        if (b < 0x80U) {
            w.put(b);
        } else {
            const std::uint16_t u = table[b - 0x80U];
            w.put(u != 0 ? u : kReplacement);
        }
    }
}

void convertUtf16Be(std::span<const std::uint8_t> in, Utf8Writer& w) noexcept {
    std::size_t i = 0;
    while (i + 1 < in.size()) {
        const std::uint32_t u = (static_cast<std::uint32_t>(in[i]) << 8U) | in[i + 1];
        i += 2;
        if (u >= 0xD800U && u <= 0xDBFFU && i + 1 < in.size()) {
            const std::uint32_t lo = (static_cast<std::uint32_t>(in[i]) << 8U) | in[i + 1];
            if (lo >= 0xDC00U && lo <= 0xDFFFU) {
                i += 2;
                w.put(0x10000U + ((u - 0xD800U) << 10U) + (lo - 0xDC00U));
                continue;
            }
        }
        w.put(u); // lone surrogates are replaced inside put()
    }
    if (i < in.size()) {
        w.put(kReplacement); // odd trailing byte
    }
}

/// Generic double-byte code page: bytes < 0x80 are ASCII; `singleByte`
/// handles additional single-byte ranges (Shift JIS half-width katakana).
template <typename SingleByte>
void convertDoubleByte(const charset::DoubleByteTable& t, std::span<const std::uint8_t> in, Utf8Writer& w,
                       SingleByte&& singleByte) noexcept {
    std::size_t i = 0;
    while (i < in.size()) {
        const std::uint8_t b = in[i];
        if (b < 0x80U) {
            w.put(b);
            ++i;
            continue;
        }
        const std::uint32_t single = singleByte(b);
        if (single != 0) {
            w.put(single);
            ++i;
            continue;
        }
        if (t.isLead(b) && i + 1 < in.size()) {
            const std::uint16_t u = t.lookup(b, in[i + 1]);
            if (u != 0) {
                w.put(u);
                i += 2;
                continue;
            }
        }
        w.put(kReplacement);
        ++i;
    }
}

[[nodiscard]] std::uint32_t shiftJisSingle(std::uint8_t b) noexcept {
    return (b >= 0xA1U && b <= 0xDFU) ? 0xFF61U + (b - 0xA1U) : 0U; // JIS X 0201 katakana
}

[[nodiscard]] std::uint32_t noSingle(std::uint8_t /*b*/) noexcept { return 0U; }

struct EciEntry {
    enum class Kind : std::uint8_t { Cp437, Latin1, Single, ShiftJis, Utf16Be, Utf8, Ascii, Double, Binary, None };
    Kind kind = Kind::None;
    charset::SingleByteCharset single = charset::SingleByteCharset::Cp437;
    charset::DoubleByteCharset dbl = charset::DoubleByteCharset::ShiftJis;
};

[[nodiscard]] EciEntry lookupEci(std::uint32_t eci) noexcept {
    using K = EciEntry::Kind;
    using S = charset::SingleByteCharset;
    using D = charset::DoubleByteCharset;
    switch (eci) {
    case 0:
    case 2: return {K::Single, S::Cp437, D::ShiftJis};
    case 1:
    case 3: return {K::Latin1, S::Cp437, D::ShiftJis};
    case 4: return {K::Single, S::Iso8859_2, D::ShiftJis};
    case 5: return {K::Single, S::Iso8859_3, D::ShiftJis};
    case 6: return {K::Single, S::Iso8859_4, D::ShiftJis};
    case 7: return {K::Single, S::Iso8859_5, D::ShiftJis};
    case 8: return {K::Single, S::Iso8859_6, D::ShiftJis};
    case 9: return {K::Single, S::Iso8859_7, D::ShiftJis};
    case 10: return {K::Single, S::Iso8859_8, D::ShiftJis};
    case 11: return {K::Single, S::Iso8859_9, D::ShiftJis};
    case 12: return {K::Single, S::Iso8859_10, D::ShiftJis};
    case 13: return {K::Single, S::Iso8859_11, D::ShiftJis};
    case 15: return {K::Single, S::Iso8859_13, D::ShiftJis};
    case 16: return {K::Single, S::Iso8859_14, D::ShiftJis};
    case 17: return {K::Single, S::Iso8859_15, D::ShiftJis};
    case 18: return {K::Single, S::Iso8859_16, D::ShiftJis};
    case 20: return {K::ShiftJis, S::Cp437, D::ShiftJis};
    case 21: return {K::Single, S::Cp1250, D::ShiftJis};
    case 22: return {K::Single, S::Cp1251, D::ShiftJis};
    case 23: return {K::Single, S::Cp1252, D::ShiftJis};
    case 24: return {K::Single, S::Cp1256, D::ShiftJis};
    case 25: return {K::Utf16Be, S::Cp437, D::ShiftJis};
    case 26: return {K::Utf8, S::Cp437, D::ShiftJis};
    case 27: return {K::Ascii, S::Cp437, D::ShiftJis};
    case 28: return {K::Double, S::Cp437, D::Big5};
    case 29: return {K::Double, S::Cp437, D::Gbk};
    case 30: return {K::Double, S::Cp437, D::EucKr};
    case kEciBinary: return {K::Binary, S::Cp437, D::ShiftJis};
    default: return {};
    }
}

} // namespace

CharsetConverter::CharsetConverter(const CharsetConverterOptions& options) noexcept : options_(options) {}
CharsetConverter::~CharsetConverter() = default;

bool CharsetConverter::supports(std::uint32_t designator) noexcept {
    if (designator == kEciNone) {
        return true;
    }
    const EciEntry e = lookupEci(designator);
    if (e.kind == EciEntry::Kind::None) {
        return false;
    }
    return e.kind != EciEntry::Kind::Double || charset::doubleByteTable(e.dbl).available();
}

bool CharsetConverter::isValidUtf8(std::span<const std::uint8_t> bytes) noexcept {
    std::size_t i = 0;
    while (i < bytes.size()) {
        const std::size_t len = utf8SequenceLength(bytes, i);
        if (len == 0) {
            return false;
        }
        i += len;
    }
    return true;
}

std::uint16_t CharsetConverter::kanjiToShiftJis(std::uint16_t qrKanjiValue) noexcept {
    if (qrKanjiValue > 0x1FFFU) {
        return 0;
    }
    const std::uint32_t c = ((static_cast<std::uint32_t>(qrKanjiValue) / 0xC0U) << 8U) | (qrKanjiValue % 0xC0U);
    const std::uint32_t sjis = c + 0x8140U <= 0x9FFCU ? c + 0x8140U : c + 0xC140U;
    return sjis <= 0xFFFFU ? static_cast<std::uint16_t>(sjis) : std::uint16_t{0};
}

Result<std::size_t> CharsetConverter::kanjiToUtf8(std::uint16_t qrKanjiValue,
                                                  std::span<std::uint8_t> output) const noexcept {
    const std::uint16_t sjis = kanjiToShiftJis(qrKanjiValue);
    Utf8Writer w(output);
    const std::uint16_t u = charset::doubleByteTable(charset::DoubleByteCharset::ShiftJis)
                                .lookup(static_cast<std::uint8_t>(sjis >> 8U), static_cast<std::uint8_t>(sjis & 0xFFU));
    w.put(u != 0 ? u : kReplacement);
    return w.result();
}

Result<std::size_t> CharsetConverter::toUtf8(std::uint32_t eciDesignator, std::span<const std::uint8_t> input,
                                             std::span<std::uint8_t> output) const noexcept {
    Utf8Writer w(output);
    if (eciDesignator == kEciNone) {
        if (options_.defaultByteCharset == DefaultByteCharset::Utf8IfValid && isValidUtf8(input)) {
            convertUtf8(input, w);
        } else {
            convertLatin1(input, w);
        }
        return w.result();
    }
    const EciEntry e = lookupEci(eciDesignator);
    switch (e.kind) {
    case EciEntry::Kind::None: return ErrorCode::UnsupportedFeature;
    case EciEntry::Kind::Cp437:
    case EciEntry::Kind::Single: convertSingleByte(*charset::singleByteTable(e.single), input, w); break;
    case EciEntry::Kind::Latin1: convertLatin1(input, w); break;
    case EciEntry::Kind::ShiftJis:
        convertDoubleByte(charset::doubleByteTable(charset::DoubleByteCharset::ShiftJis), input, w, shiftJisSingle);
        break;
    case EciEntry::Kind::Utf16Be: convertUtf16Be(input, w); break;
    case EciEntry::Kind::Utf8: convertUtf8(input, w); break;
    case EciEntry::Kind::Ascii: convertAscii(input, w); break;
    case EciEntry::Kind::Double: {
        const charset::DoubleByteTable t = charset::doubleByteTable(e.dbl);
        if (!t.available()) {
            return ErrorCode::UnsupportedFeature;
        }
        convertDoubleByte(t, input, w, noSingle);
        break;
    }
    case EciEntry::Kind::Binary:
        for (const std::uint8_t b : input) {
            w.raw(b);
        }
        break;
    }
    return w.result();
}

} // namespace pmvision
