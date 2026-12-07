// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/bitstream_parser.hpp"

#include <algorithm>
#include <array>

#include "pmvision/decoding/charset_converter.hpp"
#include "pmvision/decoding/qr_spec.hpp"

namespace pmvision {

namespace {

/// MSB-first bit reader over the data codewords.
class BitReader {
public:
    explicit BitReader(std::span<const std::uint8_t> bytes) noexcept : bytes_(bytes) {}

    [[nodiscard]] std::size_t remaining() const noexcept { return bytes_.size() * 8U - position_; }

    /// Reads `n` <= 24 bits; caller checks remaining() first.
    [[nodiscard]] std::uint32_t read(std::int32_t n) noexcept {
        std::uint32_t v = 0;
        for (std::int32_t i = 0; i < n; ++i) {
            const std::size_t byte = position_ >> 3U;
            const std::size_t bit = 7U - (position_ & 7U);
            v = (v << 1U) | ((static_cast<std::uint32_t>(bytes_[byte]) >> bit) & 1U);
            ++position_;
        }
        return v;
    }

    [[nodiscard]] bool canRead(std::int32_t n) const noexcept {
        return n >= 0 && static_cast<std::size_t>(n) <= remaining();
    }

private:
    std::span<const std::uint8_t> bytes_;
    std::size_t position_ = 0;
};

/// Appends to the result payload; tracks overflow.
class PayloadWriter {
public:
    explicit PayloadWriter(QrDecodeResult& r) noexcept : r_(r) {}

    [[nodiscard]] bool put(std::uint8_t b) noexcept {
        if (r_.payloadLength >= r_.payload.size()) {
            return false;
        }
        r_.payload[r_.payloadLength++] = b;
        return true;
    }
    [[nodiscard]] std::span<std::uint8_t> freeSpace() noexcept {
        return std::span<std::uint8_t>{r_.payload}.subspan(r_.payloadLength);
    }
    void advance(std::size_t n) noexcept { r_.payloadLength += static_cast<std::uint32_t>(n); }
    [[nodiscard]] std::uint32_t length() const noexcept { return r_.payloadLength; }

private:
    QrDecodeResult& r_;
};

[[nodiscard]] bool validMode(std::uint32_t m) noexcept {
    switch (static_cast<SegmentMode>(m)) {
    case SegmentMode::Terminator:
    case SegmentMode::Numeric:
    case SegmentMode::Alphanumeric:
    case SegmentMode::StructuredAppend:
    case SegmentMode::Byte:
    case SegmentMode::Fnc1First:
    case SegmentMode::Eci:
    case SegmentMode::Kanji:
    case SegmentMode::Fnc1Second: return true;
    }
    return false;
}

[[nodiscard]] Status parseNumeric(BitReader& br, std::uint32_t count, PayloadWriter& pw) noexcept {
    std::uint32_t left = count;
    while (left > 0) {
        const std::uint32_t digits = std::min<std::uint32_t>(left, 3U);
        const std::int32_t bits = digits == 3 ? 10 : (digits == 2 ? 7 : 4);
        const std::uint32_t limit = digits == 3 ? 1000U : (digits == 2 ? 100U : 10U);
        if (!br.canRead(bits)) {
            return ErrorCode::BitstreamCorrupt;
        }
        const std::uint32_t v = br.read(bits);
        if (v >= limit) {
            return ErrorCode::BitstreamCorrupt;
        }
        std::array<std::uint8_t, 3> text{};
        std::uint32_t t = v;
        for (std::uint32_t i = digits; i > 0; --i) {
            text[i - 1] = static_cast<std::uint8_t>('0' + t % 10U);
            t /= 10U;
        }
        for (std::uint32_t i = 0; i < digits; ++i) {
            if (!pw.put(text[i])) {
                return ErrorCode::OutOfMemory;
            }
        }
        left -= digits;
    }
    return Status::ok();
}

[[nodiscard]] Status parseAlphanumeric(BitReader& br, std::uint32_t count, PayloadWriter& pw) noexcept {
    std::uint32_t left = count;
    while (left > 0) {
        const bool pair = left >= 2;
        const std::int32_t bits = pair ? 11 : 6;
        if (!br.canRead(bits)) {
            return ErrorCode::BitstreamCorrupt;
        }
        const std::uint32_t v = br.read(bits);
        if (pair) {
            if (v >= 45U * 45U) {
                return ErrorCode::BitstreamCorrupt;
            }
            if (!pw.put(static_cast<std::uint8_t>(spec::kAlphanumericChars[v / 45U])) ||
                !pw.put(static_cast<std::uint8_t>(spec::kAlphanumericChars[v % 45U]))) {
                return ErrorCode::OutOfMemory;
            }
            left -= 2;
        } else {
            if (v >= 45U) {
                return ErrorCode::BitstreamCorrupt;
            }
            if (!pw.put(static_cast<std::uint8_t>(spec::kAlphanumericChars[v]))) {
                return ErrorCode::OutOfMemory;
            }
            left -= 1;
        }
    }
    return Status::ok();
}

} // namespace

BitstreamParser::BitstreamParser(const ICharsetConverter& charset) noexcept : charset_(charset) {}
BitstreamParser::~BitstreamParser() = default;

Status BitstreamParser::parse(std::span<const std::uint8_t> dataCodewords, std::int32_t version,
                              QrDecodeResult& out) noexcept {
    if (!isValidVersion(version)) {
        return ErrorCode::InvalidArgument;
    }
    out.segments.clear();
    out.payloadLength = 0;
    out.structuredAppend = StructuredAppendInfo{};
    out.fnc1 = false;
    out.fnc1ApplicationIndicator = 0;

    BitReader br(dataCodewords);
    PayloadWriter pw(out);
    std::uint32_t eci = kEciNone;
    bool first = true;
    std::array<std::uint8_t, kMaxPayloadBytes> scratch{};

    while (br.canRead(4)) {
        const std::uint32_t modeBits = br.read(4);
        if (!validMode(modeBits)) {
            return ErrorCode::BitstreamCorrupt;
        }
        const auto mode = static_cast<SegmentMode>(modeBits);
        if (mode == SegmentMode::Terminator) {
            break;
        }
        const bool wasFirst = first;
        first = false;
        switch (mode) {
        case SegmentMode::StructuredAppend: {
            if (!wasFirst || !br.canRead(16)) {
                return ErrorCode::BitstreamCorrupt;
            }
            out.structuredAppend.present = true;
            out.structuredAppend.sequenceIndex = static_cast<std::uint8_t>(br.read(4));
            out.structuredAppend.totalSymbols = static_cast<std::uint8_t>(br.read(4) + 1U);
            out.structuredAppend.parity = static_cast<std::uint8_t>(br.read(8));
            if (out.structuredAppend.sequenceIndex >= out.structuredAppend.totalSymbols) {
                return ErrorCode::BitstreamCorrupt;
            }
            first = true; // the following mode is still "first" for FNC1 purposes
            continue;
        }
        case SegmentMode::Fnc1First:
            out.fnc1 = true;
            continue;
        case SegmentMode::Fnc1Second:
            if (!br.canRead(8)) {
                return ErrorCode::BitstreamCorrupt;
            }
            out.fnc1 = true;
            out.fnc1ApplicationIndicator = static_cast<std::uint8_t>(br.read(8));
            continue;
        case SegmentMode::Eci: {
            if (!br.canRead(8)) {
                return ErrorCode::BitstreamCorrupt;
            }
            const std::uint32_t b0 = br.read(8);
            std::uint32_t designator = 0;
            if ((b0 & 0x80U) == 0) {
                designator = b0;
            } else if ((b0 & 0xC0U) == 0x80U) {
                if (!br.canRead(8)) {
                    return ErrorCode::BitstreamCorrupt;
                }
                designator = ((b0 & 0x3FU) << 8U) | br.read(8);
            } else if ((b0 & 0xE0U) == 0xC0U) {
                if (!br.canRead(16)) {
                    return ErrorCode::BitstreamCorrupt;
                }
                designator = ((b0 & 0x1FU) << 16U) | br.read(16);
            } else {
                return ErrorCode::BitstreamCorrupt;
            }
            if (!CharsetConverter::supports(designator)) {
                return ErrorCode::UnsupportedFeature;
            }
            eci = designator;
            continue;
        }
        case SegmentMode::Numeric:
        case SegmentMode::Alphanumeric:
        case SegmentMode::Byte:
        case SegmentMode::Kanji: break;
        case SegmentMode::Terminator: break;
        }

        const std::int32_t countBits = spec::characterCountBits(mode, version);
        if (!br.canRead(countBits)) {
            return ErrorCode::BitstreamCorrupt;
        }
        const std::uint32_t count = br.read(countBits);
        DecodedSegment seg;
        seg.mode = mode;
        seg.eciDesignator = eci == kEciNone ? 0U : eci;
        seg.offset = pw.length();
        seg.characterCount = count;

        Status st = Status::ok();
        switch (mode) {
        case SegmentMode::Numeric: st = parseNumeric(br, count, pw); break;
        case SegmentMode::Alphanumeric: {
            st = parseAlphanumeric(br, count, pw);
            if (st && out.fnc1) {
                // "%%" -> '%', '%' -> GS (0x1D), compacted in place.
                std::uint32_t w = seg.offset;
                for (std::uint32_t r = seg.offset; r < out.payloadLength; ++r) {
                    std::uint8_t c = out.payload[r];
                    if (c == '%') {
                        if (r + 1 < out.payloadLength && out.payload[r + 1] == '%') {
                            ++r;
                        } else {
                            c = 0x1D;
                        }
                    }
                    out.payload[w++] = c;
                }
                out.payloadLength = w;
            }
            break;
        }
        case SegmentMode::Byte: {
            if (count > scratch.size() || !br.canRead(static_cast<std::int32_t>(count * 8U))) {
                return ErrorCode::BitstreamCorrupt;
            }
            for (std::uint32_t i = 0; i < count; ++i) {
                scratch[i] = static_cast<std::uint8_t>(br.read(8));
            }
            const Result<std::size_t> n =
                charset_.toUtf8(eci, std::span<const std::uint8_t>{scratch.data(), count}, pw.freeSpace());
            if (!n) {
                return n.status();
            }
            pw.advance(*n);
            break;
        }
        case SegmentMode::Kanji: {
            if (!br.canRead(static_cast<std::int32_t>(count * 13U))) {
                return ErrorCode::BitstreamCorrupt;
            }
            for (std::uint32_t i = 0; i < count; ++i) {
                const auto v = static_cast<std::uint16_t>(br.read(13));
                const Result<std::size_t> n = charset_.kanjiToUtf8(v, pw.freeSpace());
                if (!n) {
                    return n.status();
                }
                pw.advance(*n);
            }
            break;
        }
        case SegmentMode::Terminator:
        case SegmentMode::StructuredAppend:
        case SegmentMode::Fnc1First:
        case SegmentMode::Eci:
        case SegmentMode::Fnc1Second: break;
        }
        if (!st) {
            return st;
        }
        seg.length = pw.length() - seg.offset;
        if (!out.segments.pushBack(seg)) {
            return ErrorCode::BitstreamCorrupt;
        }
    }
    return Status::ok();
}

} // namespace pmvision
