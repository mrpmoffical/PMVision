// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Phase 4 decoding tests: golden symbols from an independent encoder
// (segno), error/erasure/mirror robustness, charset and bitstream units.

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/decoding/bch.hpp"
#include "pmvision/decoding/bitstream_parser.hpp"
#include "pmvision/decoding/charset_converter.hpp"
#include "pmvision/decoding/function_info_reader.hpp"
#include "pmvision/decoding/qr_spec.hpp"
#include "pmvision/decoding/reed_solomon_codec.hpp"
#include "pmvision/decoding/standard_qr_decoder.hpp"

#include "golden.hpp"
#include "test_framework.hpp"

using namespace pmvision;
using pmvision::test::GoldenSymbol;
using pmvision::test::kGoldenSymbols;
using pmvision::test::loadGolden;
using pmvision::test::charsetAvailable;
using pmvision::test::kStructuredAppendText;

namespace {


class Rng {
public:
    explicit Rng(std::uint64_t seed) noexcept : s_(seed == 0 ? 0x9E3779B97F4A7C15ULL : seed) {}
    std::uint64_t next() noexcept {
        s_ ^= s_ >> 12U;
        s_ ^= s_ << 25U;
        s_ ^= s_ >> 27U;
        return s_ * 0x2545F4914F6CDD1DULL;
    }
    std::uint32_t below(std::uint32_t n) noexcept { return static_cast<std::uint32_t>(next() % n); }

private:
    std::uint64_t s_;
};

/// Decoder stack with default options.
struct DecoderStack {
    BchDecoder format{BchDecoder::Code::FormatInfo};
    BchDecoder version{BchDecoder::Code::VersionInfo};
    FunctionInfoReader info{format, version};
    ReedSolomonDecoder rs;
    CharsetConverter charset;
    BitstreamParser parser{charset};
    QrDecoder decoder{info, rs, parser};
    ArenaAllocator arena{std::size_t{1} << 20U};
};

[[nodiscard]] EcLevel levelOf(char c) {
    switch (c) {
    case 'L': return EcLevel::L;
    case 'Q': return EcLevel::Q;
    case 'H': return EcLevel::H;
    default: return EcLevel::M;
    }
}

/// Corrupts `count` distinct, randomly chosen codewords (3 of their 8 bits
/// flipped) and returns the module coordinates touched.
std::vector<std::pair<std::int32_t, std::int32_t>> corruptCodewords(ModuleMatrix& m, std::int32_t count, Rng& rng) {
    // Map placement order: bit i belongs to codeword i / 8.
    const std::int32_t version = m.version();
    const std::int32_t dim = m.dimension();
    std::vector<std::pair<std::int32_t, std::int32_t>> order;
    for (std::int32_t right = dim - 1; right >= 1; right -= 2) {
        if (right == 6) {
            right = 5;
        }
        const bool upward = ((right + 1) & 2) == 0;
        for (std::int32_t vert = 0; vert < dim; ++vert) {
            const std::int32_t y = upward ? dim - 1 - vert : vert;
            for (std::int32_t j = 0; j < 2; ++j) {
                const std::int32_t x = right - j;
                if (!spec::isFunctionModule(version, x, y)) {
                    order.emplace_back(x, y);
                }
            }
        }
    }
    const std::int32_t total = spec::totalCodewords(version);
    std::vector<std::int32_t> chosen;
    while (static_cast<std::int32_t>(chosen.size()) < count) {
        const auto cw = static_cast<std::int32_t>(rng.below(static_cast<std::uint32_t>(total)));
        if (std::find(chosen.begin(), chosen.end(), cw) == chosen.end()) {
            chosen.push_back(cw);
        }
    }
    std::vector<std::pair<std::int32_t, std::int32_t>> touched;
    for (const std::int32_t cw : chosen) {
        // Flip 3 of the 8 bits to make sure the codeword value changes.
        for (const std::int32_t b : {0, 3, 6}) {
            const auto& p = order[static_cast<std::size_t>(cw * 8 + b)];
            m.flip(p.first, p.second);
            touched.push_back(p);
        }
    }
    return touched;
}

} // namespace

QRV_TEST(GoldenSymbols, DecodeAllIndependentEncoderOutputs) {
    DecoderStack st;
    std::string sequence;
    std::uint8_t parity = 0;
    for (const GoldenSymbol& g : kGoldenSymbols) {
        const ModuleMatrix m = loadGolden(g);
        QrDecodeResult r;
        const Status s = st.decoder.decode(m, {}, st.arena, r);
        if (!charsetAvailable(g)) {
            // Charset compiled out: reported, never silently mis-decoded.
            std::printf("    [info] %s: charset not compiled in\n", g.label);
            QRV_CHECK(s.code() == ErrorCode::UnsupportedFeature);
            continue;
        }
        if (!s) {
            std::printf("    %s: %.*s\n", g.label, static_cast<int>(toString(s.code()).size()), toString(s.code()).data());
        }
        QRV_REQUIRE(s.isOk());
        QRV_CHECK_EQ(r.version, g.version);
        QRV_CHECK(r.ecLevel == levelOf(g.ecLevel));
        QRV_CHECK_EQ(static_cast<int>(r.mask), g.mask);
        QRV_CHECK_EQ(r.metrics.codewordErrorsCorrected, 0U);
        QRV_CHECK(!r.metrics.mirrored);
        if (g.expectedUtf8 != nullptr) {
            const bool same = r.text() == std::string_view{g.expectedUtf8};
            if (!same) {
                std::printf("    %s: got \"%.*s\"\n", g.label, static_cast<int>(r.payloadLength),
                            reinterpret_cast<const char*>(r.payload.data()));
            }
            QRV_CHECK(same);
            QRV_CHECK(!r.structuredAppend.present);
        } else {
            QRV_CHECK(r.structuredAppend.present);
            QRV_CHECK_EQ(static_cast<int>(r.structuredAppend.sequenceIndex), g.saIndex);
            QRV_CHECK_EQ(static_cast<int>(r.structuredAppend.totalSymbols), g.saTotal);
            if (g.saIndex == 0) {
                parity = r.structuredAppend.parity;
            }
            QRV_CHECK_EQ(r.structuredAppend.parity, parity);
            sequence.append(r.text());
        }
    }
    QRV_CHECK(sequence == kStructuredAppendText);
    // Structured-append parity is the XOR of all bytes of the full message.
    std::uint8_t x = 0;
    for (const char c : std::string_view{kStructuredAppendText}) {
        x = static_cast<std::uint8_t>(x ^ static_cast<std::uint8_t>(c));
    }
    QRV_CHECK_EQ(parity, x);
    QRV_CHECK_EQ(st.arena.used(), 0U);
}

QRV_TEST(GoldenSymbols, CorrectsCodewordErrorsUpToCapacity) {
    DecoderStack st;
    Rng rng(42);
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (g.expectedUtf8 == nullptr || !charsetAvailable(g)) {
            continue;
        }
        const spec::BlockLayout layout = spec::blockLayout(g.version, levelOf(g.ecLevel));
        // floor((ecc - p)/2) corrupted codewords are correctable per block
        // (p = misdecode protection). They are placed at random, so they may
        // all land in one block: the total is kept at one block's capacity so
        // no block can exceed it.
        const std::int32_t perBlock =
            (layout.eccPerBlock - spec::misdecodeProtection(g.version, levelOf(g.ecLevel))) / 2;
        ModuleMatrix m = loadGolden(g);
        (void)corruptCodewords(m, perBlock, rng);
        QrDecodeResult r;
        QRV_REQUIRE(st.decoder.decode(m, {}, st.arena, r).isOk());
        QRV_CHECK(r.text() == std::string_view{g.expectedUtf8});
        QRV_CHECK_EQ(static_cast<std::int32_t>(r.metrics.codewordErrorsCorrected), perBlock);
    }
}

QRV_TEST(GoldenSymbols, MisdecodeProtectionLimitsSmallSymbols) {
    DecoderStack st;
    Rng rng(3);
    // 1-L: 7 EC codewords, p = 3 -> only 2 errors may be corrected although
    // the code could formally correct 3.
    const GoldenSymbol* g = nullptr;
    for (const GoldenSymbol& c : kGoldenSymbols) {
        if (c.version == 1 && c.ecLevel == 'L' && c.expectedUtf8 != nullptr) {
            g = &c;
        }
    }
    QRV_REQUIRE(g != nullptr);
    QRV_REQUIRE(spec::misdecodeProtection(1, EcLevel::L) == 3);
    std::int32_t rejected = 0;
    for (int trial = 0; trial < 20; ++trial) {
        ModuleMatrix two = loadGolden(*g);
        (void)corruptCodewords(two, 2, rng);
        QrDecodeResult r;
        QRV_CHECK(st.decoder.decode(two, {}, st.arena, r).isOk());
        ModuleMatrix three = loadGolden(*g);
        (void)corruptCodewords(three, 3, rng);
        const Status s = st.decoder.decode(three, {}, st.arena, r);
        // Either rejected, or (rarely) a different codeword within distance 2.
        QRV_CHECK(!s.isOk() || r.text() != std::string_view{g->expectedUtf8} ||
                  r.metrics.codewordErrorsCorrected <= 2);
        rejected += s.isOk() ? 0 : 1;
    }
    QRV_CHECK(rejected >= 18);
}

QRV_TEST(GoldenSymbols, ErasuresExtendCapacityWhenConfidenceIsSupplied) {
    DecoderStack st;
    Rng rng(7);
    const GoldenSymbol* g = nullptr;
    for (const GoldenSymbol& c : kGoldenSymbols) {
        if (c.version == 3 && c.ecLevel == 'M' && c.expectedUtf8 != nullptr) {
            g = &c;
        }
    }
    QRV_REQUIRE(g != nullptr);
    const spec::BlockLayout layout = spec::blockLayout(3, EcLevel::M);
    QRV_REQUIRE(layout.blockCount == 1 && layout.eccPerBlock == 26);
    const std::string_view expected{g->expectedUtf8};
    // 18 corrupted codewords: beyond 13 (= ecc/2) without erasures, within
    // the erasure budget 26 - kErasureDetectionMargin = 22 with them.
    ModuleMatrix m = loadGolden(*g);
    const auto touched = corruptCodewords(m, 18, rng);
    QrDecodeResult r;
    QRV_CHECK(st.decoder.decode(m, {}, st.arena, r).code() == ErrorCode::TooManyErrors);
    std::vector<std::uint8_t> confidence(static_cast<std::size_t>(kMaxDimension * kMaxDimension), 255);
    for (const auto& p : touched) {
        confidence[static_cast<std::size_t>(p.second * kMaxDimension + p.first)] = 10;
    }
    QRV_REQUIRE(st.decoder.decode(m, confidence, st.arena, r).isOk());
    QRV_CHECK(r.text() == expected);
    QRV_CHECK_EQ(r.metrics.erasuresCorrected, 18U);

    // 24 corrupted codewords exceed the erasure budget: rejected, not
    // "corrected" into a wrong message.
    ModuleMatrix heavy = loadGolden(*g);
    const auto touchedHeavy = corruptCodewords(heavy, 24, rng);
    std::vector<std::uint8_t> confHeavy(static_cast<std::size_t>(kMaxDimension * kMaxDimension), 255);
    for (const auto& p : touchedHeavy) {
        confHeavy[static_cast<std::size_t>(p.second * kMaxDimension + p.first)] = 10;
    }
    QRV_CHECK(!st.decoder.decode(heavy, confHeavy, st.arena, r).isOk());
}

QRV_TEST(GoldenSymbols, RandomMatricesAreNeverAccepted) {
    // Format information valid, data region random, every module marked weak:
    // the erasure path must not produce a "valid" decode from noise.
    DecoderStack st;
    Rng rng(99);
    std::int32_t accepted = 0;
    for (const GoldenSymbol& g : kGoldenSymbols) {
        const ModuleMatrix ref = loadGolden(g);
        for (int trial = 0; trial < 20; ++trial) {
            ModuleMatrix m = ref;
            const std::int32_t dim = m.dimension();
            for (std::int32_t y = 0; y < dim; ++y) {
                for (std::int32_t x = 0; x < dim; ++x) {
                    if (!spec::isFunctionModule(g.version, x, y)) {
                        m.set(x, y, (rng.next() & 1U) != 0);
                    }
                }
            }
            std::vector<std::uint8_t> conf(static_cast<std::size_t>(kMaxDimension * kMaxDimension));
            for (auto& c : conf) {
                c = static_cast<std::uint8_t>(rng.below(96));
            }
            QrDecodeResult r;
            accepted += st.decoder.decode(m, conf, st.arena, r).isOk() ? 1 : 0;
        }
    }
    QRV_CHECK_EQ(accepted, 0);
}

QRV_TEST(GoldenSymbols, FormatInfoBitErrorsAndMirroredSymbols) {
    DecoderStack st;
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (g.expectedUtf8 == nullptr || !charsetAvailable(g)) {
            continue;
        }
        ModuleMatrix m = loadGolden(g);
        // 3 errors in each format copy (maximum correctable).
        for (const std::int32_t i : {0, 7, 13}) {
            const spec::ModulePosition a = spec::formatBitPositionA(i);
            const spec::ModulePosition b = spec::formatBitPositionB(g.version, (i + 4) % 15);
            m.flip(a.x, a.y);
            m.flip(b.x, b.y);
        }
        m.transpose(); // mirrored symbol
        QrDecodeResult r;
        const Status s = st.decoder.decode(m, {}, st.arena, r);
        QRV_REQUIRE(s.isOk());
        QRV_CHECK(r.metrics.mirrored);
        QRV_CHECK(r.text() == std::string_view{g.expectedUtf8});
        QRV_CHECK(r.metrics.formatBitErrors >= 3);
    }
}

QRV_TEST(GoldenSymbols, VersionInfoErrorsCorrectedOrRejected) {
    DecoderStack st;
    for (const GoldenSymbol& g : kGoldenSymbols) {
        if (g.version < 7 || g.expectedUtf8 == nullptr) {
            continue;
        }
        ModuleMatrix m = loadGolden(g);
        for (const std::int32_t i : {1, 8, 16}) { // 3 errors per copy: correctable
            const spec::ModulePosition a = spec::versionBitPositionA(g.version, i);
            const spec::ModulePosition b = spec::versionBitPositionB(g.version, 17 - i);
            m.flip(a.x, a.y);
            m.flip(b.x, b.y);
        }
        QrDecodeResult r;
        QRV_REQUIRE(st.decoder.decode(m, {}, st.arena, r).isOk());
        QRV_CHECK(r.metrics.versionBitErrors >= 3);
        QRV_CHECK(r.text() == std::string_view{g.expectedUtf8});
        // Destroy both copies (all 18 bits inverted): unreadable.
        for (std::int32_t i = 0; i < 18; ++i) {
            const spec::ModulePosition a = spec::versionBitPositionA(g.version, i);
            const spec::ModulePosition b = spec::versionBitPositionB(g.version, i);
            m.flip(a.x, a.y);
            m.flip(b.x, b.y);
        }
        QRV_CHECK(st.decoder.decode(m, {}, st.arena, r).code() == ErrorCode::VersionInfoUnreadable);
    }
}

QRV_TEST(Charset, KanjiAndShiftJisExamplesFromStandard) {
    // ISO/IEC 18004 8.4.5: 0x935F -> 0xD9F, 0xE4AA -> 0x1AAA.
    QRV_CHECK_EQ(CharsetConverter::kanjiToShiftJis(0x0D9F), 0x935F);
    QRV_CHECK_EQ(CharsetConverter::kanjiToShiftJis(0x1AAA), 0xE4AA);
    CharsetConverter c;
    std::array<std::uint8_t, 8> out{};
    const auto n = c.kanjiToUtf8(0x0D9F, out); // 点 U+70B9
    QRV_REQUIRE(n.hasValue());
    QRV_CHECK_EQ(*n, 3U);
    QRV_CHECK(out[0] == 0xE7 && out[1] == 0x82 && out[2] == 0xB9);
}

QRV_TEST(Charset, Utf8ValidationAndDefaults) {
    const std::array<std::uint8_t, 3> overlong{0xE0, 0x80, 0xAF};
    const std::array<std::uint8_t, 3> surrogate{0xED, 0xA0, 0x80};
    const std::array<std::uint8_t, 2> ok{0xC3, 0xA9};
    QRV_CHECK(!CharsetConverter::isValidUtf8(overlong));
    QRV_CHECK(!CharsetConverter::isValidUtf8(surrogate));
    QRV_CHECK(CharsetConverter::isValidUtf8(ok));

    std::array<std::uint8_t, 16> out{};
    CharsetConverter tolerant;
    auto n = tolerant.toUtf8(kEciNone, ok, out);
    QRV_REQUIRE(n.hasValue());
    QRV_CHECK_EQ(*n, 2U); // treated as UTF-8 "é"
    CharsetConverterOptions strictOpts;
    strictOpts.defaultByteCharset = DefaultByteCharset::Iso8859_1;
    CharsetConverter strict(strictOpts);
    n = strict.toUtf8(kEciNone, ok, out);
    QRV_REQUIRE(n.hasValue());
    QRV_CHECK_EQ(*n, 4U); // "Ã©"
    // Binary ECI passes through; unknown ECI is unsupported; overflow detected.
    n = tolerant.toUtf8(kEciBinary, overlong, out);
    QRV_REQUIRE(n.hasValue());
    QRV_CHECK(std::equal(overlong.begin(), overlong.end(), out.begin()));
    QRV_CHECK(tolerant.toUtf8(14, ok, out).error() == ErrorCode::UnsupportedFeature);
    std::array<std::uint8_t, 3> tiny{};
    QRV_CHECK(tolerant.toUtf8(26, std::array<std::uint8_t, 4>{0xC3, 0xA9, 0xC3, 0xA9}, tiny).error() ==
              ErrorCode::OutOfMemory);
}

namespace {

/// MSB-first bit writer for hand-built bitstreams.
class BitWriter {
public:
    void put(std::uint32_t value, std::int32_t bits) {
        for (std::int32_t i = bits - 1; i >= 0; --i) {
            if (bitCount_ % 8 == 0) {
                bytes_.push_back(0);
            }
            if (((value >> i) & 1U) != 0) {
                bytes_.back() = static_cast<std::uint8_t>(bytes_.back() | (0x80U >> (bitCount_ % 8)));
            }
            ++bitCount_;
        }
    }
    [[nodiscard]] const std::vector<std::uint8_t>& bytes() const { return bytes_; }

private:
    std::vector<std::uint8_t> bytes_;
    std::int32_t bitCount_ = 0;
};

} // namespace

QRV_TEST(BitstreamParser, Fnc1PercentRulesAndMultiByteEci) {
    CharsetConverter cs;
    BitstreamParser parser(cs);
    QrDecodeResult r;
    // FNC1 first position, then Alphanumeric "A%B%%C" (6 chars).
    BitWriter w;
    w.put(0x5, 4);
    w.put(0x2, 4);
    w.put(6, 9);
    const std::string_view s = "A%B%%C";
    auto val = [](char c) {
        for (std::uint32_t i = 0; i < 45; ++i) {
            if (spec::kAlphanumericChars[i] == c) {
                return i;
            }
        }
        return 0U;
    };
    for (std::size_t i = 0; i < s.size(); i += 2) {
        w.put(val(s[i]) * 45U + val(s[i + 1]), 11);
    }
    w.put(0, 4);
    QRV_REQUIRE(parser.parse(w.bytes(), 1, r).isOk());
    QRV_CHECK(r.fnc1);
    QRV_CHECK(r.text() == std::string_view("A\x1D" "B%C"));

    // Two-byte ECI designator (10xxxxxx yyyyyyyy) for 899 (binary), Byte "ab".
    BitWriter e;
    e.put(0x7, 4);
    e.put(0x80U | (899U >> 8U), 8);
    e.put(899U & 0xFFU, 8);
    e.put(0x4, 4);
    e.put(2, 8);
    e.put('a', 8);
    e.put('b', 8);
    QRV_REQUIRE(parser.parse(e.bytes(), 1, r).isOk());
    QRV_CHECK(r.text() == "ab");
    QRV_REQUIRE(r.segments.size() == 1U);
    QRV_CHECK_EQ(r.segments[0].eciDesignator, 899U);
}

QRV_TEST(BitstreamParser, RejectsCorruptStreams) {
    CharsetConverter cs;
    BitstreamParser parser(cs);
    QrDecodeResult r;
    {   // Numeric group value 1000 is illegal.
        BitWriter w;
        w.put(0x1, 4);
        w.put(3, 10);
        w.put(1000, 10);
        QRV_CHECK(parser.parse(w.bytes(), 1, r).code() == ErrorCode::BitstreamCorrupt);
    }
    {   // Structured append after another segment.
        BitWriter w;
        w.put(0x1, 4);
        w.put(1, 10);
        w.put(7, 4);
        w.put(0x3, 4);
        w.put(0, 16);
        QRV_CHECK(parser.parse(w.bytes(), 1, r).code() == ErrorCode::BitstreamCorrupt);
    }
    {   // Byte count larger than the remaining data.
        BitWriter w;
        w.put(0x4, 4);
        w.put(200, 8);
        w.put('x', 8);
        QRV_CHECK(parser.parse(w.bytes(), 1, r).code() == ErrorCode::BitstreamCorrupt);
    }
    {   // Reserved mode indicator 0110.
        BitWriter w;
        w.put(0x6, 4);
        w.put(0, 12);
        QRV_CHECK(parser.parse(w.bytes(), 1, r).code() == ErrorCode::BitstreamCorrupt);
    }
}
