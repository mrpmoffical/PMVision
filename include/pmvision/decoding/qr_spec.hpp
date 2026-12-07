// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "pmvision/core/static_vector.hpp"
#include "pmvision/decoding/qr_types.hpp"

namespace pmvision::spec {

/// Maximum number of alignment-pattern coordinates per axis (version 35-40).
inline constexpr std::size_t kMaxAlignmentCoordinates = 7;

using AlignmentCoordinates = StaticVector<std::int32_t, kMaxAlignmentCoordinates>;

/// Row/column module coordinates of alignment-pattern centres
/// (ISO/IEC 18004 Annex E, Table E.1). Version 1 has none. The closed form
/// below reproduces the table: the first coordinate is always 6, the last is
/// dimension - 7, and the interior ones are evenly spaced with an even step
/// (version 32 is the single exception in the standard, step 26).
[[nodiscard]] constexpr AlignmentCoordinates alignmentCoordinates(std::int32_t version) noexcept {
    AlignmentCoordinates out;
    if (version < 2 || version > kMaxVersion) {
        return out;
    }
    const std::int32_t count = version / 7 + 2;
    const std::int32_t last = dimensionForVersion(version) - 7;
    const std::int32_t step =
        version == 32 ? 26 : ((version * 4 + count * 2 + 1) / (count * 2 - 2)) * 2;
    std::array<std::int32_t, kMaxAlignmentCoordinates> tmp{};
    tmp[0] = 6;
    for (std::int32_t i = count - 1, pos = last; i >= 1; --i, pos -= step) {
        tmp[static_cast<std::size_t>(i)] = pos;
    }
    for (std::int32_t i = 0; i < count; ++i) {
        (void)out.pushBack(tmp[static_cast<std::size_t>(i)]);
    }
    return out;
}

/// True if (col, row) is the centre of an alignment pattern of `version`
/// (patterns overlapping the three finder patterns are excluded).
[[nodiscard]] constexpr bool isAlignmentCenter(std::int32_t version, std::int32_t col, std::int32_t row) noexcept {
    const AlignmentCoordinates c = alignmentCoordinates(version);
    if (c.empty()) {
        return false;
    }
    bool colHit = false;
    bool rowHit = false;
    for (const std::int32_t v : c) {
        colHit = colHit || v == col;
        rowHit = rowHit || v == row;
    }
    if (!colHit || !rowHit) {
        return false;
    }
    const std::int32_t first = c[0];
    const std::int32_t last = c.back();
    const bool topLeft = col == first && row == first;
    const bool topRight = col == last && row == first;
    const bool bottomLeft = col == first && row == last;
    return !(topLeft || topRight || bottomLeft);
}

namespace detail {
template <std::size_t N>
[[nodiscard]] constexpr bool coordinatesEqual(std::int32_t version, const std::array<std::int32_t, N>& expected) noexcept {
    const AlignmentCoordinates c = alignmentCoordinates(version);
    if (c.size() != N) {
        return false;
    }
    for (std::size_t i = 0; i < N; ++i) {
        if (c[i] != expected[i]) {
            return false;
        }
    }
    return true;
}

// Spot checks against ISO/IEC 18004 Table E.1.
static_assert(alignmentCoordinates(1).empty());
static_assert(coordinatesEqual(2, std::array<std::int32_t, 2>{6, 18}));
static_assert(coordinatesEqual(7, std::array<std::int32_t, 3>{6, 22, 38}));
static_assert(coordinatesEqual(15, std::array<std::int32_t, 4>{6, 26, 48, 70}));
static_assert(coordinatesEqual(16, std::array<std::int32_t, 4>{6, 26, 50, 74}));
static_assert(coordinatesEqual(22, std::array<std::int32_t, 5>{6, 26, 50, 74, 98}));
static_assert(coordinatesEqual(32, std::array<std::int32_t, 6>{6, 34, 60, 86, 112, 138}));
static_assert(coordinatesEqual(36, std::array<std::int32_t, 7>{6, 24, 50, 76, 102, 128, 154}));
static_assert(coordinatesEqual(39, std::array<std::int32_t, 7>{6, 26, 54, 82, 110, 138, 166}));
static_assert(coordinatesEqual(40, std::array<std::int32_t, 7>{6, 30, 58, 86, 114, 142, 170}));
} // namespace detail


// ---------------------------------------------------------------------------
// Codeword capacity and error-correction block structure (Tables 1 and 9)
// ---------------------------------------------------------------------------

/// Modules available for data + EC codewords (and remainder bits) in a
/// symbol of `version`: everything except function patterns, format and
/// version information.
[[nodiscard]] constexpr std::int32_t rawDataModules(std::int32_t version) noexcept {
    if (version < kMinVersion || version > kMaxVersion) {
        return 0;
    }
    std::int32_t result = (16 * version + 128) * version + 64;
    if (version >= 2) {
        const std::int32_t align = version / 7 + 2;
        result -= (25 * align - 10) * align - 55;
        if (version >= 7) {
            result -= 36;
        }
    }
    return result;
}

/// Total codewords (data + EC) of `version` (Table 1).
[[nodiscard]] constexpr std::int32_t totalCodewords(std::int32_t version) noexcept {
    return rawDataModules(version) / 8;
}

/// Index of an EC level in the tables below: L, M, Q, H.
[[nodiscard]] constexpr std::size_t ecTableIndex(EcLevel level) noexcept {
    switch (level) {
    case EcLevel::L: return 0;
    case EcLevel::M: return 1;
    case EcLevel::Q: return 2;
    case EcLevel::H: return 3;
    }
    return 1;
}

namespace detail {
// Table 9, EC codewords per block, index [level][version - 1].
inline constexpr std::array<std::array<std::uint8_t, 40>, 4> kEccPerBlock{{
    {7, 10, 15, 20, 26, 18, 20, 24, 30, 18, 20, 24, 26, 30, 22, 24, 28, 30, 28, 28,
     28, 28, 30, 30, 26, 28, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30},
    {10, 16, 26, 18, 24, 16, 18, 22, 22, 26, 30, 22, 22, 24, 24, 28, 28, 26, 26, 26,
     26, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28, 28},
    {13, 22, 18, 26, 18, 24, 18, 22, 20, 24, 28, 26, 24, 20, 30, 24, 28, 28, 26, 30,
     28, 30, 30, 30, 30, 28, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30},
    {17, 28, 22, 16, 22, 28, 26, 26, 24, 28, 24, 28, 22, 24, 24, 30, 28, 28, 26, 28,
     30, 24, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30, 30},
}};
// Table 9, number of EC blocks, index [level][version - 1].
inline constexpr std::array<std::array<std::uint8_t, 40>, 4> kBlockCount{{
    {1, 1, 1, 1, 1, 2, 2, 2, 2, 4, 4, 4, 4, 4, 6, 6, 6, 6, 7, 8,
     8, 9, 9, 10, 12, 12, 12, 13, 14, 15, 16, 17, 18, 19, 19, 20, 21, 22, 24, 25},
    {1, 1, 1, 2, 2, 4, 4, 4, 5, 5, 5, 8, 9, 9, 10, 10, 11, 13, 14, 16,
     17, 17, 18, 20, 21, 23, 25, 26, 28, 29, 31, 33, 35, 37, 38, 40, 43, 45, 47, 49},
    {1, 1, 2, 2, 4, 4, 6, 6, 8, 8, 8, 10, 12, 16, 12, 17, 16, 18, 21, 20,
     23, 23, 25, 27, 29, 34, 34, 35, 38, 40, 43, 45, 48, 51, 53, 56, 59, 62, 65, 68},
    {1, 1, 2, 4, 4, 4, 5, 6, 8, 8, 11, 11, 16, 16, 18, 16, 19, 21, 25, 25,
     25, 34, 30, 32, 35, 37, 40, 42, 45, 48, 51, 54, 57, 60, 63, 66, 70, 74, 77, 81},
}};
} // namespace detail

/// Error-correction block structure of one version/level. Blocks
/// [0, shortBlocks) carry `shortDataCodewords` data codewords, the remaining
/// ones one more; all carry `eccPerBlock` EC codewords.
struct BlockLayout {
    std::int32_t blockCount = 0;
    std::int32_t eccPerBlock = 0;
    std::int32_t shortBlocks = 0;
    std::int32_t shortDataCodewords = 0;
    std::int32_t totalCodewords = 0;
    std::int32_t dataCodewords = 0;

    [[nodiscard]] constexpr std::int32_t dataCodewordsOf(std::int32_t block) const noexcept {
        return shortDataCodewords + (block >= shortBlocks ? 1 : 0);
    }
};

[[nodiscard]] constexpr BlockLayout blockLayout(std::int32_t version, EcLevel level) noexcept {
    BlockLayout b;
    if (version < kMinVersion || version > kMaxVersion) {
        return b;
    }
    const std::size_t li = ecTableIndex(level);
    const auto vi = static_cast<std::size_t>(version - 1);
    b.blockCount = detail::kBlockCount[li][vi];
    b.eccPerBlock = detail::kEccPerBlock[li][vi];
    b.totalCodewords = totalCodewords(version);
    b.shortBlocks = b.blockCount - b.totalCodewords % b.blockCount;
    const std::int32_t shortBlockLength = b.totalCodewords / b.blockCount;
    b.shortDataCodewords = shortBlockLength - b.eccPerBlock;
    b.dataCodewords = b.totalCodewords - b.blockCount * b.eccPerBlock;
    return b;
}

/// Misdecode protection codewords p (ISO/IEC 18004 Table 9): codewords of
/// the EC budget reserved for error detection, so that at most
/// e + 2t <= eccPerBlock - p erasures (e) and errors (t) are corrected.
/// Non-zero only for the smallest symbols.
[[nodiscard]] constexpr std::int32_t misdecodeProtection(std::int32_t version, EcLevel level) noexcept {
    switch (version) {
    case 1:
        return level == EcLevel::L ? 3 : level == EcLevel::M ? 2 : 1;
    case 2:
        return level == EcLevel::L ? 2 : 0;
    case 3:
        return level == EcLevel::L ? 1 : 0;
    default:
        return 0;
    }
}

// Table 1 / Table 7 spot checks.
static_assert(totalCodewords(1) == 26 && totalCodewords(7) == 196 && totalCodewords(40) == 3706);
static_assert(blockLayout(1, EcLevel::M).dataCodewords == 16);
static_assert(blockLayout(5, EcLevel::Q).shortBlocks == 2 && blockLayout(5, EcLevel::Q).shortDataCodewords == 15);
static_assert(blockLayout(40, EcLevel::L).dataCodewords == 2956);
static_assert(blockLayout(40, EcLevel::H).dataCodewords == 1276);

// ---------------------------------------------------------------------------
// Module layout
// ---------------------------------------------------------------------------

/// True for modules that belong to a function pattern, the format or the
/// version information (i.e. carry no data bits). Includes the dark module.
[[nodiscard]] constexpr bool isFunctionModule(std::int32_t version, std::int32_t x, std::int32_t y) noexcept {
    const std::int32_t dim = dimensionForVersion(version);
    // Finder patterns + separators + format information (9x9 / 9x8 / 8x9 areas).
    if ((x < 9 && y < 9) || (x >= dim - 8 && y < 9) || (x < 9 && y >= dim - 8)) {
        return true;
    }
    // Timing patterns.
    if (x == 6 || y == 6) {
        return true;
    }
    // Version information (6x3 blocks next to the top-right / bottom-left finders).
    if (version >= 7 && ((x >= dim - 11 && x < dim - 8 && y < 6) || (y >= dim - 11 && y < dim - 8 && x < 6))) {
        return true;
    }
    // Alignment patterns (5x5 around each centre).
    const AlignmentCoordinates c = alignmentCoordinates(version);
    if (c.empty()) {
        return false;
    }
    std::int32_t cx = -1;
    std::int32_t cy = -1;
    for (const std::int32_t v : c) {
        if (x >= v - 2 && x <= v + 2) {
            cx = v;
        }
        if (y >= v - 2 && y <= v + 2) {
            cy = v;
        }
    }
    return cx >= 0 && cy >= 0 && isAlignmentCenter(version, cx, cy);
}

/// Data mask condition (Table 10): true where the module is inverted.
/// i = row (y), j = column (x).
[[nodiscard]] constexpr bool maskBit(DataMask mask, std::int32_t x, std::int32_t y) noexcept {
    const std::int32_t i = y;
    const std::int32_t j = x;
    switch (mask) {
    case DataMask::M000: return (i + j) % 2 == 0;
    case DataMask::M001: return i % 2 == 0;
    case DataMask::M010: return j % 3 == 0;
    case DataMask::M011: return (i + j) % 3 == 0;
    case DataMask::M100: return (i / 2 + j / 3) % 2 == 0;
    case DataMask::M101: return (i * j) % 2 + (i * j) % 3 == 0;
    case DataMask::M110: return ((i * j) % 2 + (i * j) % 3) % 2 == 0;
    case DataMask::M111: return ((i + j) % 2 + (i * j) % 3) % 2 == 0;
    }
    return false;
}

/// Bitmap of the function modules of one version (isFunctionModule for every
/// module), built from rectangles in O(dim) instead of O(alignment
/// coordinates) per query. Used by the data-module traversal of the decoder.
class FunctionModuleMap {
public:
    explicit constexpr FunctionModuleMap(std::int32_t version) noexcept : dim_(dimensionForVersion(version)) {
        const std::int32_t d = dim_;
        fill(0, 0, 9, 9);
        fill(d - 8, 0, d, 9);
        fill(0, d - 8, 9, d);
        fill(6, 0, 7, d);
        fill(0, 6, d, 7);
        if (version >= 7) {
            fill(d - 11, 0, d - 8, 6);
            fill(0, d - 11, 6, d - 8);
        }
        const AlignmentCoordinates c = alignmentCoordinates(version);
        for (const std::int32_t cy : c) {
            for (const std::int32_t cx : c) {
                if (isAlignmentCenter(version, cx, cy)) {
                    fill(cx - 2, cy - 2, cx + 3, cy + 3);
                }
            }
        }
    }

    [[nodiscard]] constexpr bool test(std::int32_t x, std::int32_t y) const noexcept {
        const auto i = static_cast<std::size_t>(y) * kWordsPerRow + static_cast<std::size_t>(x >> 6);
        return ((bits_[i] >> static_cast<unsigned>(x & 63)) & 1U) != 0U;
    }

private:
    static constexpr std::size_t kWordsPerRow = (static_cast<std::size_t>(kMaxDimension) + 63U) / 64U;

    /// Sets the half-open rectangle [x0, x1) x [y0, y1), clipped to the symbol.
    constexpr void fill(std::int32_t x0, std::int32_t y0, std::int32_t x1, std::int32_t y1) noexcept {
        x0 = std::max(x0, 0);
        y0 = std::max(y0, 0);
        x1 = std::min(x1, dim_);
        y1 = std::min(y1, dim_);
        for (std::int32_t y = y0; y < y1; ++y) {
            for (std::int32_t x = x0; x < x1; ++x) {
                const auto i = static_cast<std::size_t>(y) * kWordsPerRow + static_cast<std::size_t>(x >> 6);
                bits_[i] |= std::uint64_t{1} << static_cast<unsigned>(x & 63);
            }
        }
    }

    std::int32_t dim_;
    std::array<std::uint64_t, static_cast<std::size_t>(kMaxDimension) * kWordsPerRow> bits_{};
};

/// One data mask as a 12 x 12 tile: every mask condition of Table 10 is
/// periodic with period 12 in both i and j (lcm of 2, 3 and 4).
class MaskTile {
public:
    explicit constexpr MaskTile(DataMask mask) noexcept {
        for (std::int32_t y = 0; y < kPeriod; ++y) {
            for (std::int32_t x = 0; x < kPeriod; ++x) {
                bits_[static_cast<std::size_t>(y * kPeriod + x)] = maskBit(mask, x, y) ? 1U : 0U;
            }
        }
    }
    [[nodiscard]] constexpr bool test(std::int32_t x, std::int32_t y) const noexcept {
        return bits_[static_cast<std::size_t>((y % kPeriod) * kPeriod + (x % kPeriod))] != 0U;
    }

private:
    static constexpr std::int32_t kPeriod = 12;
    std::array<std::uint8_t, static_cast<std::size_t>(kPeriod * kPeriod)> bits_{};
};

struct ModulePosition {
    std::int32_t x = 0;
    std::int32_t y = 0;
};

/// Position of bit `i` (0 = least significant) of the 15-bit format word,
/// first copy (around the top-left finder).
[[nodiscard]] constexpr ModulePosition formatBitPositionA(std::int32_t i) noexcept {
    if (i < 6) {
        return {8, i};
    }
    if (i == 6) {
        return {8, 7};
    }
    if (i == 7) {
        return {8, 8};
    }
    if (i == 8) {
        return {7, 8};
    }
    return {14 - i, 8};
}

/// Position of bit `i` of the 15-bit format word, second copy (split between
/// the top-right and bottom-left finders).
[[nodiscard]] constexpr ModulePosition formatBitPositionB(std::int32_t version, std::int32_t i) noexcept {
    const std::int32_t dim = dimensionForVersion(version);
    if (i < 8) {
        return {dim - 1 - i, 8};
    }
    return {8, dim - 15 + i};
}

/// Position of bit `i` (0..17) of the version word, copy A (top-right block)
/// and copy B (bottom-left block, transposed).
[[nodiscard]] constexpr ModulePosition versionBitPositionA(std::int32_t version, std::int32_t i) noexcept {
    return {dimensionForVersion(version) - 11 + i % 3, i / 3};
}
[[nodiscard]] constexpr ModulePosition versionBitPositionB(std::int32_t version, std::int32_t i) noexcept {
    return {i / 3, dimensionForVersion(version) - 11 + i % 3};
}

/// Number of data modules counted from the layout must equal rawDataModules.
[[nodiscard]] constexpr std::int32_t countDataModules(std::int32_t version) noexcept {
    const std::int32_t dim = dimensionForVersion(version);
    std::int32_t n = 0;
    for (std::int32_t y = 0; y < dim; ++y) {
        for (std::int32_t x = 0; x < dim; ++x) {
            n += isFunctionModule(version, x, y) ? 0 : 1;
        }
    }
    return n;
}
static_assert(countDataModules(1) == rawDataModules(1));
static_assert(countDataModules(2) == rawDataModules(2));
static_assert(countDataModules(7) == rawDataModules(7));
static_assert(countDataModules(14) == rawDataModules(14));

// ---------------------------------------------------------------------------
// Bitstream
// ---------------------------------------------------------------------------

/// Character count indicator length (Table 3).
[[nodiscard]] constexpr std::int32_t characterCountBits(SegmentMode mode, std::int32_t version) noexcept {
    const std::int32_t range = version <= 9 ? 0 : (version <= 26 ? 1 : 2);
    switch (mode) {
    case SegmentMode::Numeric: return std::array<std::int32_t, 3>{10, 12, 14}[static_cast<std::size_t>(range)];
    case SegmentMode::Alphanumeric: return std::array<std::int32_t, 3>{9, 11, 13}[static_cast<std::size_t>(range)];
    case SegmentMode::Byte: return std::array<std::int32_t, 3>{8, 16, 16}[static_cast<std::size_t>(range)];
    case SegmentMode::Kanji: return std::array<std::int32_t, 3>{8, 10, 12}[static_cast<std::size_t>(range)];
    case SegmentMode::Terminator:
    case SegmentMode::StructuredAppend:
    case SegmentMode::Fnc1First:
    case SegmentMode::Eci:
    case SegmentMode::Fnc1Second: return 0;
    }
    return 0;
}

/// Alphanumeric character set (Table 5), value -> character.
inline constexpr std::array<char, 45> kAlphanumericChars{
    '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L', 'M',
    'N', 'O', 'P', 'Q', 'R', 'S', 'T', 'U', 'V', 'W', 'X', 'Y', 'Z', ' ', '$', '%', '*', '+', '-', '.', '/', ':'};

} // namespace pmvision::spec
