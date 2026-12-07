// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "pmvision/core/static_vector.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

// ---------------------------------------------------------------------------
// ISO/IEC 18004 constants
// ---------------------------------------------------------------------------
inline constexpr std::int32_t kMinVersion = 1;
inline constexpr std::int32_t kMaxVersion = 40;
inline constexpr std::int32_t kMaxDimension = 17 + 4 * kMaxVersion; // 177
/// Largest total codeword count (version 40).
inline constexpr std::size_t kMaxCodewords = 3706;
/// Largest data codeword count (40-L).
inline constexpr std::size_t kMaxDataCodewords = 2956;
/// Upper bound of decoded UTF-8 payload: 7089 numeric digits (40-L) is the
/// longest; Kanji (1817 chars x 3 UTF-8 bytes = 5451) is below that.
inline constexpr std::size_t kMaxPayloadBytes = 7168;
inline constexpr std::size_t kMaxSegments = 64;

[[nodiscard]] constexpr std::int32_t dimensionForVersion(std::int32_t version) noexcept { return 17 + 4 * version; }
[[nodiscard]] constexpr std::int32_t versionForDimension(std::int32_t dimension) noexcept {
    return (dimension - 17) % 4 == 0 ? (dimension - 17) / 4 : 0;
}
[[nodiscard]] constexpr bool isValidVersion(std::int32_t version) noexcept {
    return version >= kMinVersion && version <= kMaxVersion;
}

/// Error correction level. Enumerators follow the 2-bit format-info encoding
/// (L=01, M=00, Q=11, H=10).
enum class EcLevel : std::uint8_t { M = 0, L = 1, H = 2, Q = 3 };

/// Data mask pattern reference 000..111.
enum class DataMask : std::uint8_t { M000 = 0, M001, M010, M011, M100, M101, M110, M111 };

/// Mode indicators (4 bits).
enum class SegmentMode : std::uint8_t {
    Terminator      = 0x0,
    Numeric         = 0x1,
    Alphanumeric    = 0x2,
    StructuredAppend= 0x3,
    Byte            = 0x4,
    Fnc1First       = 0x5,
    Eci             = 0x7,
    Kanji           = 0x8,
    Fnc1Second      = 0x9
};

[[nodiscard]] PMVISION_API std::string_view toString(EcLevel level) noexcept;
[[nodiscard]] PMVISION_API std::string_view toString(SegmentMode mode) noexcept;

struct FormatInfo {
    EcLevel ecLevel = EcLevel::M;
    DataMask mask = DataMask::M000;
    std::uint8_t bitErrors = 0; ///< Hamming distance of the best BCH(15,5) match.
};

struct VersionInfo {
    std::int32_t version = 0;
    std::uint8_t bitErrors = 0; ///< Hamming distance of the best BCH(18,6) match.
};

// ---------------------------------------------------------------------------
// Module matrix
// ---------------------------------------------------------------------------

/// Sampled symbol: one byte per module (1 = dark). Fixed 177x177 storage so
/// it never allocates; trivially copyable (arena friendly). ~31 KB.
class ModuleMatrix {
public:
    constexpr ModuleMatrix() noexcept = default;

    constexpr void reset(std::int32_t dimension) noexcept {
        dimension_ = (dimension > 0 && dimension <= kMaxDimension) ? dimension : 0;
        for (std::size_t i = 0; i < cells_.size(); ++i) {
            cells_[i] = 0;
        }
    }
    [[nodiscard]] constexpr std::int32_t dimension() const noexcept { return dimension_; }
    [[nodiscard]] constexpr std::int32_t version() const noexcept { return versionForDimension(dimension_); }

    [[nodiscard]] constexpr bool get(std::int32_t x, std::int32_t y) const noexcept {
        return cells_[index(x, y)] != 0;
    }
    constexpr void set(std::int32_t x, std::int32_t y, bool dark) noexcept {
        cells_[index(x, y)] = dark ? 1 : 0;
    }
    constexpr void flip(std::int32_t x, std::int32_t y) noexcept { cells_[index(x, y)] ^= 1U; }

    /// Transposes in place (decoding of mirrored symbols).
    constexpr void transpose() noexcept {
        for (std::int32_t y = 0; y < dimension_; ++y) {
            for (std::int32_t x = y + 1; x < dimension_; ++x) {
                const std::uint8_t t = cells_[index(x, y)];
                cells_[index(x, y)] = cells_[index(y, x)];
                cells_[index(y, x)] = t;
            }
        }
    }

private:
    [[nodiscard]] static constexpr std::size_t index(std::int32_t x, std::int32_t y) noexcept {
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(kMaxDimension) + static_cast<std::size_t>(x);
    }

    std::array<std::uint8_t, static_cast<std::size_t>(kMaxDimension * kMaxDimension)> cells_{};
    std::int32_t dimension_ = 0;
};

// ---------------------------------------------------------------------------
// Decode result
// ---------------------------------------------------------------------------

/// One decoded segment. Text lives in QrDecodeResult::payload at
/// [offset, offset + length).
struct DecodedSegment {
    SegmentMode mode = SegmentMode::Byte;
    std::uint32_t eciDesignator = 0; ///< Active ECI (0 = default; ISO 8859-1 per standard, UTF-8 heuristics optional).
    std::uint32_t offset = 0;
    std::uint32_t length = 0;
    std::uint32_t characterCount = 0; ///< As encoded in the bitstream.
};

struct StructuredAppendInfo {
    bool present = false;
    std::uint8_t sequenceIndex = 0; ///< 0..15
    std::uint8_t totalSymbols = 0;  ///< 1..16
    std::uint8_t parity = 0;
};

struct DecodeMetrics {
    std::uint16_t codewordErrorsCorrected = 0;
    std::uint16_t erasuresCorrected = 0;
    std::uint8_t formatBitErrors = 0;
    std::uint8_t versionBitErrors = 0;
    bool mirrored = false;
};

/// Complete, allocation-free decode result (~7.6 KB).
struct QrDecodeResult {
    std::int32_t version = 0;
    EcLevel ecLevel = EcLevel::M;
    DataMask mask = DataMask::M000;
    StructuredAppendInfo structuredAppend{};
    bool fnc1 = false;              ///< GS1 / AIM FNC1 mode present.
    std::uint8_t fnc1ApplicationIndicator = 0;
    DecodeMetrics metrics{};
    StaticVector<DecodedSegment, kMaxSegments> segments{};
    std::array<std::uint8_t, kMaxPayloadBytes> payload{}; ///< UTF-8 text (or raw bytes for binary ECI).
    std::uint32_t payloadLength = 0;

    [[nodiscard]] std::span<const std::uint8_t> bytes() const noexcept { return {payload.data(), payloadLength}; }
    [[nodiscard]] std::string_view text() const noexcept {
        return {reinterpret_cast<const char*>(payload.data()), payloadLength}; // NOLINT
    }
    void clear() noexcept {
        *this = QrDecodeResult{};
    }
};

} // namespace pmvision
