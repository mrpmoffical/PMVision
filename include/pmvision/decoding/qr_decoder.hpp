// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Reads format and version information from a sampled symbol.
class PMVISION_API IFunctionInfoReader {
public:
    virtual ~IFunctionInfoReader();
    IFunctionInfoReader(const IFunctionInfoReader&) = delete;
    IFunctionInfoReader& operator=(const IFunctionInfoReader&) = delete;
    IFunctionInfoReader(IFunctionInfoReader&&) = delete;
    IFunctionInfoReader& operator=(IFunctionInfoReader&&) = delete;

    [[nodiscard]] virtual Result<FormatInfo> readFormat(const ModuleMatrix& modules) const noexcept = 0;
    /// Versions 1..6 are derived from the dimension; 7..40 from BCH(18,6).
    [[nodiscard]] virtual Result<VersionInfo> readVersion(const ModuleMatrix& modules) const noexcept = 0;

protected:
    IFunctionInfoReader() = default;
};

/// Converts ECI-designated byte segments and Shift-JIS Kanji to UTF-8.
class PMVISION_API ICharsetConverter {
public:
    virtual ~ICharsetConverter();
    ICharsetConverter(const ICharsetConverter&) = delete;
    ICharsetConverter& operator=(const ICharsetConverter&) = delete;
    ICharsetConverter(ICharsetConverter&&) = delete;
    ICharsetConverter& operator=(ICharsetConverter&&) = delete;

    /// Appends the UTF-8 form of `input` (encoded per ECI `designator`) to
    /// `output`; returns bytes written or UnsupportedFeature / OutOfMemory.
    [[nodiscard]] virtual Result<std::size_t> toUtf8(std::uint32_t eciDesignator,
                                                     std::span<const std::uint8_t> input,
                                                     std::span<std::uint8_t> output) const noexcept = 0;
    /// One 13-bit QR Kanji value -> UTF-8 (1..3 bytes written).
    [[nodiscard]] virtual Result<std::size_t> kanjiToUtf8(std::uint16_t qrKanjiValue,
                                                          std::span<std::uint8_t> output) const noexcept = 0;

protected:
    ICharsetConverter() = default;
};

/// Parses the de-interleaved, error-corrected data codewords into segments
/// (Numeric, Alphanumeric, Byte, Kanji, ECI, Structured Append, FNC1).
class PMVISION_API IBitstreamParser {
public:
    virtual ~IBitstreamParser();
    IBitstreamParser(const IBitstreamParser&) = delete;
    IBitstreamParser& operator=(const IBitstreamParser&) = delete;
    IBitstreamParser(IBitstreamParser&&) = delete;
    IBitstreamParser& operator=(IBitstreamParser&&) = delete;

    [[nodiscard]] virtual Status parse(std::span<const std::uint8_t> dataCodewords, std::int32_t version,
                                       QrDecodeResult& out) noexcept = 0;

protected:
    IBitstreamParser() = default;
};

struct QrDecoderOptions {
    bool tryMirrored = true;       ///< Retry with the transposed matrix.
    bool useErasures = true;       ///< Mark low-confidence modules' codewords as erasures.
    std::uint8_t maxFormatBitErrors = 3;
};

/// Full ISO/IEC 18004 decode of a sampled module matrix: format/version info,
/// function-pattern masking, data unmasking, codeword extraction, block
/// de-interleaving, Reed-Solomon correction and bitstream parsing.
/// Collaborators (IFunctionInfoReader, IReedSolomonDecoder, IBitstreamParser)
/// are constructor-injected into the concrete decoder.
class PMVISION_API IQrDecoder {
public:
    virtual ~IQrDecoder();
    IQrDecoder(const IQrDecoder&) = delete;
    IQrDecoder& operator=(const IQrDecoder&) = delete;
    IQrDecoder(IQrDecoder&&) = delete;
    IQrDecoder& operator=(IQrDecoder&&) = delete;

    /// `moduleConfidence` is optional (empty span): per-module confidence in
    /// [0, 255] indexed y * kMaxDimension + x, used to derive erasures.
    [[nodiscard]] virtual Status decode(const ModuleMatrix& modules,
                                        std::span<const std::uint8_t> moduleConfidence,
                                        ArenaAllocator& scratch, QrDecodeResult& out) noexcept = 0;
    [[nodiscard]] virtual const QrDecoderOptions& options() const noexcept = 0;

protected:
    IQrDecoder() = default;
};

} // namespace pmvision
