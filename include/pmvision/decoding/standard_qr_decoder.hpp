// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/decoding/reed_solomon.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// ISO/IEC 18004 decoder for a sampled module matrix:
///   format info -> version check -> data unmasking -> codeword extraction
///   (zig-zag placement, clause 7.7.3) -> block de-interleaving (7.6) ->
///   Reed-Solomon per block -> bitstream parsing.
///
/// Erasures: if a block is uncorrectable and per-module confidence was
/// supplied, the block is retried with its least confident codewords
/// (confidence < erasureConfidence, at most eccPerBlock - 2 of them) marked
/// as erasures; RS then corrects 2e + f <= ecc instead of 2e <= ecc.
/// Mirrored symbols (transposed matrix) are retried when enabled.
/// Allocation-free; ~12 KB of stack plus one ModuleMatrix from `scratch`
/// for the mirrored retry.
class PMVISION_API QrDecoder final : public IQrDecoder {
public:
    QrDecoder(const IFunctionInfoReader& functionInfo, IReedSolomonDecoder& reedSolomon, IBitstreamParser& parser,
              const QrDecoderOptions& options = {}) noexcept;
    ~QrDecoder() override;

    /// Errors: FormatInfoUnreadable, VersionInfoUnreadable (also when the
    /// decoded version disagrees with the matrix dimension; out.version then
    /// holds the decoded version), TooManyErrors, BitstreamCorrupt,
    /// UnsupportedFeature, OutOfMemory.
    [[nodiscard]] Status decode(const ModuleMatrix& modules, std::span<const std::uint8_t> moduleConfidence,
                                ArenaAllocator& scratch, QrDecodeResult& out) noexcept override;
    [[nodiscard]] const QrDecoderOptions& options() const noexcept override { return options_; }

    /// Confidence below which a codeword becomes an erasure candidate.
    static constexpr std::uint8_t kErasureConfidence = 96;
    /// EC codewords kept unused when erasures are applied, as error
    /// detection: erasure decoding of a block is accepted only if
    /// e + 2t <= eccPerBlock - p - kErasureDetectionMargin. Without this
    /// margin, marking (nearly) all redundancy as erasures turns garbage into
    /// "valid" codewords (miscorrection probability ~ n * 255 / 256^2 for a
    /// margin of 2); with 4 spare codewords it is below ~1e-9 per block.
    static constexpr std::size_t kErasureDetectionMargin = 4;

private:
    [[nodiscard]] Status decodeOnce(const ModuleMatrix& modules, std::span<const std::uint8_t> confidence,
                                    bool transposedConfidence, QrDecodeResult& out) noexcept;

    const IFunctionInfoReader& functionInfo_;
    IReedSolomonDecoder& reedSolomon_;
    IBitstreamParser& parser_;
    QrDecoderOptions options_;
};

} // namespace pmvision
