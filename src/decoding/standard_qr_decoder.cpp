// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/standard_qr_decoder.hpp"

#include <algorithm>
#include <array>

#include "pmvision/decoding/qr_spec.hpp"

namespace pmvision {

namespace {

constexpr std::size_t kMaxBlocks = 81;

/// Reads all codewords in placement order (unmasked) and the minimum module
/// confidence of each codeword (255 when no confidence is supplied).
void readCodewords(const ModuleMatrix& m, DataMask mask, std::span<const std::uint8_t> confidence,
                   bool transposedConfidence, std::span<std::uint8_t> codewords,
                   std::span<std::uint8_t> codewordConfidence) noexcept {
    const std::int32_t version = m.version();
    const std::int32_t dim = m.dimension();
    const std::size_t total = codewords.size();
    std::size_t bit = 0;
    std::fill(codewords.begin(), codewords.end(), std::uint8_t{0});
    std::fill(codewordConfidence.begin(), codewordConfidence.end(), std::uint8_t{255});
    const bool haveConfidence = confidence.size() >= static_cast<std::size_t>(kMaxDimension * kMaxDimension);
    const spec::FunctionModuleMap function(version);
    const spec::MaskTile maskTile(mask);
    for (std::int32_t right = dim - 1; right >= 1; right -= 2) {
        if (right == 6) {
            right = 5; // skip the vertical timing pattern
        }
        const bool upward = ((right + 1) & 2) == 0;
        for (std::int32_t vert = 0; vert < dim; ++vert) {
            const std::int32_t y = upward ? dim - 1 - vert : vert;
            for (std::int32_t j = 0; j < 2; ++j) {
                const std::int32_t x = right - j;
                if (function.test(x, y)) {
                    continue;
                }
                const std::size_t cw = bit >> 3U;
                if (cw >= total) {
                    return; // remainder bits
                }
                const bool dark = m.get(x, y) != maskTile.test(x, y);
                if (dark) {
                    codewords[cw] = static_cast<std::uint8_t>(codewords[cw] | (0x80U >> (bit & 7U)));
                }
                if (haveConfidence) {
                    const std::size_t idx = transposedConfidence
                                                ? static_cast<std::size_t>(x) * kMaxDimension + static_cast<std::size_t>(y)
                                                : static_cast<std::size_t>(y) * kMaxDimension + static_cast<std::size_t>(x);
                    codewordConfidence[cw] = std::min(codewordConfidence[cw], confidence[idx]);
                }
                ++bit;
            }
        }
    }
}

} // namespace

QrDecoder::QrDecoder(const IFunctionInfoReader& functionInfo, IReedSolomonDecoder& reedSolomon,
                     IBitstreamParser& parser, const QrDecoderOptions& options) noexcept
    : functionInfo_(functionInfo), reedSolomon_(reedSolomon), parser_(parser), options_(options) {}

QrDecoder::~QrDecoder() = default;

Status QrDecoder::decode(const ModuleMatrix& modules, std::span<const std::uint8_t> moduleConfidence,
                         ArenaAllocator& scratch, QrDecodeResult& out) noexcept {
    if (!isValidVersion(modules.version())) {
        return ErrorCode::InvalidArgument;
    }
    const Status first = decodeOnce(modules, moduleConfidence, false, out);
    if (first || !options_.tryMirrored || first.code() == ErrorCode::OutOfMemory ||
        first.code() == ErrorCode::UnsupportedFeature) {
        return first;
    }
    const ScopedArenaRewind rewind(scratch);
    const std::span<ModuleMatrix> mirrored = scratch.allocateConstructed<ModuleMatrix>(1);
    if (mirrored.empty()) {
        return first;
    }
    mirrored[0] = modules;
    mirrored[0].transpose();
    const std::int32_t firstVersion = out.version;
    const Status second = decodeOnce(mirrored[0], moduleConfidence, true, out);
    if (second) {
        out.metrics.mirrored = true;
        return second;
    }
    // Report the error of the original orientation (more informative).
    out.version = firstVersion;
    return first;
}

Status QrDecoder::decodeOnce(const ModuleMatrix& modules, std::span<const std::uint8_t> confidence,
                             bool transposedConfidence, QrDecodeResult& out) noexcept {
    const std::int32_t version = modules.version();
    const Result<FormatInfo> format = functionInfo_.readFormat(modules);
    if (!format || format->bitErrors > options_.maxFormatBitErrors) {
        return ErrorCode::FormatInfoUnreadable;
    }
    const Result<VersionInfo> vinfo = functionInfo_.readVersion(modules);
    if (!vinfo) {
        return vinfo.status();
    }
    if (vinfo->version != version) {
        out.version = vinfo->version;
        return ErrorCode::VersionInfoUnreadable;
    }

    const spec::BlockLayout layout = spec::blockLayout(version, format->ecLevel);
    const auto total = static_cast<std::size_t>(layout.totalCodewords);
    std::array<std::uint8_t, kMaxCodewords> codewords{};
    std::array<std::uint8_t, kMaxCodewords> cwConfidence{};
    readCodewords(modules, format->mask, confidence, transposedConfidence,
                  std::span<std::uint8_t>{codewords.data(), total}, std::span<std::uint8_t>{cwConfidence.data(), total});

    std::array<std::uint8_t, kMaxDataCodewords> data{};
    std::size_t dataOffset = 0;
    DecodeMetrics metrics;
    metrics.formatBitErrors = format->bitErrors;
    metrics.versionBitErrors = vinfo->bitErrors;

    const auto blocks = static_cast<std::size_t>(layout.blockCount);
    const auto ecc = static_cast<std::size_t>(layout.eccPerBlock);
    const auto budget = ecc - static_cast<std::size_t>(spec::misdecodeProtection(version, format->ecLevel));
    if (blocks == 0 || blocks > kMaxBlocks) {
        return ErrorCode::Internal;
    }
    // Interleaved position of codeword k of block b:
    //   data:  k < shortData:  k * blocks + b
    //          k == shortData (long blocks only): shortData * blocks + (b - shortBlocks)
    //   ecc:   dataCodewords + k * blocks + b
    const auto shortData = static_cast<std::size_t>(layout.shortDataCodewords);
    const auto shortBlocks = static_cast<std::size_t>(layout.shortBlocks);
    const auto dataTotal = static_cast<std::size_t>(layout.dataCodewords);
    for (std::size_t b = 0; b < blocks; ++b) {
        const std::size_t dataLen = shortData + (b >= shortBlocks ? 1U : 0U);
        const std::size_t len = dataLen + ecc;
        std::array<std::uint8_t, kMaxBlockCodewords> block{};
        std::array<std::uint8_t, kMaxBlockCodewords> blockConf{};
        for (std::size_t k = 0; k < len; ++k) {
            std::size_t pos = 0;
            if (k < shortData) {
                pos = k * blocks + b;
            } else if (k < dataLen) {
                pos = shortData * blocks + (b - shortBlocks);
            } else {
                pos = dataTotal + (k - dataLen) * blocks + b;
            }
            block[k] = codewords[pos];
            blockConf[k] = cwConfidence[pos];
        }
        const std::span<std::uint8_t> blockSpan{block.data(), len};
        Result<RsDecodeStats> rs = reedSolomon_.decode(blockSpan, ecc, {});
        if (rs && 2U * static_cast<std::size_t>(rs->errorsCorrected) > budget) {
            rs = ErrorCode::TooManyErrors; // beyond the misdecode-protected capacity
        }
        if (!rs && rs.error() == ErrorCode::TooManyErrors && options_.useErasures &&
            budget > kErasureDetectionMargin) {
            // Least confident codewords first, below the threshold only.
            std::array<std::uint16_t, kMaxBlockCodewords> order{};
            std::size_t candidates = 0;
            for (std::size_t k = 0; k < len; ++k) {
                if (blockConf[k] < kErasureConfidence) {
                    order[candidates++] = static_cast<std::uint16_t>(k);
                }
            }
            std::sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(candidates),
                      [&](std::uint16_t x, std::uint16_t y) { return blockConf[x] < blockConf[y]; });
            const std::size_t erasureBudget = budget - kErasureDetectionMargin;
            const std::size_t maxErasures = std::min(candidates, erasureBudget);
            if (maxErasures > 0) {
                std::sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(maxErasures));
                rs = reedSolomon_.decode(blockSpan, ecc,
                                         std::span<const std::uint16_t>{order.data(), maxErasures});
                if (rs && maxErasures + 2U * static_cast<std::size_t>(rs->errorsCorrected) > erasureBudget) {
                    rs = ErrorCode::TooManyErrors;
                }
            }
        }
        if (!rs) {
            return rs.error() == ErrorCode::TooManyErrors ? Status{ErrorCode::TooManyErrors} : rs.status();
        }
        metrics.codewordErrorsCorrected =
            static_cast<std::uint16_t>(metrics.codewordErrorsCorrected + rs->errorsCorrected);
        metrics.erasuresCorrected = static_cast<std::uint16_t>(metrics.erasuresCorrected + rs->erasuresCorrected);
        std::copy_n(block.begin(), dataLen, data.begin() + static_cast<std::ptrdiff_t>(dataOffset));
        dataOffset += dataLen;
    }

    if (const Status s = parser_.parse(std::span<const std::uint8_t>{data.data(), dataOffset}, version, out); !s) {
        return s;
    }
    if (out.segments.empty()) {
        // A data bit stream holds at least one segment (ISO/IEC 18004 data
        // encodation); an immediate terminator is typical of miscorrected noise.
        return ErrorCode::BitstreamCorrupt;
    }
    out.version = version;
    out.ecLevel = format->ecLevel;
    out.mask = format->mask;
    out.metrics = metrics;
    return Status::ok();
}

} // namespace pmvision
