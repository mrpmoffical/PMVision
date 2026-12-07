// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/bch.hpp"

#include <bit>
#include <span>

namespace pmvision {

namespace {

constexpr std::uint8_t kCorrectable = 3;

[[nodiscard]] std::span<const std::uint32_t> table(BchDecoder::Code code) noexcept {
    return code == BchDecoder::Code::FormatInfo ? std::span<const std::uint32_t>{bch::kFormatCodewords}
                                                : std::span<const std::uint32_t>{bch::kVersionCodewords};
}

[[nodiscard]] const bch::CodeParams& params(BchDecoder::Code code) noexcept {
    return code == BchDecoder::Code::FormatInfo ? bch::kFormatCode : bch::kVersionCode;
}

} // namespace

BchDecoder::BchDecoder(Code code) noexcept : code_(code) {}
BchDecoder::~BchDecoder() = default;

std::uint8_t BchDecoder::codeLength() const noexcept { return params(code_).n; }
std::uint8_t BchDecoder::dataLength() const noexcept { return params(code_).k; }
std::uint8_t BchDecoder::correctableErrors() const noexcept { return kCorrectable; }

std::uint32_t BchDecoder::encode(std::uint32_t data) const noexcept { return bch::encode(params(code_), data); }

bool BchDecoder::candidateAllowed(std::uint32_t data) const noexcept {
    if (code_ == Code::VersionInfo && restrictVersions_) {
        return data >= 7 && data <= 40;
    }
    return true;
}

Result<BchDecodeResult> BchDecoder::decode(std::uint32_t received) const noexcept {
    const std::uint32_t mask = (1U << codeLength()) - 1U;
    const std::uint32_t word = received & mask;
    const std::span<const std::uint32_t> codewords = table(code_);
    int bestDistance = 64;
    std::uint32_t bestData = 0;
    for (std::size_t i = 0; i < codewords.size(); ++i) {
        const auto data = static_cast<std::uint32_t>(i);
        if (!candidateAllowed(data)) {
            continue;
        }
        const int d = std::popcount(word ^ codewords[i]);
        if (d < bestDistance) {
            bestDistance = d;
            bestData = data;
        }
    }
    if (bestDistance > kCorrectable) {
        return ErrorCode::NotFound;
    }
    return BchDecodeResult{bestData, static_cast<std::uint8_t>(bestDistance)};
}

Result<BchDecodeResult> BchDecoder::decodePair(std::uint32_t copyA, std::uint32_t copyB) const noexcept {
    const std::uint32_t mask = (1U << codeLength()) - 1U;
    const std::uint32_t a = copyA & mask;
    const std::uint32_t b = copyB & mask;
    const std::span<const std::uint32_t> codewords = table(code_);
    // Primary criterion: best single-copy distance; tie-break: sum of both.
    int bestMin = 64;
    int bestSum = 128;
    std::uint32_t bestData = 0;
    for (std::size_t i = 0; i < codewords.size(); ++i) {
        const auto data = static_cast<std::uint32_t>(i);
        if (!candidateAllowed(data)) {
            continue;
        }
        const int da = std::popcount(a ^ codewords[i]);
        const int db = std::popcount(b ^ codewords[i]);
        const int mn = da < db ? da : db;
        const int sum = da + db;
        if (mn < bestMin || (mn == bestMin && sum < bestSum)) {
            bestMin = mn;
            bestSum = sum;
            bestData = data;
        }
    }
    if (bestMin > kCorrectable) {
        return ErrorCode::NotFound;
    }
    return BchDecodeResult{bestData, static_cast<std::uint8_t>(bestMin)};
}

} // namespace pmvision
