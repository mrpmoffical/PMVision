// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/function_info_reader.hpp"

#include "pmvision/decoding/qr_spec.hpp"

namespace pmvision {

FunctionInfoReader::FunctionInfoReader(const IBchDecoder& formatCode, const IBchDecoder& versionCode) noexcept
    : format_(formatCode), version_(versionCode) {}

FunctionInfoReader::~FunctionInfoReader() = default;

Result<FormatInfo> FunctionInfoReader::readFormat(const ModuleMatrix& modules) const noexcept {
    const std::int32_t version = modules.version();
    if (!isValidVersion(version)) {
        return ErrorCode::InvalidArgument;
    }
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    for (std::int32_t i = 0; i < 15; ++i) {
        const spec::ModulePosition pa = spec::formatBitPositionA(i);
        const spec::ModulePosition pb = spec::formatBitPositionB(version, i);
        a |= static_cast<std::uint32_t>(modules.get(pa.x, pa.y)) << static_cast<std::uint32_t>(i);
        b |= static_cast<std::uint32_t>(modules.get(pb.x, pb.y)) << static_cast<std::uint32_t>(i);
    }
    const Result<BchDecodeResult> r = format_.decodePair(a, b);
    if (!r) {
        return ErrorCode::FormatInfoUnreadable;
    }
    FormatInfo info;
    info.ecLevel = static_cast<EcLevel>((r->data >> 3U) & 3U);
    info.mask = static_cast<DataMask>(r->data & 7U);
    info.bitErrors = r->bitErrors;
    return info;
}

Result<VersionInfo> FunctionInfoReader::readVersion(const ModuleMatrix& modules) const noexcept {
    const std::int32_t version = modules.version();
    if (!isValidVersion(version)) {
        return ErrorCode::InvalidArgument;
    }
    if (version < 7) {
        return VersionInfo{version, 0};
    }
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    for (std::int32_t i = 0; i < 18; ++i) {
        const spec::ModulePosition pa = spec::versionBitPositionA(version, i);
        const spec::ModulePosition pb = spec::versionBitPositionB(version, i);
        a |= static_cast<std::uint32_t>(modules.get(pa.x, pa.y)) << static_cast<std::uint32_t>(i);
        b |= static_cast<std::uint32_t>(modules.get(pb.x, pb.y)) << static_cast<std::uint32_t>(i);
    }
    const Result<BchDecodeResult> r = version_.decodePair(a, b);
    if (!r) {
        return ErrorCode::VersionInfoUnreadable;
    }
    return VersionInfo{static_cast<std::int32_t>(r->data), r->bitErrors};
}

} // namespace pmvision
