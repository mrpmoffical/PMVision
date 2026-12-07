// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/decoding/bch_decoder.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/export.hpp"

namespace pmvision {

/// Reads both copies of the format information (BCH(15,5)) and, for
/// versions >= 7, of the version information (BCH(18,6)) and decodes each
/// pair jointly (best combined Hamming distance, ISO/IEC 18004 7.9 / 7.10).
class PMVISION_API FunctionInfoReader final : public IFunctionInfoReader {
public:
    FunctionInfoReader(const IBchDecoder& formatCode, const IBchDecoder& versionCode) noexcept;
    ~FunctionInfoReader() override;

    [[nodiscard]] Result<FormatInfo> readFormat(const ModuleMatrix& modules) const noexcept override;
    /// For dimension-derived versions 1..6 returns that version with 0 errors.
    /// For >= 7 returns the decoded version, which may differ from the
    /// dimension (the caller then resamples with the decoded version).
    [[nodiscard]] Result<VersionInfo> readVersion(const ModuleMatrix& modules) const noexcept override;

private:
    const IBchDecoder& format_;
    const IBchDecoder& version_;
};

} // namespace pmvision
