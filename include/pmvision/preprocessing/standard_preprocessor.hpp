// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

struct PreprocessorOptions {
    bool enableDeblur = true;
    bool analyzeBlur = true;
};

/// IPreprocessor composed from injected strategies (non-owning; every
/// collaborator must outlive this object):
///   luma(roi) -> blur analysis -> [directional deblur] -> integral -> binarise.
/// All intermediate images live in the caller's arena.
class PMVISION_API StandardPreprocessor final : public IPreprocessor {
public:
    StandardPreprocessor(ILumaExtractor& luma, IIntegralImageBuilder& integral, IThresholder& thresholder,
                         IBlurAnalyzer* blurAnalyzer, IDeblurFilter* deblurFilter,
                         const PreprocessorOptions& options = {}) noexcept;
    ~StandardPreprocessor() override;

    [[nodiscard]] Status process(const FrameView& frame, const Rect& roi, Point2f motionHint, ArenaAllocator& arena,
                                 PreprocessedFrame& out) noexcept override;

private:
    ILumaExtractor& luma_;
    IIntegralImageBuilder& integral_;
    IThresholder& thresholder_;
    IBlurAnalyzer* blurAnalyzer_;
    IDeblurFilter* deblurFilter_;
    PreprocessorOptions options_;
};

} // namespace pmvision
