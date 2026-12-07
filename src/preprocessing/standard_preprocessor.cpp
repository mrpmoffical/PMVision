// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/preprocessing/standard_preprocessor.hpp"

namespace pmvision {

StandardPreprocessor::StandardPreprocessor(ILumaExtractor& luma, IIntegralImageBuilder& integral,
                                           IThresholder& thresholder, IBlurAnalyzer* blurAnalyzer,
                                           IDeblurFilter* deblurFilter, const PreprocessorOptions& options) noexcept
    : luma_(luma),
      integral_(integral),
      thresholder_(thresholder),
      blurAnalyzer_(blurAnalyzer),
      deblurFilter_(deblurFilter),
      options_(options) {}

StandardPreprocessor::~StandardPreprocessor() = default;

Status StandardPreprocessor::process(const FrameView& frame, const Rect& roi, Point2f motionHint,
                                     ArenaAllocator& arena, PreprocessedFrame& out) noexcept {
    out = PreprocessedFrame{};
    const Rect region = roi.empty() ? frame.bounds() : roi.intersect(frame.bounds());
    if (region.empty()) {
        return ErrorCode::InvalidArgument;
    }
    GrayView gray{};
    if (const Status s = luma_.extract(frame, region, arena, gray); !s) {
        return s;
    }

    BlurEstimate blur{};
    if (options_.analyzeBlur && blurAnalyzer_ != nullptr) {
        blur = blurAnalyzer_->analyze(gray, gray.bounds(), motionHint);
    }
    bool deblurred = false;
    if (options_.enableDeblur && deblurFilter_ != nullptr && blur.exceedsThreshold) {
        const MutableGrayView sharp = arena.allocateImage<std::uint8_t>(gray.width(), gray.height());
        if (sharp.empty()) {
            return ErrorCode::OutOfMemory;
        }
        if (const Status s = deblurFilter_->apply(gray, sharp, blur, arena); !s) {
            return s;
        }
        gray = sharp;
        deblurred = true;
    }

    const MutableIntegralView integral = arena.allocateImage<std::uint32_t>(gray.width() + 1, gray.height() + 1);
    const MutableBinaryView binary = arena.allocateImage<std::uint8_t>(gray.width(), gray.height());
    if (integral.empty() || binary.empty()) {
        return ErrorCode::OutOfMemory;
    }
    if (const Status s = integral_.build(gray, integral, {}); !s) {
        return s;
    }
    if (const Status s = thresholder_.binarize(gray, integral, binary, arena); !s) {
        return s;
    }
    out.gray = gray;
    out.binary = binary;
    out.integral = integral;
    out.blur = blur;
    out.roi = region;
    out.deblurred = deblurred;
    return Status::ok();
}

} // namespace pmvision
