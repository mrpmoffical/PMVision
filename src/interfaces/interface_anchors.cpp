// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Out-of-line virtual destructors: each interface gets exactly one "key
// function", so its vtable and type_info are emitted once, inside pmvision.
// This keeps dynamic_cast / exceptions / RTTI consistent across shared-library
// boundaries (and across future language bindings).

#include "pmvision/camera/frame_source.hpp"
#include "pmvision/decoding/bch_decoder.hpp"
#include "pmvision/decoding/galois_field.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/decoding/reed_solomon.hpp"
#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/detection/finder_detector.hpp"
#include "pmvision/detection/multi_scale_scanner.hpp"
#include "pmvision/geometry/module_sampler.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"
#include "pmvision/pipeline/qr_pipeline.hpp"
#include "pmvision/pipeline/result_observer.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"
#include "pmvision/tracking/motion_tracker.hpp"

namespace pmvision {

IFrameSource::~IFrameSource() = default;
IFrameSourceFactory::~IFrameSourceFactory() = default;

ILumaExtractor::~ILumaExtractor() = default;
IIntegralImageBuilder::~IIntegralImageBuilder() = default;
IThresholder::~IThresholder() = default;
IBlurAnalyzer::~IBlurAnalyzer() = default;
IDeblurFilter::~IDeblurFilter() = default;
IPreprocessor::~IPreprocessor() = default;

IFinderDetector::~IFinderDetector() = default;
IFinderGrouper::~IFinderGrouper() = default;
IAlignmentDetector::~IAlignmentDetector() = default;
IMultiScaleScanner::~IMultiScaleScanner() = default;

IShutterCompensator::~IShutterCompensator() = default;
IModuleSampler::~IModuleSampler() = default;

IGaloisField::~IGaloisField() = default;
IReedSolomonDecoder::~IReedSolomonDecoder() = default;
IReedSolomonEncoder::~IReedSolomonEncoder() = default;
IBchDecoder::~IBchDecoder() = default;
IFunctionInfoReader::~IFunctionInfoReader() = default;
ICharsetConverter::~ICharsetConverter() = default;
IBitstreamParser::~IBitstreamParser() = default;
IQrDecoder::~IQrDecoder() = default;

IMotionTracker::~IMotionTracker() = default;

IResultObserver::~IResultObserver() = default;
IComponentFactory::~IComponentFactory() = default;
IQrPipeline::~IQrPipeline() = default;

} // namespace pmvision
