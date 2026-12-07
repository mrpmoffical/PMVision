// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Umbrella header: the complete public API of pmvision.

#include "pmvision/export.hpp"
#include "pmvision/version.hpp"

#include "pmvision/core/arena_allocator.hpp"
#include "pmvision/core/frame_view.hpp"
#include "pmvision/core/image_view.hpp"
#include "pmvision/core/matrix.hpp"
#include "pmvision/core/parallel.hpp"
#include "pmvision/core/pixel_format.hpp"
#include "pmvision/core/ring_buffer.hpp"
#include "pmvision/core/simd.hpp"
#include "pmvision/core/static_vector.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/core/types.hpp"

#include "pmvision/camera/camera_config.hpp"
#include "pmvision/camera/frame_source.hpp"
#include "pmvision/camera/media_foundation_source.hpp" // Windows only (empty elsewhere)
#include "pmvision/camera/memory_frame_source.hpp"
#include "pmvision/camera/raw_convert.hpp"
#include "pmvision/camera/shutter_model.hpp"
#include "pmvision/camera/v4l2_source.hpp" // Linux only (empty elsewhere)

#include "pmvision/preprocessing/adaptive_thresholder.hpp"
#include "pmvision/preprocessing/blur_analyzer.hpp"
#include "pmvision/preprocessing/deblur_filter.hpp"
#include "pmvision/preprocessing/integral_image.hpp"
#include "pmvision/preprocessing/luma_extractor.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"
#include "pmvision/preprocessing/standard_preprocessor.hpp"

#include "pmvision/detection/alignment_detector.hpp"
#include "pmvision/detection/alignment_pattern_detector.hpp"
#include "pmvision/detection/detection_types.hpp"
#include "pmvision/detection/finder_detector.hpp"
#include "pmvision/detection/finder_pattern_detector.hpp"
#include "pmvision/detection/multi_scale_scanner.hpp"
#include "pmvision/detection/pyramid_scanner.hpp"

#include "pmvision/geometry/alignment_grid_refiner.hpp"
#include "pmvision/geometry/grid_module_sampler.hpp"
#include "pmvision/geometry/homography.hpp"
#include "pmvision/geometry/module_sampler.hpp"
#include "pmvision/geometry/sampling_grid.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"
#include "pmvision/geometry/shutter_compensators.hpp"
#include "pmvision/geometry/symbol_edge_locator.hpp"

#include "pmvision/decoding/bch.hpp"
#include "pmvision/decoding/bch_decoder.hpp"
#include "pmvision/decoding/bitstream_parser.hpp"
#include "pmvision/decoding/charset_converter.hpp"
#include "pmvision/decoding/function_info_reader.hpp"
#include "pmvision/decoding/galois_field.hpp"
#include "pmvision/decoding/gf256.hpp"
#include "pmvision/decoding/qr_decoder.hpp"
#include "pmvision/decoding/qr_spec.hpp"
#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/decoding/reed_solomon.hpp"
#include "pmvision/decoding/reed_solomon_codec.hpp"
#include "pmvision/decoding/standard_qr_decoder.hpp"

#include "pmvision/tracking/kalman_tracker.hpp"
#include "pmvision/tracking/motion_tracker.hpp"
#include "pmvision/tracking/motion_types.hpp"

#include "pmvision/pipeline/component_factory.hpp"
#include "pmvision/pipeline/pipeline_config.hpp"
#include "pmvision/pipeline/qr_pipeline.hpp"
#include "pmvision/pipeline/result_observer.hpp"
#include "pmvision/pipeline/standard_pipeline.hpp"
#include "pmvision/pipeline/symbol_reader.hpp"
