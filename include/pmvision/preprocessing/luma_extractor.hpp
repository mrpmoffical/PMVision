// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

/// ILumaExtractor for every PixelFormat.
///  * Gray8 / NV12 / NV21 / I420 / YV12: zero-copy sub-view of plane 0.
///  * RGB24 / BGR24: BT.601 luma, Y = (77 R + 150 G + 29 B + 128) >> 8,
///    written into a cache-aligned arena image.
/// The returned view covers `roi ∩ frame bounds`; its (0, 0) is roi's top-left.
class PMVISION_API LumaExtractor final : public ILumaExtractor {
public:
    LumaExtractor() noexcept = default;
    ~LumaExtractor() override;

    [[nodiscard]] Status extract(const FrameView& frame, const Rect& roi, ArenaAllocator& arena,
                                 GrayView& out) noexcept override;
};

} // namespace pmvision
