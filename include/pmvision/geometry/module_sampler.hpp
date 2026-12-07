// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <span>

#include "pmvision/core/image_view.hpp"
#include "pmvision/core/status.hpp"
#include "pmvision/decoding/qr_types.hpp"
#include "pmvision/export.hpp"
#include "pmvision/geometry/sampling_grid.hpp"

namespace pmvision {

/// Samples every module centre through a SamplingGrid and classifies it as
/// dark/light (local threshold around the sample, not a global cut).
class PMVISION_API IModuleSampler {
public:
    virtual ~IModuleSampler();
    IModuleSampler(const IModuleSampler&) = delete;
    IModuleSampler& operator=(const IModuleSampler&) = delete;
    IModuleSampler(IModuleSampler&&) = delete;
    IModuleSampler& operator=(IModuleSampler&&) = delete;

    /// `confidence` (optional, size >= kMaxDimension^2) receives per-module
    /// confidence 0..255 for erasure marking.
    [[nodiscard]] virtual Status sample(GrayView gray, const SamplingGrid& grid, ModuleMatrix& out,
                                        std::span<std::uint8_t> confidence) noexcept = 0;

protected:
    IModuleSampler() = default;
};

} // namespace pmvision
