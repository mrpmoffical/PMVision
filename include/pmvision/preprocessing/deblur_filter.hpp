// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/core/parallel.hpp"
#include "pmvision/export.hpp"
#include "pmvision/preprocessing/preprocessor.hpp"

namespace pmvision {

struct DeblurParams {
    std::int32_t iterations = 4;  ///< Landweber iterations (1..8); each applies K twice.
    float relaxation = 1.5F;      ///< beta in (0, 2): u_{k+1} = u_k + beta K (g - K u_k).
};

/// Directional deconvolution of a linear (box) motion kernel K of length
/// BlurEstimate::lengthPx along BlurEstimate::angleRad, by reblurred Van
/// Cittert (Landweber) iteration:
///     u_0 = g,   u_{k+1} = clamp(u_k + beta K (g - K u_k)).
/// K is symmetric, so this is gradient descent on |g - K u|^2. After k steps
/// a frequency with kernel response H is restored by 1 - (1 - beta H^2)^k,
/// which keeps its sign for every H, including the negative lobes of the
/// box spectrum. Plain Van Cittert (u += beta (g - K u)) inverts those lobes
/// and was measured to *lower* module accuracy at oblique blur angles.
///
/// Recoverable range: blur up to about two modules. Beyond ~2.3 modules the
/// spectral null of the box kernel falls on the module frequency and the
/// information is lost; no linear filter brings it back.
///
/// Cost is independent of the kernel length: K is evaluated with a shear /
/// prefix-sum / unshear decomposition (constant work per pixel), with a
/// transpose when the blur is closer to vertical than horizontal.
/// Scratch memory: one int32 prefix image of (h + |tan|*w) x (w + L), one
/// int16 residual image and up to three 8-bit images, all taken from the
/// arena and released on return.
class PMVISION_API DirectionalDeblurFilter final : public IDeblurFilter {
public:
    /// Longer estimates are clamped (blur beyond ~2 modules is unrecoverable anyway).
    static constexpr float kMaxKernelLengthPx = 64.0F;
    static constexpr std::int32_t kMaxIterations = 8;
    /// Shorter estimates leave the image unchanged (copied).
    static constexpr float kMinKernelLengthPx = 1.5F;

    /// `executor` (optional, not owned) splits the shear, kernel and unshear
    /// passes over its threads; the output is bit-identical to serial.
    explicit DirectionalDeblurFilter(const DeblurParams& params = {}, IParallelExecutor* executor = nullptr) noexcept;
    ~DirectionalDeblurFilter() override;

    [[nodiscard]] Status apply(GrayView src, MutableGrayView dst, const BlurEstimate& blur,
                               ArenaAllocator& scratch) noexcept override;

private:
    DeblurParams params_;
    IParallelExecutor* executor_ = nullptr;
};

/// Applies the linear motion (box) kernel K used by DirectionalDeblurFilter:
/// dst = mean of src over a segment of `lengthPx` centred on each pixel along
/// `angleRad`, borders replicated. Constant cost per pixel. Exposed for
/// simulation, verification and custom restoration schemes.
[[nodiscard]] PMVISION_API Status applyMotionKernel(GrayView src, MutableGrayView dst, float lengthPx,
                                                    float angleRad, ArenaAllocator& scratch) noexcept;

} // namespace pmvision
