// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

#include "pmvision/export.hpp"
#include "pmvision/geometry/shutter_compensator.hpp"

namespace pmvision {

/// Image -> module correspondences used to anchor a symbol: the three finder
/// centres (module 3.5 / dim-3.5) plus, in order of preference, the
/// bottom-right alignment pattern (module dim-6.5), the measured
/// bottom-right corner (module dim) or the parallelogram completion of the
/// finders (module dim-3.5; affine model).
struct SymbolAnchors {
    Point2f module[4]{};
    Point2f image[4]{};
};

[[nodiscard]] PMVISION_API SymbolAnchors symbolAnchors(const GeometryObservation& observation) noexcept;

/// Global shutter: one exact projective map, no correction field.
class PMVISION_API GlobalShutterCompensator final : public IShutterCompensator {
public:
    GlobalShutterCompensator() noexcept = default;
    ~GlobalShutterCompensator() override;

    [[nodiscard]] Status buildGrid(const GeometryObservation& observation, const MotionEstimate& motion,
                                   const ShutterModel& shutter, SamplingGrid& out) noexcept override;
    /// A global shutter has no line delay to observe: always NotFound.
    [[nodiscard]] Result<LineDelayObservation> estimateLineDelay(const GeometryObservation& observation,
                                                                 const MotionEstimate& motion,
                                                                 const ShutterModel& shutter) noexcept override;
};

struct RollingShutterParams {
    /// Lattice nodes per side of the correction field (3..17); 0 = automatic
    /// (dimension / 10 + 3).
    std::int32_t latticeNodes = 0;
    /// Assumed std-dev of a finder centre (px) for the line-delay estimate.
    float anchorSigmaPx = 0.3F;
    /// Line-delay estimates less precise than this (std-dev, ns) are discarded.
    double maxLineDelaySigmaNs = 5000.0;
};

/// Rolling shutter: line l is captured at t0 + dt_row * l, so a point moving
/// with image velocity v(p) is displaced by v(p) * dt_row * (l(p) - l_ref),
/// with l_ref the readout line of the symbol centre. The velocity field
/// includes translation, rotation (angular velocity) and scale rate
/// (approach/recede):  v(p) = v + w x (p - c) + s (p - c).
///
/// Pure translation yields an affine shear, which a homography already
/// absorbs; rotation and scale rate yield non-projective distortion, which is
/// stored in the SamplingGrid correction lattice. The anchors are first moved
/// to the reference time, so the base homography (and hence the tracked
/// position) refers to the capture time of the symbol centre.
///
/// estimateLineDelay() fits  p_i = S(m_i) + dt * v(p_i) (l(p_i) - l_ref)
/// with S a similarity (the symbol is square): least squares in
/// (a, b, tx, ty, dt). Its weight is min(1, (1 us)^2 / Var(dt)) so that
/// ShutterConfig::minEvidenceWeight counts well-determined observations.
/// The model assumes a near fronto-parallel view; perspective foreshortening
/// biases single estimates, which is why AutoDetect accumulates evidence
/// over many frames with varying motion.
class PMVISION_API RollingShutterCompensator final : public IShutterCompensator {
public:
    explicit RollingShutterCompensator(const RollingShutterParams& params = {}) noexcept;
    ~RollingShutterCompensator() override;

    [[nodiscard]] Status buildGrid(const GeometryObservation& observation, const MotionEstimate& motion,
                                   const ShutterModel& shutter, SamplingGrid& out) noexcept override;
    [[nodiscard]] Result<LineDelayObservation> estimateLineDelay(const GeometryObservation& observation,
                                                                 const MotionEstimate& motion,
                                                                 const ShutterModel& shutter) noexcept override;

private:
    RollingShutterParams params_;
    GlobalShutterCompensator global_;
};

} // namespace pmvision
