// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/camera/raw_convert.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>

namespace pmvision {

namespace {

[[nodiscard]] bool validPlane(const RawPlane& p, std::int32_t bytesPerPixel, MutableGrayView dst) noexcept {
    return p.data != nullptr && p.width > 0 && p.height > 0 &&
           static_cast<std::int64_t>(p.strideBytes) >= static_cast<std::int64_t>(p.width) * bytesPerPixel &&
           dst.width() == p.width && dst.height() == p.height && !dst.empty();
}

[[nodiscard]] inline std::uint8_t toGray(std::int32_t v, std::int32_t shift) noexcept {
    return static_cast<std::uint8_t>(std::clamp(v >> shift, 0, 255));
}

template <std::int32_t Bytes>
[[nodiscard]] inline std::int32_t load(const std::uint8_t* row, std::int32_t x) noexcept {
    if constexpr (Bytes == 1) {
        return row[x];
    } else {
        const std::uint8_t* p = row + 2 * x;
        return static_cast<std::int32_t>(p[0]) | (static_cast<std::int32_t>(p[1]) << 8);
    }
}

/// 4 x green estimate at a red/blue site, given the samples around it:
/// c = site, gl/gr/gu/gd = green neighbours, cl2/cr2/cu2/cd2 = same colour
/// two pixels away.
[[nodiscard]] inline std::int32_t greenAtColour(std::int32_t c, std::int32_t gl, std::int32_t gr, std::int32_t gu,
                                                std::int32_t gd, std::int32_t cl2, std::int32_t cr2,
                                                std::int32_t cu2, std::int32_t cd2) noexcept {
    const std::int32_t lapH = 2 * c - cl2 - cr2;
    const std::int32_t lapV = 2 * c - cu2 - cd2;
    const std::int32_t gradH = std::abs(gl - gr) + std::abs(lapH);
    const std::int32_t gradV = std::abs(gu - gd) + std::abs(lapV);
    const std::int32_t h4 = 2 * (gl + gr) + lapH;
    const std::int32_t v4 = 2 * (gu + gd) + lapV;
    if (gradH < gradV) {
        return h4;
    }
    if (gradV < gradH) {
        return v4;
    }
    return (h4 + v4) / 2;
}

template <std::int32_t Bytes>
void bayerRows(const RawPlane& src, std::int32_t greenParity, std::int32_t shift, MutableGrayView dst) noexcept {
    const std::int32_t w = src.width;
    const std::int32_t h = src.height;
    auto rowPtr = [&](std::int32_t y) noexcept {
        return src.data + static_cast<std::ptrdiff_t>(std::clamp(y, 0, h - 1)) * src.strideBytes;
    };
    for (std::int32_t y = 0; y < h; ++y) {
        const std::array<const std::uint8_t*, 5> r{rowPtr(y - 2), rowPtr(y - 1), rowPtr(y), rowPtr(y + 1),
                                                   rowPtr(y + 2)};
        std::uint8_t* const out = dst.row(y).data();
        auto at = [&](std::size_t dy, std::int32_t x) noexcept {
            return load<Bytes>(r[dy], std::clamp(x, 0, w - 1));
        };
        auto colourSite = [&](std::int32_t x, bool interior) noexcept {
            if (interior) {
                return greenAtColour(load<Bytes>(r[2], x), load<Bytes>(r[2], x - 1), load<Bytes>(r[2], x + 1),
                                     load<Bytes>(r[1], x), load<Bytes>(r[3], x), load<Bytes>(r[2], x - 2),
                                     load<Bytes>(r[2], x + 2), load<Bytes>(r[0], x), load<Bytes>(r[4], x));
            }
            return greenAtColour(at(2, x), at(2, x - 1), at(2, x + 1), at(1, x), at(3, x), at(2, x - 2), at(2, x + 2),
                                 at(0, x), at(4, x));
        };
        // Green sites have (x + y) % 2 == greenParity.
        const std::int32_t firstGreen = (greenParity - y % 2 + 2) % 2;
        for (std::int32_t x = 0; x < w; ++x) {
            if (x % 2 == firstGreen) {
                out[x] = toGray(load<Bytes>(r[2], x), shift);
            } else {
                const bool interior = x >= 2 && x < w - 2;
                const std::int32_t g4 = colourSite(x, interior);
                out[x] = toGray((g4 + 2) >> 2, shift);
            }
        }
    }
}

} // namespace

Status packedLumaToGray(const RawPlane& src, std::int32_t lumaOffset, MutableGrayView dst) noexcept {
    if (!validPlane(src, 2, dst) || (lumaOffset != 0 && lumaOffset != 1)) {
        return ErrorCode::InvalidArgument;
    }
    for (std::int32_t y = 0; y < src.height; ++y) {
        const std::uint8_t* const s = src.data + static_cast<std::ptrdiff_t>(y) * src.strideBytes + lumaOffset;
        std::uint8_t* const d = dst.row(y).data();
        for (std::int32_t x = 0; x < src.width; ++x) {
            d[x] = s[2 * x];
        }
    }
    return Status::ok();
}

Status unpack16ToGray(const RawPlane& src, std::int32_t shift, MutableGrayView dst) noexcept {
    if (!validPlane(src, 2, dst) || shift < 0 || shift > 8) {
        return ErrorCode::InvalidArgument;
    }
    for (std::int32_t y = 0; y < src.height; ++y) {
        const std::uint8_t* const s = src.data + static_cast<std::ptrdiff_t>(y) * src.strideBytes;
        std::uint8_t* const d = dst.row(y).data();
        for (std::int32_t x = 0; x < src.width; ++x) {
            const std::int32_t v = static_cast<std::int32_t>(s[2 * x]) | (static_cast<std::int32_t>(s[2 * x + 1]) << 8);
            d[x] = toGray(v, shift);
        }
    }
    return Status::ok();
}

Status bayerToGray(const RawPlane& src, BayerPattern pattern, std::int32_t bytesPerSample, std::int32_t shift,
                   MutableGrayView dst) noexcept {
    if ((bytesPerSample != 1 && bytesPerSample != 2) || !validPlane(src, bytesPerSample, dst) || shift < 0 ||
        shift > 8 || (bytesPerSample == 1 && shift != 0)) {
        return ErrorCode::InvalidArgument;
    }
    // RGGB / BGGR: green where x + y is odd; GRBG / GBRG: where it is even.
    const std::int32_t greenParity = (pattern == BayerPattern::RGGB || pattern == BayerPattern::BGGR) ? 1 : 0;
    if (bytesPerSample == 1) {
        bayerRows<1>(src, greenParity, 0, dst);
    } else {
        bayerRows<2>(src, greenParity, shift, dst);
    }
    return Status::ok();
}

} // namespace pmvision
