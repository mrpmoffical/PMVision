// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "synthetic.hpp"

#include <algorithm>
#include <cmath>

#include "pmvision/decoding/qr_spec.hpp"

namespace pmvision::test {

namespace {

std::uint64_t splitmix(std::uint64_t& s) {
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27U)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31U);
}

void drawFinder(ModuleMatrix& m, std::vector<bool>& reserved, std::int32_t ox, std::int32_t oy) {
    const std::int32_t d = m.dimension();
    for (std::int32_t y = -1; y <= 7; ++y) {
        for (std::int32_t x = -1; x <= 7; ++x) {
            const std::int32_t px = ox + x;
            const std::int32_t py = oy + y;
            if (px < 0 || py < 0 || px >= d || py >= d) {
                continue;
            }
            const bool ring = x == 0 || x == 6 || y == 0 || y == 6;
            const bool core = x >= 2 && x <= 4 && y >= 2 && y <= 4;
            const bool inside = x >= 0 && x <= 6 && y >= 0 && y <= 6;
            m.set(px, py, inside && (ring || core));
            reserved[static_cast<std::size_t>(py * d + px)] = true;
        }
    }
}

} // namespace

GrayImage::GrayImage(std::int32_t w, std::int32_t h, std::uint8_t fill)
    : width(w), height(h), pixels(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), fill) {}

ModuleMatrix makeSymbol(std::int32_t version, std::uint64_t seed) {
    ModuleMatrix m;
    const std::int32_t d = dimensionForVersion(version);
    m.reset(d);
    std::vector<bool> reserved(static_cast<std::size_t>(d * d), false);
    drawFinder(m, reserved, 0, 0);
    drawFinder(m, reserved, d - 7, 0);
    drawFinder(m, reserved, 0, d - 7);
    for (std::int32_t i = 8; i < d - 8; ++i) {
        m.set(i, 6, i % 2 == 0);
        m.set(6, i, i % 2 == 0);
        reserved[static_cast<std::size_t>(6 * d + i)] = true;
        reserved[static_cast<std::size_t>(i * d + 6)] = true;
    }
    const spec::AlignmentCoordinates coords = spec::alignmentCoordinates(version);
    for (const std::int32_t cy : coords) {
        for (const std::int32_t cx : coords) {
            if (!spec::isAlignmentCenter(version, cx, cy)) {
                continue;
            }
            for (std::int32_t y = -2; y <= 2; ++y) {
                for (std::int32_t x = -2; x <= 2; ++x) {
                    const bool dark = std::max(std::abs(x), std::abs(y)) != 1;
                    m.set(cx + x, cy + y, dark);
                    reserved[static_cast<std::size_t>((cy + y) * d + cx + x)] = true;
                }
            }
        }
    }
    m.set(8, 4 * version + 9, true);
    reserved[static_cast<std::size_t>((4 * version + 9) * d + 8)] = true;
    std::uint64_t s = seed;
    for (std::int32_t y = 0; y < d; ++y) {
        for (std::int32_t x = 0; x < d; ++x) {
            if (!reserved[static_cast<std::size_t>(y * d + x)]) {
                m.set(x, y, (splitmix(s) & 1U) != 0);
            }
        }
    }
    return m;
}

Homography placement(std::int32_t dimension, Point2f center, float modulePx, float rotationRad, float keystone) {
    const float half = 0.5F * static_cast<float>(dimension) * modulePx;
    const float c = std::cos(rotationRad);
    const float s = std::sin(rotationRad);
    auto rot = [&](float x, float y) { return Point2f{center.x + x * c - y * s, center.y + x * s + y * c}; };
    const float k = 1.0F - keystone;
    Quad q;
    q.corners[0] = rot(-half, -half);
    q.corners[1] = rot(half, -half * k);
    q.corners[2] = rot(half, half * k);
    q.corners[3] = rot(-half, half);
    const auto h = Homography::fromSquareToQuad(static_cast<float>(dimension), q);
    return *h;
}

void renderSymbol(GrayImage& image, const ModuleMatrix& modules, const Homography& h, std::uint8_t dark,
                  std::uint8_t light, std::int32_t ss) {
    const std::int32_t d = modules.dimension();
    const auto inv = h.inverse();
    const Homography hi = *inv;
    // Bounding box of the symbol plus a 4-module quiet zone.
    float minX = 1e30F;
    float minY = 1e30F;
    float maxX = -1e30F;
    float maxY = -1e30F;
    const float q = 4.0F;
    const float corners[4][2] = {{-q, -q}, {static_cast<float>(d) + q, -q}, {-q, static_cast<float>(d) + q},
                                 {static_cast<float>(d) + q, static_cast<float>(d) + q}};
    for (const auto& cc : corners) {
        const Point2f p = h.map({cc[0], cc[1]});
        minX = std::min(minX, p.x);
        minY = std::min(minY, p.y);
        maxX = std::max(maxX, p.x);
        maxY = std::max(maxY, p.y);
    }
    const std::int32_t x0 = std::max(0, static_cast<std::int32_t>(std::floor(minX)));
    const std::int32_t y0 = std::max(0, static_cast<std::int32_t>(std::floor(minY)));
    const std::int32_t x1 = std::min(image.width - 1, static_cast<std::int32_t>(std::ceil(maxX)));
    const std::int32_t y1 = std::min(image.height - 1, static_cast<std::int32_t>(std::ceil(maxY)));
    const float inv2 = 1.0F / static_cast<float>(ss * ss);
    for (std::int32_t y = y0; y <= y1; ++y) {
        for (std::int32_t x = x0; x <= x1; ++x) {
            float acc = 0.0F;
            for (std::int32_t sy = 0; sy < ss; ++sy) {
                for (std::int32_t sx = 0; sx < ss; ++sx) {
                    const float px = static_cast<float>(x) - 0.5F + (static_cast<float>(sx) + 0.5F) / static_cast<float>(ss);
                    const float py = static_cast<float>(y) - 0.5F + (static_cast<float>(sy) + 0.5F) / static_cast<float>(ss);
                    const Point2f m = hi.map({px, py});
                    const auto mx = static_cast<std::int32_t>(std::floor(m.x));
                    const auto my = static_cast<std::int32_t>(std::floor(m.y));
                    const bool isDark = mx >= 0 && my >= 0 && mx < d && my < d && modules.get(mx, my);
                    acc += isDark ? static_cast<float>(dark) : static_cast<float>(light);
                }
            }
            image.pixels[static_cast<std::size_t>(y * image.width + x)] =
                static_cast<std::uint8_t>(std::lround(acc * inv2));
        }
    }
}

void renderSymbolMapped(GrayImage& image, const ModuleMatrix& modules,
                        const std::function<Point2f(Point2f)>& imageToModule, Rect region, std::uint8_t dark,
                        std::uint8_t light, std::int32_t ss) {
    const std::int32_t d = modules.dimension();
    const Rect r = region.intersect(Rect{0, 0, image.width, image.height});
    const float inv2 = 1.0F / static_cast<float>(ss * ss);
    for (std::int32_t y = r.y; y < r.bottom(); ++y) {
        for (std::int32_t x = r.x; x < r.right(); ++x) {
            float acc = 0.0F;
            for (std::int32_t sy = 0; sy < ss; ++sy) {
                for (std::int32_t sx = 0; sx < ss; ++sx) {
                    const float px = static_cast<float>(x) - 0.5F + (static_cast<float>(sx) + 0.5F) / static_cast<float>(ss);
                    const float py = static_cast<float>(y) - 0.5F + (static_cast<float>(sy) + 0.5F) / static_cast<float>(ss);
                    const Point2f m = imageToModule({px, py});
                    const auto mx = static_cast<std::int32_t>(std::floor(m.x));
                    const auto my = static_cast<std::int32_t>(std::floor(m.y));
                    const bool isDark = mx >= 0 && my >= 0 && mx < d && my < d && modules.get(mx, my);
                    acc += isDark ? static_cast<float>(dark) : static_cast<float>(light);
                }
            }
            image.pixels[static_cast<std::size_t>(y * image.width + x)] =
                static_cast<std::uint8_t>(std::lround(acc * inv2));
        }
    }
}

GrayImage motionBlur(const GrayImage& src, float length, float angleRad) {
    GrayImage out(src.width, src.height, 0);
    const std::int32_t n = std::max(2, static_cast<std::int32_t>(std::ceil(length * 4.0F)));
    const float dx = std::cos(angleRad);
    const float dy = std::sin(angleRad);
    auto at = [&](float fx, float fy) {
        fx = std::clamp(fx, 0.0F, static_cast<float>(src.width - 1));
        fy = std::clamp(fy, 0.0F, static_cast<float>(src.height - 1));
        const auto x0 = static_cast<std::int32_t>(fx);
        const auto y0 = static_cast<std::int32_t>(fy);
        const std::int32_t x1 = std::min(x0 + 1, src.width - 1);
        const std::int32_t y1 = std::min(y0 + 1, src.height - 1);
        const float ax = fx - static_cast<float>(x0);
        const float ay = fy - static_cast<float>(y0);
        auto p = [&](std::int32_t x, std::int32_t y) {
            return static_cast<float>(src.pixels[static_cast<std::size_t>(y * src.width + x)]);
        };
        return (p(x0, y0) * (1 - ax) + p(x1, y0) * ax) * (1 - ay) + (p(x0, y1) * (1 - ax) + p(x1, y1) * ax) * ay;
    };
    for (std::int32_t y = 0; y < src.height; ++y) {
        for (std::int32_t x = 0; x < src.width; ++x) {
            float acc = 0.0F;
            for (std::int32_t i = 0; i < n; ++i) {
                const float t = (static_cast<float>(i) + 0.5F) / static_cast<float>(n) - 0.5F;
                acc += at(static_cast<float>(x) + t * length * dx, static_cast<float>(y) + t * length * dy);
            }
            out.pixels[static_cast<std::size_t>(y * src.width + x)] =
                static_cast<std::uint8_t>(std::lround(acc / static_cast<float>(n)));
        }
    }
    return out;
}

void addNoise(GrayImage& image, float sigma, std::uint64_t seed) {
    std::uint64_t s = seed;
    for (std::uint8_t& p : image.pixels) {
        float u = 0.0F;
        for (int i = 0; i < 4; ++i) {
            u += static_cast<float>(splitmix(s) >> 40U) / static_cast<float>(1ULL << 24U);
        }
        // Sum of 4 U(0,1): mean 2, variance 1/3.
        const float n = (u - 2.0F) * std::sqrt(3.0F) * sigma;
        p = static_cast<std::uint8_t>(std::clamp(std::lround(static_cast<float>(p) + n), 0L, 255L));
    }
}

void applyIllumination(GrayImage& image, float left, float right) {
    for (std::int32_t y = 0; y < image.height; ++y) {
        for (std::int32_t x = 0; x < image.width; ++x) {
            const float t = static_cast<float>(x) / static_cast<float>(std::max(1, image.width - 1));
            const float g = left + (right - left) * t;
            std::uint8_t& p = image.pixels[static_cast<std::size_t>(y * image.width + x)];
            p = static_cast<std::uint8_t>(std::clamp(std::lround(static_cast<float>(p) * g), 0L, 255L));
        }
    }
}

Point2f finderCenter(const Homography& h, std::int32_t dimension, std::int32_t which) {
    const float far = static_cast<float>(dimension) - 3.5F;
    switch (which) {
        case 0: return h.map({3.5F, 3.5F});
        case 1: return h.map({far, 3.5F});
        default: return h.map({3.5F, far});
    }
}

double moduleAccuracy(BinaryView binary, const ModuleMatrix& modules, const Homography& h, Point2i offset) {
    const std::int32_t d = modules.dimension();
    std::int32_t ok = 0;
    std::int32_t total = 0;
    for (std::int32_t y = 0; y < d; ++y) {
        for (std::int32_t x = 0; x < d; ++x) {
            const Point2f p = h.map({static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F});
            const auto px = static_cast<std::int32_t>(std::lround(p.x)) - offset.x;
            const auto py = static_cast<std::int32_t>(std::lround(p.y)) - offset.y;
            if (px < 0 || py < 0 || px >= binary.width() || py >= binary.height()) {
                continue;
            }
            ++total;
            if ((binary.at(px, py) != 0) == modules.get(x, y)) {
                ++ok;
            }
        }
    }
    return total == 0 ? 0.0 : static_cast<double>(ok) / static_cast<double>(total);
}

} // namespace pmvision::test
