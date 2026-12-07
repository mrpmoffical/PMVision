// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Decodes every QR code in binary PGM (P5, 8-bit) images.
//
//   pmvision_scan_image [--shutter global|rolling] [--line-delay-ns X] image.pgm [...]
//
// Runs the reference pipeline in Synchronous mode (processFrame), which is
// the integration path for applications that already own a frame loop.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "pmvision/pmvision.hpp"

namespace {

struct GrayImage {
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::vector<std::uint8_t> pixels;
};

bool readToken(std::istream& in, std::string& token) {
    token.clear();
    char c = 0;
    while (in.get(c)) {
        if (c == '#') {
            std::string comment;
            std::getline(in, comment);
            continue;
        }
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            if (!token.empty()) {
                return true;
            }
            continue;
        }
        token.push_back(c);
    }
    return !token.empty();
}

bool loadPgm(const char* path, GrayImage& img) {
    std::ifstream in(path, std::ios::binary);
    std::string magic;
    std::string w;
    std::string h;
    std::string maxv;
    if (!in || !readToken(in, magic) || magic != "P5" || !readToken(in, w) || !readToken(in, h) ||
        !readToken(in, maxv) || std::atoi(maxv.c_str()) != 255) {
        return false;
    }
    img.width = std::atoi(w.c_str());
    img.height = std::atoi(h.c_str());
    if (img.width <= 0 || img.height <= 0 || img.width > 16384 || img.height > 16384) {
        return false;
    }
    img.pixels.resize(static_cast<std::size_t>(img.width) * static_cast<std::size_t>(img.height));
    in.read(reinterpret_cast<char*>(img.pixels.data()), static_cast<std::streamsize>(img.pixels.size()));
    return static_cast<std::size_t>(in.gcount()) == img.pixels.size();
}

class PrintObserver final : public pmvision::IResultObserver {
public:
    void onDetection(const pmvision::QrDetection& d) noexcept override {
        ++found;
        pmvision::Point2f c{};
        for (const pmvision::Point2f& p : d.corners.corners) {
            c.x += 0.25F * p.x;
            c.y += 0.25F * p.y;
        }
        std::printf("  v%d-%.*s at (%.1f, %.1f): ", d.decoded.version,
                    static_cast<int>(pmvision::toString(d.decoded.ecLevel).size()),
                    pmvision::toString(d.decoded.ecLevel).data(), static_cast<double>(c.x),
                    static_cast<double>(c.y));
        std::fwrite(d.decoded.payload.data(), 1, d.decoded.payloadLength, stdout);
        std::printf("\n");
    }
    void onFrameProcessed(const pmvision::FrameStats& s) noexcept override {
        std::printf("  %u code(s), %.2f ms\n", static_cast<unsigned>(s.decoded),
                    static_cast<double>(s.endToEndNs) * 1.0e-6);
    }
    void onError(pmvision::ErrorCode code, std::uint64_t) noexcept override {
        const std::string_view m = pmvision::toString(code);
        std::printf("  error: %.*s\n", static_cast<int>(m.size()), m.data());
    }
    int found = 0;
};

} // namespace

int main(int argc, char** argv) {
    pmvision::PipelineConfig config;
    config.threading = pmvision::ThreadingModel::Synchronous;
    config.enableTracking = false; // Independent still images.
    config.deduplicateResults = false;
    config.shutter.mode = pmvision::ShutterMode::GlobalShutter;

    std::vector<const char*> files;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--shutter" && i + 1 < argc) {
            const std::string v = argv[++i];
            config.shutter.mode = v == "rolling" ? pmvision::ShutterMode::RollingShutter
                                                 : pmvision::ShutterMode::GlobalShutter;
        } else if (arg == "--line-delay-ns" && i + 1 < argc) {
            config.shutter.lineDelayNs = std::atof(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            files.clear();
            break;
        } else {
            files.push_back(argv[i]);
        }
    }
    if (files.empty()) {
        std::fprintf(stderr, "usage: %s [--shutter global|rolling] [--line-delay-ns X] image.pgm [...]\n", argv[0]);
        return 2;
    }

    std::unique_ptr<pmvision::IQrPipeline> pipeline;
    if (const pmvision::Status s = pmvision::createPipeline(config, pipeline); !s) {
        std::fprintf(stderr, "createPipeline: %.*s\n", static_cast<int>(s.message().size()), s.message().data());
        return 1;
    }
    PrintObserver observer;
    if (!pipeline->addObserver(observer)) {
        return 1;
    }

    int failures = 0;
    std::uint64_t index = 0;
    for (const char* path : files) {
        GrayImage img;
        if (!loadPgm(path, img)) {
            std::fprintf(stderr, "%s: not an 8-bit binary PGM\n", path);
            ++failures;
            continue;
        }
        std::printf("%s (%dx%d)\n", path, img.width, img.height);
        pmvision::FrameMetadata meta;
        meta.frameIndex = index++;
        const auto frame = pmvision::FrameView::fromContiguous(img.pixels, pmvision::PixelFormat::Gray8, img.width,
                                                               img.height, 0, meta);
        if (!frame) {
            ++failures;
            continue;
        }
        const int before = observer.found;
        const pmvision::Status s = pipeline->processFrame(*frame);
        if (!s) {
            std::printf("  processFrame: %.*s\n", static_cast<int>(s.message().size()), s.message().data());
        }
        if (observer.found == before) {
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}
