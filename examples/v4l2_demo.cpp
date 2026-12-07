// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Live QR reading from a V4L2 camera (Linux: USB/UVC, Jetson CSI capture
// nodes, capture cards). Console only, so it runs headless on an embedded
// board over SSH.
//
//   pmvision_v4l2_demo [--device /dev/videoN|N] [--size WxH] [--fps N]
//                      [--exposure-us N] [--format FOURCC] [--shift N]
//                      [--shutter global|rolling|auto] [--line-delay-ns X]
//                      [--detect-threads N] [--cores C,D,E[,W]] [--seconds N]
//
// Prints every decoded code (track id, text, end-to-end latency) and once a
// second the frame rate, drops and per-stage times. Runs until Ctrl+C or for
// --seconds N. Each start-up step is printed with the cause of a failure.

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "pmvision/pmvision.hpp"

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<bool> gStop{false};
static_assert(std::atomic<bool>::is_always_lock_free, "signal handler needs a lock-free flag");

extern "C" void onSignal(int /*sig*/) { gStop.store(true, std::memory_order_relaxed); }

struct Options {
    std::string device;
    pmvision::Size2i size{1280, 720};
    std::uint32_t fps = 60;
    std::int64_t exposureUs = 0;
    std::string format;
    std::int32_t shift = -1;
    pmvision::ShutterMode shutter = pmvision::ShutterMode::AutoDetect;
    double lineDelayNs = 0.0;
    std::uint32_t detectThreads = 0;
    std::vector<std::int32_t> cores;
    double seconds = 0.0;
};

void usage() {
    std::fprintf(stderr,
                 "usage: pmvision_v4l2_demo [--device /dev/videoN|N] [--size WxH] [--fps N]\n"
                 "          [--exposure-us N] [--format FOURCC] [--shift N]\n"
                 "          [--shutter global|rolling|auto] [--line-delay-ns X]\n"
                 "          [--detect-threads N] [--cores C,D,E[,W]] [--seconds N]\n");
}

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        const bool hasValue = i + 1 < argc;
        auto value = [&]() { return std::string_view{argv[++i]}; };
        if (arg == "--device" && hasValue) {
            o.device = value();
        } else if (arg == "--size" && hasValue) {
            const std::string v(value());
            if (std::sscanf(v.c_str(), "%dx%d", &o.size.width, &o.size.height) != 2) { // NOLINT
                return false;
            }
        } else if (arg == "--fps" && hasValue) {
            o.fps = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--exposure-us" && hasValue) {
            o.exposureUs = std::strtoll(argv[++i], nullptr, 10);
        } else if (arg == "--format" && hasValue) {
            o.format = value();
        } else if (arg == "--shift" && hasValue) {
            o.shift = static_cast<std::int32_t>(std::strtol(argv[++i], nullptr, 10));
        } else if (arg == "--shutter" && hasValue) {
            const std::string_view v = value();
            o.shutter = v == "global"    ? pmvision::ShutterMode::GlobalShutter
                        : v == "rolling" ? pmvision::ShutterMode::RollingShutter
                                         : pmvision::ShutterMode::AutoDetect;
        } else if (arg == "--line-delay-ns" && hasValue) {
            o.lineDelayNs = std::strtod(argv[++i], nullptr);
        } else if (arg == "--detect-threads" && hasValue) {
            o.detectThreads = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (arg == "--cores" && hasValue) {
            const std::string v(value());
            const char* p = v.c_str();
            while (*p != '\0') {
                char* end = nullptr;
                o.cores.push_back(static_cast<std::int32_t>(std::strtol(p, &end, 10)));
                p = (*end == ',') ? end + 1 : end;
                if (end == p && *p != '\0') {
                    return false;
                }
            }
        } else if (arg == "--seconds" && hasValue) {
            o.seconds = std::strtod(argv[++i], nullptr);
        } else {
            return false;
        }
    }
    return true;
}

void printFailure(const char* what, pmvision::Status s, std::string_view cause) {
    std::fprintf(stderr, "  FAILED: %s: %.*s\n", what, static_cast<int>(s.message().size()), s.message().data());
    if (!cause.empty()) {
        std::fprintf(stderr, "  cause : %.*s\n", static_cast<int>(cause.size()), cause.data());
    }
}

/// Prints decodes (decode thread) and accumulates per-second statistics.
class ConsoleObserver final : public pmvision::IResultObserver {
public:
    void onDetection(const pmvision::QrDetection& d) noexcept override {
        const std::string_view text = d.decoded.text();
        const std::lock_guard<std::mutex> lock(mutex_);
        const double latencyMs = static_cast<double>(d.decodeTimestampNs - d.captureTimestampNs) / 1e6;
        std::printf("[track %u] frame %llu  %.1f ms  \"%.*s\"\n", d.trackId,
                    static_cast<unsigned long long>(d.frameIndex), latencyMs, static_cast<int>(text.size()),
                    text.data());
        std::fflush(stdout);
    }
    void onFrameProcessed(const pmvision::FrameStats& s) noexcept override {
        const std::lock_guard<std::mutex> lock(mutex_);
        ++frames_;
        sumDetect_ += static_cast<double>(s.preprocessNs + s.detectNs);
        sumDecode_ += static_cast<double>(s.decodeNs);
        sumEndToEnd_ += static_cast<double>(s.endToEndNs);
    }
    void onError(pmvision::ErrorCode code, std::uint64_t frameIndex) noexcept override {
        const std::string_view m = pmvision::toString(code);
        std::fprintf(stderr, "error on frame %llu: %.*s\n", static_cast<unsigned long long>(frameIndex),
                     static_cast<int>(m.size()), m.data());
    }

    /// Returns and resets the averages of the last interval.
    void takeAverages(std::uint64_t& frames, double& detectMs, double& decodeMs, double& endToEndMs) {
        const std::lock_guard<std::mutex> lock(mutex_);
        frames = frames_;
        const double n = frames_ > 0 ? static_cast<double>(frames_) : 1.0;
        detectMs = sumDetect_ / n / 1e6;
        decodeMs = sumDecode_ / n / 1e6;
        endToEndMs = sumEndToEnd_ / n / 1e6;
        frames_ = 0;
        sumDetect_ = sumDecode_ = sumEndToEnd_ = 0.0;
    }

private:
    std::mutex mutex_;
    std::uint64_t frames_ = 0;
    double sumDetect_ = 0.0;
    double sumDecode_ = 0.0;
    double sumEndToEnd_ = 0.0;
};

} // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parse(argc, argv, opt)) {
        usage();
        return 2;
    }
    (void)std::signal(SIGINT, onSignal);
    (void)std::signal(SIGTERM, onSignal);

    std::printf("[1/4] opening camera %s ...\n", opt.device.empty() ? "/dev/video0" : opt.device.c_str());
    pmvision::V4l2Options v4l2;
    v4l2.sampleShift = opt.shift;
    if (!opt.format.empty()) {
        v4l2.preferredFourcc = pmvision::fourcc(opt.format);
    }
    pmvision::V4l2FrameSource camera(nullptr, v4l2);
    pmvision::CameraConfig cam;
    cam.kind = pmvision::SourceKind::Usb;
    cam.setDeviceId(opt.device);
    cam.resolution = opt.size;
    cam.frameRate = {opt.fps, 1};
    cam.bufferCount = 6;
    cam.exposureNs = opt.exposureUs * 1000;
    cam.shutter.mode = opt.shutter;
    cam.shutter.lineDelayNs = opt.lineDelayNs;
    if (const pmvision::Status s = camera.open(cam); !s) {
        printFailure("camera open", s, camera.lastError());
        return 1;
    }
    const std::uint32_t fc = camera.nativeFourcc();
    const std::array<char, 5> fourccText{static_cast<char>(fc & 0xFFU), static_cast<char>((fc >> 8U) & 0xFFU),
                                         static_cast<char>((fc >> 16U) & 0xFFU), static_cast<char>(fc >> 24U), '\0'};
    std::printf("      %.*s: %dx%d @ %.2f fps, format %s (%s), %u buffers, exposure %s\n",
                static_cast<int>(camera.cardName().size()), camera.cardName().data(),
                camera.config().resolution.width, camera.config().resolution.height,
                camera.config().frameRate.value(), fourccText.data(),
                camera.capabilities().zeroCopy ? "zero-copy" : "converted to gray", camera.config().bufferCount,
                camera.appliedExposureNs() > 0
                    ? (std::to_string(camera.appliedExposureNs() / 1000) + " us (manual)").c_str()
                    : "automatic");

    std::printf("[2/4] creating pipeline ...\n");
    pmvision::PipelineConfig cfg;
    cfg.threading = pmvision::ThreadingModel::ThreeStage;
    cfg.shutter = cam.shutter;
    cfg.detectThreads = opt.detectThreads;
    if (opt.cores.size() >= 3) {
        cfg.affinity.capture = opt.cores[0];
        cfg.affinity.detect = opt.cores[1];
        cfg.affinity.decode = opt.cores[2];
        if (opt.cores.size() >= 4) {
            cfg.affinity.detectWorkersFirstCore = opt.cores[3];
        }
    }
    std::unique_ptr<pmvision::IQrPipeline> pipeline;
    if (const pmvision::Status s = pmvision::createPipeline(cfg, pipeline); !s) {
        printFailure("createPipeline", s, {});
        return 1;
    }
    std::printf("      detect worker threads: %u (0 on the command line = automatic)\n",
                pmvision::resolveDetectThreads(cfg.detectThreads));
    ConsoleObserver observer;
    (void)pipeline->addObserver(observer);

    std::printf("[3/4] starting capture ...\n");
    if (const pmvision::Status s = pipeline->start(camera); !s) {
        printFailure("pipeline start", s, camera.lastError());
        return 1;
    }
    std::printf("[4/4] running (Ctrl+C to stop)\n");

    const auto begin = Clock::now();
    auto lastReport = begin;
    std::uint64_t lastCaptured = 0;
    while (!gStop.load(std::memory_order_relaxed)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const auto now = Clock::now();
        if (opt.seconds > 0.0 && std::chrono::duration<double>(now - begin).count() >= opt.seconds) {
            break;
        }
        if (now - lastReport >= std::chrono::seconds(1)) {
            const double dt = std::chrono::duration<double>(now - lastReport).count();
            std::uint64_t frames = 0;
            double detectMs = 0.0;
            double decodeMs = 0.0;
            double endToEndMs = 0.0;
            observer.takeAverages(frames, detectMs, decodeMs, endToEndMs);
            const std::uint64_t captured = camera.framesCaptured();
            const pmvision::PipelineStats st = pipeline->stats();
            std::printf("camera %.1f fps | processed %.1f fps | detect %.2f ms, decode %.2f ms, end-to-end %.2f ms | "
                        "dropped: driver %llu, capture %llu, decode %llu | decoded %llu\n",
                        static_cast<double>(captured - lastCaptured) / dt, static_cast<double>(frames) / dt, detectMs,
                        decodeMs, endToEndMs, static_cast<unsigned long long>(camera.framesDropped()),
                        static_cast<unsigned long long>(st.framesDroppedCapture),
                        static_cast<unsigned long long>(st.framesDroppedDecode),
                        static_cast<unsigned long long>(st.codesDecoded));
            std::fflush(stdout);
            lastCaptured = captured;
            lastReport = now;
            if (camera.lastStreamErrno() != 0) {
                std::fprintf(stderr, "stream error: %s\n", std::strerror(camera.lastStreamErrno()));
            }
        }
    }
    pipeline->stop();
    camera.close();
    const pmvision::PipelineStats st = pipeline->stats();
    std::printf("stopped: %llu frames acquired, %llu processed, %llu codes decoded\n",
                static_cast<unsigned long long>(st.framesAcquired),
                static_cast<unsigned long long>(st.framesProcessed),
                static_cast<unsigned long long>(st.codesDecoded));
    return 0;
}
