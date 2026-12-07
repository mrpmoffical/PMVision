// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

// Live QR reading from a Media Foundation camera (Windows) with a preview
// window drawn with plain Win32 + GDI (system libraries only).
//
//   pmvision_camera_demo --list
//   pmvision_camera_demo [--device ID] [--size WxH] [--fps N] [--exposure-us N]
//                        [--shutter global|rolling|auto] [--line-delay-ns X]
//                        [--seconds N] [--cores C,D,E] [--no-window]
//
// ID is a device index, a friendly-name substring or a symbolic link (see
// --list). The preview shows the camera image, the predicted tracking ROIs
// (yellow), every symbol candidate (finder centres in cyan; outline green
// when decoded, red when not), the decoded text and live statistics. It runs
// until the window is closed, Esc is pressed or Ctrl+C is hit in the console
// (or for --seconds N when given). Each start-up step is printed so a camera
// that does not open can be diagnosed from the console output.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "pmvision/camera/media_foundation_source.hpp"
#include "pmvision/pmvision.hpp"

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<bool> gStop{false};
static_assert(std::atomic<bool>::is_always_lock_free, "signal handler needs a lock-free flag");

extern "C" void onSignal(int /*sig*/) { gStop.store(true, std::memory_order_relaxed); }

[[nodiscard]] std::wstring widen(std::string_view utf8) {
    if (utf8.empty()) {
        return {};
    }
    const int n = MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), nullptr, 0);
    std::wstring w(static_cast<std::size_t>(std::max(n, 0)), L'\0');
    if (n > 0) {
        MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), w.data(), n);
    }
    return w;
}

void printStatus(const char* what, pmvision::Status s, std::string_view detail = {}) {
    std::fprintf(stderr, "  FAILED: %s: %.*s\n", what, static_cast<int>(s.message().size()), s.message().data());
    if (!detail.empty()) {
        std::fprintf(stderr, "  cause : %.*s\n", static_cast<int>(detail.size()), detail.data());
    }
}

// ---------------------------------------------------------------------------
// Latest camera image for the preview.

struct PreviewImage {
    std::mutex mutex;
    std::vector<std::uint8_t> pixels; ///< Gray8, tightly packed.
    std::int32_t width = 0;
    std::int32_t height = 0;
    std::uint64_t frameIndex = 0;
    bool valid = false;
};

/// Decorator (IFrameSource): forwards everything to the camera and keeps a
/// copy of the newest luma plane for the window. The copy is skipped when
/// the painter holds the lock, so the capture thread never waits on the GUI.
class PreviewTapSource final : public pmvision::IFrameSource {
public:
    PreviewTapSource(pmvision::IFrameSource& inner, PreviewImage& image) noexcept : inner_(inner), image_(image) {}

    pmvision::Status open(const pmvision::CameraConfig& config) override { return inner_.open(config); }
    pmvision::Status start() override { return inner_.start(); }
    void stop() noexcept override { inner_.stop(); }
    void close() noexcept override { inner_.close(); }
    pmvision::Status acquire(pmvision::FrameView& out, pmvision::DurationNs timeoutNs) noexcept override {
        const pmvision::Status s = inner_.acquire(out, timeoutNs);
        if (s) {
            framesSeen.fetch_add(1, std::memory_order_relaxed);
            copyLuma(out);
        }
        return s;
    }
    void release(std::uint64_t token) noexcept override { inner_.release(token); }
    const pmvision::CameraConfig& config() const noexcept override { return inner_.config(); }
    pmvision::FrameSourceCapabilities capabilities() const noexcept override { return inner_.capabilities(); }
    std::string_view name() const noexcept override { return inner_.name(); }

    std::atomic<std::uint64_t> framesSeen{0};

private:
    void copyLuma(const pmvision::FrameView& f) noexcept {
        const pmvision::GrayView y = f.luma();
        if (y.empty()) {
            return;
        }
        std::unique_lock<std::mutex> lock(image_.mutex, std::try_to_lock);
        if (!lock.owns_lock()) {
            return;
        }
        const auto w = static_cast<std::size_t>(y.width());
        const auto h = static_cast<std::size_t>(y.height());
        if (image_.pixels.size() != w * h) {
            return; // Sized once in main() for the negotiated format.
        }
        for (std::size_t r = 0; r < h; ++r) {
            std::memcpy(image_.pixels.data() + r * w, y.row(static_cast<std::int32_t>(r)).data(), w);
        }
        image_.frameIndex = f.metadata().frameIndex;
        image_.valid = true;
    }

    pmvision::IFrameSource& inner_;
    PreviewImage& image_;
};

// ---------------------------------------------------------------------------
// Pipeline output.

class DemoObserver final : public pmvision::IResultObserver {
public:
    struct Decoded {
        std::string text;
        Clock::time_point when;
    };

    void onDetection(const pmvision::QrDetection& d) noexcept override {
        const double latencyMs = static_cast<double>(d.decodeTimestampNs - d.captureTimestampNs) * 1.0e-6;
        std::printf("[frame %llu] track %u v%d %s blur %.1f px: ", static_cast<unsigned long long>(d.frameIndex),
                    static_cast<unsigned>(d.trackId), d.decoded.version, d.fromPredictedRoi ? "ROI " : "full",
                    static_cast<double>(d.blur.lengthPx));
        std::fwrite(d.decoded.payload.data(), 1, d.decoded.payloadLength, stdout);
        std::printf("  (%.2f ms)\n", latencyMs);
        std::fflush(stdout);
        const std::lock_guard<std::mutex> lock(mutex);
        Decoded entry{std::string(d.decoded.text()), Clock::now()};
        texts[d.trackId] = entry;
        history.push_front(std::move(entry));
        if (history.size() > 6) {
            history.pop_back();
        }
    }
    void onFrameAnnotated(const pmvision::FrameAnnotations& a) noexcept override {
        const std::lock_guard<std::mutex> lock(mutex);
        annotations = a;
        annotationsTime = Clock::now();
    }
    void onFrameProcessed(const pmvision::FrameStats& s) noexcept override {
        latencyNsSum.fetch_add(static_cast<std::uint64_t>(s.endToEndNs), std::memory_order_relaxed);
        latencyCount.fetch_add(1, std::memory_order_relaxed);
        if (s.usedPredictedRoi) {
            roiFrames.fetch_add(1, std::memory_order_relaxed);
        }
        // The shutter model belongs to the decode stage: sample it here.
        if (pipeline != nullptr) {
            const pmvision::ShutterModel& m = pipeline->shutterModel();
            rolling.store(m.isRolling(), std::memory_order_relaxed);
            lineDelayNs.store(m.lineDelayNs(), std::memory_order_relaxed);
        }
    }
    void onError(pmvision::ErrorCode code, std::uint64_t frameIndex) noexcept override {
        const std::string_view m = pmvision::toString(code);
        std::fprintf(stderr, "[frame %llu] error: %.*s\n", static_cast<unsigned long long>(frameIndex),
                     static_cast<int>(m.size()), m.data());
        if (code == pmvision::ErrorCode::DeviceError) {
            deviceError.store(true, std::memory_order_relaxed);
        }
    }

    std::mutex mutex; ///< Guards annotations, texts and history (demo only; not the library's hot path).
    pmvision::FrameAnnotations annotations{};
    Clock::time_point annotationsTime{};
    std::map<std::uint32_t, Decoded> texts;
    std::deque<Decoded> history;

    std::atomic<std::uint64_t> latencyNsSum{0};
    std::atomic<std::uint64_t> latencyCount{0};
    std::atomic<std::uint64_t> roiFrames{0};
    std::atomic<bool> rolling{false};
    std::atomic<double> lineDelayNs{0.0};
    std::atomic<bool> deviceError{false};
    const pmvision::IQrPipeline* pipeline = nullptr;
};

// ---------------------------------------------------------------------------
// Preview window (Win32 + GDI).

struct GrayBitmapInfo {
    BITMAPINFOHEADER header;
    RGBQUAD colors[256];
};

struct App {
    PreviewImage* image = nullptr;
    DemoObserver* observer = nullptr;
    std::wstring headline;  ///< Device, format, exposure.
    std::wstring statsLine; ///< Updated once per second by main().
    std::wstring warning;   ///< Shown in red when non-empty.
    std::vector<std::uint8_t> dib; ///< Rows padded to 4 bytes.
    GrayBitmapInfo bmi{};
    HFONT font = nullptr;
    HFONT bigFont = nullptr;
};

void drawText(HDC dc, int x, int y, const std::wstring& text, COLORREF color) {
    SetBkMode(dc, OPAQUE);
    SetBkColor(dc, RGB(0, 0, 0));
    SetTextColor(dc, color);
    TextOutW(dc, x, y, text.c_str(), static_cast<int>(text.size()));
}

void paint(HWND hwnd, App& app) {
    PAINTSTRUCT ps;
    HDC wdc = BeginPaint(hwnd, &ps);
    RECT rc;
    GetClientRect(hwnd, &rc);
    const int cw = std::max<int>(1, static_cast<int>(rc.right - rc.left));
    const int ch = std::max<int>(1, static_cast<int>(rc.bottom - rc.top));

    // Double buffering: everything goes to a memory bitmap first.
    HDC dc = CreateCompatibleDC(wdc);
    HBITMAP bmp = CreateCompatibleBitmap(wdc, cw, ch);
    HGDIOBJ oldBmp = SelectObject(dc, bmp);
    FillRect(dc, &rc, static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH)));
    HGDIOBJ oldFont = SelectObject(dc, app.font);

    // Camera image, letterboxed.
    double scale = 1.0;
    int ox = 0;
    int oy = 0;
    bool haveImage = false;
    {
        const std::lock_guard<std::mutex> lock(app.image->mutex);
        if (app.image->valid) {
            const int w = app.image->width;
            const int h = app.image->height;
            const auto stride = static_cast<std::size_t>((w + 3) & ~3);
            if (app.dib.size() != stride * static_cast<std::size_t>(h)) {
                app.dib.assign(stride * static_cast<std::size_t>(h), 0);
            }
            for (int r = 0; r < h; ++r) {
                std::memcpy(app.dib.data() + static_cast<std::size_t>(r) * stride,
                            app.image->pixels.data() + static_cast<std::size_t>(r) * static_cast<std::size_t>(w),
                            static_cast<std::size_t>(w));
            }
            scale = std::min(static_cast<double>(cw) / w, static_cast<double>(ch) / h);
            const int dw = static_cast<int>(w * scale);
            const int dh = static_cast<int>(h * scale);
            ox = (cw - dw) / 2;
            oy = (ch - dh) / 2;
            app.bmi.header.biWidth = w;
            app.bmi.header.biHeight = -h; // Top-down rows.
            SetStretchBltMode(dc, HALFTONE);
            SetBrushOrgEx(dc, 0, 0, nullptr);
            StretchDIBits(dc, ox, oy, dw, dh, 0, 0, w, h, app.dib.data(),
                          reinterpret_cast<const BITMAPINFO*>(&app.bmi), DIB_RGB_COLORS, SRCCOPY);
            haveImage = true;
        }
    }
    const auto toScreen = [&](pmvision::Point2f p) {
        return POINT{ox + static_cast<LONG>(static_cast<double>(p.x) * scale),
                     oy + static_cast<LONG>(static_cast<double>(p.y) * scale)};
    };

    // Overlays from the newest processed frame (hidden when stale).
    if (haveImage) {
        const std::lock_guard<std::mutex> lock(app.observer->mutex);
        if (Clock::now() - app.observer->annotationsTime < std::chrono::milliseconds(300)) {
            const pmvision::FrameAnnotations& a = app.observer->annotations;
            HGDIOBJ oldBrush = SelectObject(dc, GetStockObject(NULL_BRUSH));
            HPEN roiPen = CreatePen(PS_DOT, 1, RGB(255, 220, 0));
            HGDIOBJ oldPen = SelectObject(dc, roiPen);
            for (const pmvision::Rect& r : a.predictedRois) {
                const POINT p0 = toScreen({static_cast<float>(r.x), static_cast<float>(r.y)});
                const POINT p1 = toScreen({static_cast<float>(r.right()), static_cast<float>(r.bottom())});
                Rectangle(dc, p0.x, p0.y, p1.x, p1.y);
            }
            HPEN okPen = CreatePen(PS_SOLID, 3, RGB(0, 230, 0));
            HPEN failPen = CreatePen(PS_SOLID, 2, RGB(255, 60, 60));
            HPEN finderPen = CreatePen(PS_SOLID, 2, RGB(0, 220, 255));
            for (const pmvision::SymbolAnnotation& s : a.symbols) {
                SelectObject(dc, s.decoded ? okPen : failPen);
                POINT poly[5];
                for (int i = 0; i < 4; ++i) {
                    poly[i] = toScreen(s.outline.corners[i]);
                }
                poly[4] = poly[0];
                Polyline(dc, poly, 5);
                SelectObject(dc, finderPen);
                for (const pmvision::Point2f& f : s.finders) {
                    const POINT c = toScreen(f);
                    Ellipse(dc, c.x - 6, c.y - 6, c.x + 7, c.y + 7);
                }
                const auto it = app.observer->texts.find(s.trackId);
                if (s.decoded && it != app.observer->texts.end()) {
                    const POINT top = toScreen(s.outline.corners[0]);
                    std::wstring label = widen(it->second.text);
                    if (label.size() > 60) {
                        label = label.substr(0, 57) + L"...";
                    }
                    drawText(dc, static_cast<int>(top.x), static_cast<int>(std::max<LONG>(0, top.y - 22)), label,
                             RGB(0, 255, 0));
                }
            }
            SelectObject(dc, oldPen);
            SelectObject(dc, oldBrush);
            DeleteObject(roiPen);
            DeleteObject(okPen);
            DeleteObject(failPen);
            DeleteObject(finderPen);
        }
    }

    // HUD.
    drawText(dc, 8, 6, app.headline, RGB(255, 255, 255));
    drawText(dc, 8, 26, app.statsLine, RGB(200, 200, 200));
    if (!haveImage) {
        SelectObject(dc, app.bigFont);
        drawText(dc, 20, ch / 2 - 20,
                 app.warning.empty() ? std::wstring(L"Waiting for the first camera frame...") : app.warning,
                 app.warning.empty() ? RGB(255, 255, 255) : RGB(255, 80, 80));
        SelectObject(dc, app.font);
    } else if (!app.warning.empty()) {
        drawText(dc, 8, 46, app.warning, RGB(255, 80, 80));
    }
    {
        const std::lock_guard<std::mutex> lock(app.observer->mutex);
        int y = ch - 22;
        for (const DemoObserver::Decoded& d : app.observer->history) {
            const double age = std::chrono::duration<double>(Clock::now() - d.when).count();
            wchar_t prefix[32];
            std::swprintf(prefix, 32, L"%6.1f s ago  ", age);
            std::wstring line = prefix + widen(d.text);
            if (line.size() > 120) {
                line = line.substr(0, 117) + L"...";
            }
            drawText(dc, 8, y, line, RGB(0, 255, 0));
            y -= 20;
        }
    }

    BitBlt(wdc, 0, 0, cw, ch, dc, 0, 0, SRCCOPY);
    SelectObject(dc, oldFont);
    SelectObject(dc, oldBmp);
    DeleteObject(bmp);
    DeleteDC(dc);
    EndPaint(hwnd, &ps);
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    App* app = reinterpret_cast<App*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    switch (msg) {
    case WM_CREATE: {
        const auto* cs = reinterpret_cast<const CREATESTRUCTW*>(lp);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(cs->lpCreateParams));
        SetTimer(hwnd, 1, 33, nullptr); // ~30 Hz repaint.
        return 0;
    }
    case WM_TIMER:
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;
    case WM_ERASEBKGND:
        return 1; // Painted entirely in WM_PAINT (no flicker).
    case WM_PAINT:
        if (app != nullptr) {
            paint(hwnd, *app);
            return 0;
        }
        break;
    case WM_KEYDOWN:
        if (wp == VK_ESCAPE) {
            DestroyWindow(hwnd);
            return 0;
        }
        break;
    case WM_DESTROY:
        KillTimer(hwnd, 1);
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

HWND createPreviewWindow(App& app, int imageW, int imageH) {
    HINSTANCE inst = GetModuleHandleW(nullptr);
    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = windowProc;
    wc.hInstance = inst;
    wc.hCursor = static_cast<HCURSOR>(LoadImageW(nullptr, L"#32512", IMAGE_CURSOR, 0, 0, LR_SHARED | LR_DEFAULTSIZE));
    wc.lpszClassName = L"pmvision_preview";
    if (RegisterClassExW(&wc) == 0) {
        return nullptr;
    }
    // Initial client size: the camera image, at most 1280 px wide.
    const double s = std::min(1.0, 1280.0 / std::max(1, imageW));
    RECT r{0, 0, static_cast<LONG>(imageW * s), static_cast<LONG>(imageH * s)};
    AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE);
    return CreateWindowExW(0, wc.lpszClassName, L"pmvision camera preview (Esc or close to quit)",
                           WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT, r.right - r.left,
                           r.bottom - r.top, nullptr, nullptr, inst, &app);
}

// ---------------------------------------------------------------------------

int listDevices() {
    std::vector<pmvision::CaptureDeviceInfo> devices;
    if (const pmvision::Status s = pmvision::MediaFoundationFrameSource::enumerateDevices(devices); !s) {
        printStatus("enumerateDevices", s);
        return 1;
    }
    if (devices.empty()) {
        std::printf("no video capture devices\n");
        return 0;
    }
    for (const pmvision::CaptureDeviceInfo& d : devices) {
        std::printf("%u: %s\n   %s\n", static_cast<unsigned>(d.index), d.friendlyName.c_str(), d.symbolicLink.c_str());
        std::vector<pmvision::CaptureFormatInfo> formats;
        if (const pmvision::Status s =
                pmvision::MediaFoundationFrameSource::enumerateFormats(std::to_string(d.index), formats);
            !s) {
            printStatus("enumerateFormats", s);
            continue;
        }
        for (const pmvision::CaptureFormatInfo& f : formats) {
            std::printf("   %5dx%-5d %7.2f fps  %s\n", f.resolution.width, f.resolution.height, f.frameRate.value(),
                        f.subtype.c_str());
        }
    }
    return 0;
}

bool parseCores(const char* text, pmvision::StageAffinity& a) {
    int c[3] = {-1, -1, -1};
    if (std::sscanf(text, "%d,%d,%d", &c[0], &c[1], &c[2]) != 3) {
        return false;
    }
    a.capture = c[0];
    a.detect = c[1];
    a.decode = c[2];
    return true;
}

int usage(const char* argv0) {
    std::fprintf(stderr,
                 "usage: %s --list\n"
                 "       %s [--device ID] [--size WxH] [--fps N] [--exposure-us N]\n"
                 "          [--shutter global|rolling|auto] [--line-delay-ns X] [--seconds N]\n"
                 "          [--cores C,D,E] [--no-window]\n",
                 argv0, argv0);
    return 2;
}

/// Console message plus a message box (the demo may be started from Explorer).
int fatal(const char* step, pmvision::Status s, std::string_view detail, bool window) {
    printStatus(step, s, detail);
    if (window) {
        std::string text = std::string(step) + " failed: " + std::string(s.message());
        if (!detail.empty()) {
            text += "\n\n" + std::string(detail);
        }
        MessageBoxW(nullptr, widen(text).c_str(), L"pmvision camera demo", MB_OK | MB_ICONERROR);
    }
    return 1;
}

} // namespace

int main(int argc, char** argv) {
    SetConsoleOutputCP(CP_UTF8); // Decoded payloads are UTF-8.

    pmvision::CameraConfig camera;
    camera.kind = pmvision::SourceKind::Usb;
    camera.resolution = {1280, 720};
    camera.frameRate = {30, 1};
    camera.bufferCount = 8;
    camera.shutter.mode = pmvision::ShutterMode::AutoDetect;
    pmvision::PipelineConfig config;
    int seconds = 0; // 0 = until the window is closed / Esc / Ctrl+C.
    bool window = true;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--list") {
            return listDevices();
        }
        if (arg == "--no-window") {
            window = false;
            continue;
        }
        if (arg == "--help" || arg == "-h" || i + 1 >= argc) {
            return usage(argv[0]);
        }
        const char* v = argv[++i];
        if (arg == "--device") {
            camera.setDeviceId(v);
        } else if (arg == "--size") {
            int w = 0;
            int h = 0;
            if (std::sscanf(v, "%dx%d", &w, &h) != 2 || w < 0 || h < 0) {
                return usage(argv[0]);
            }
            camera.resolution = {w, h};
        } else if (arg == "--fps") {
            camera.frameRate = {static_cast<std::uint32_t>(std::strtoul(v, nullptr, 10)), 1};
        } else if (arg == "--exposure-us") {
            camera.exposureNs = static_cast<pmvision::DurationNs>(std::atof(v) * 1000.0);
        } else if (arg == "--shutter") {
            const std::string m = v;
            camera.shutter.mode = m == "global"    ? pmvision::ShutterMode::GlobalShutter
                                  : m == "rolling" ? pmvision::ShutterMode::RollingShutter
                                                   : pmvision::ShutterMode::AutoDetect;
        } else if (arg == "--line-delay-ns") {
            camera.shutter.lineDelayNs = std::atof(v);
        } else if (arg == "--seconds") {
            seconds = std::atoi(v);
        } else if (arg == "--cores") {
            if (!parseCores(v, config.affinity)) {
                return usage(argv[0]);
            }
        } else {
            return usage(argv[0]);
        }
    }

    // [1/5] Devices.
    std::printf("[1/5] Enumerating cameras...\n");
    std::vector<pmvision::CaptureDeviceInfo> devices;
    if (const pmvision::Status s = pmvision::MediaFoundationFrameSource::enumerateDevices(devices); !s) {
        return fatal("Enumerating cameras", s, "MFStartup or MFEnumDeviceSources failed", window);
    }
    std::printf("      %zu camera(s) found\n", devices.size());
    for (const pmvision::CaptureDeviceInfo& d : devices) {
        std::printf("      %u: %s\n", static_cast<unsigned>(d.index), d.friendlyName.c_str());
    }
    if (devices.empty()) {
        return fatal("Enumerating cameras", pmvision::ErrorCode::NotFound,
                     "No camera is visible to Media Foundation. Check the cable, Device Manager and "
                     "Settings > Privacy & security > Camera.",
                     window);
    }

    // [2/5] Open.
    std::printf("[2/5] Opening camera \"%.*s\" (requested %dx%d @ %u fps, exposure %s)...\n",
                static_cast<int>(camera.deviceIdView().size()), camera.deviceIdView().data(),
                camera.resolution.width, camera.resolution.height, static_cast<unsigned>(camera.frameRate.numerator),
                camera.exposureNs > 0 ? "manual" : "auto");
    pmvision::MediaFoundationFrameSource source;
    if (const pmvision::Status s = source.open(camera); !s) {
        return fatal("Opening the camera", s, source.lastError(), window);
    }
    const pmvision::CameraConfig& active = source.config();
    const std::string exposureText =
        source.appliedExposureNs() > 0
            ? std::to_string(static_cast<double>(source.appliedExposureNs()) * 1.0e-3) + " us"
            : std::string("auto");
    char headline[512];
    std::snprintf(headline, sizeof(headline), "%.*s | %dx%d @ %.2f fps (native %.*s) | exposure %s",
                  static_cast<int>(source.friendlyName().size()), source.friendlyName().data(), active.resolution.width,
                  active.resolution.height, active.frameRate.value(), static_cast<int>(source.nativeSubtype().size()),
                  source.nativeSubtype().data(), exposureText.c_str());
    std::printf("      opened: %s\n", headline);

    // [3/5] Pipeline.
    std::printf("[3/5] Creating the pipeline...\n");
    std::unique_ptr<pmvision::IQrPipeline> pipeline;
    if (const pmvision::Status s = pmvision::createPipeline(config, pipeline); !s) {
        return fatal("Creating the pipeline", s, {}, window);
    }
    DemoObserver observer;
    observer.pipeline = pipeline.get();
    if (const pmvision::Status s = pipeline->addObserver(observer); !s) {
        return fatal("Adding the observer", s, {}, window);
    }
    PreviewImage image;
    image.width = active.resolution.width;
    image.height = active.resolution.height;
    image.pixels.assign(static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height), 0);
    PreviewTapSource tap(source, image);

    // [4/5] Window.
    App app;
    app.image = &image;
    app.observer = &observer;
    app.headline = widen(headline);
    app.statsLine = L"starting...";
    app.bmi.header.biSize = sizeof(BITMAPINFOHEADER);
    app.bmi.header.biPlanes = 1;
    app.bmi.header.biBitCount = 8;
    app.bmi.header.biCompression = BI_RGB;
    app.bmi.header.biClrUsed = 256;
    for (int i = 0; i < 256; ++i) {
        const auto v = static_cast<BYTE>(i);
        app.bmi.colors[i] = RGBQUAD{v, v, v, 0};
    }
    HWND hwnd = nullptr;
    if (window) {
        std::printf("[4/5] Opening the preview window...\n");
        app.font = CreateFontW(-16, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                               CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, FIXED_PITCH, L"Consolas");
        app.bigFont = CreateFontW(-28, 0, 0, 0, FW_BOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                                  CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, DEFAULT_PITCH, L"Segoe UI");
        hwnd = createPreviewWindow(app, image.width, image.height);
        if (hwnd == nullptr) {
            std::fprintf(stderr, "      could not create the window (error %lu); continuing without preview\n",
                         static_cast<unsigned long>(GetLastError()));
        }
    } else {
        std::printf("[4/5] Preview window disabled (--no-window)\n");
    }

    // [5/5] Stream.
    std::printf("[5/5] Starting the camera stream...\n");
    std::signal(SIGINT, onSignal);
    if (const pmvision::Status s = pipeline->start(tap); !s) {
        if (hwnd != nullptr) {
            DestroyWindow(hwnd);
        }
        return fatal("Starting the camera stream", s, source.lastError(), window);
    }

    const auto t0 = Clock::now();
    auto lastStats = t0;
    bool firstFrameReported = false;
    bool noFrameWarned = false;
    pmvision::PipelineStats prev{};
    std::uint64_t prevLatencyCount = 0;
    std::uint64_t prevLatencySum = 0;
    bool quit = false;
    while (!quit && !gStop.load(std::memory_order_relaxed)) {
        if (hwnd != nullptr) {
            MsgWaitForMultipleObjects(0, nullptr, FALSE, 20, QS_ALLINPUT);
            MSG msg;
            while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
                if (msg.message == WM_QUIT) {
                    quit = true;
                    break;
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        const auto now = Clock::now();
        if (seconds > 0 && now - t0 >= std::chrono::seconds(seconds)) {
            break;
        }

        // Start-up diagnostics.
        const std::uint64_t seen = tap.framesSeen.load(std::memory_order_relaxed);
        if (!firstFrameReported && seen > 0) {
            firstFrameReported = true;
            std::printf("      first frame after %.0f ms; streaming. Close the window, press Esc or Ctrl+C to stop.\n",
                        std::chrono::duration<double, std::milli>(now - t0).count());
            app.warning.clear();
        }
        if (!firstFrameReported && !noFrameWarned && now - t0 > std::chrono::seconds(3)) {
            noFrameWarned = true;
            const std::string err(source.lastError());
            std::fprintf(stderr,
                         "      WARNING: no frame from the camera after 3 s (captured %llu, dropped %llu).\n"
                         "      %s\n"
                         "      Possible causes: camera used by another application, privacy setting, or the\n"
                         "      requested format is not delivered. Try --list and --size/--fps of a listed format.\n",
                         static_cast<unsigned long long>(source.framesCaptured()),
                         static_cast<unsigned long long>(source.framesDropped()),
                         err.empty() ? "(no error reported by Media Foundation)" : err.c_str());
            app.warning = L"No frame from the camera after 3 s - see the console for the cause";
        }
        if (observer.deviceError.exchange(false, std::memory_order_relaxed)) {
            const std::string err(source.lastError());
            std::fprintf(stderr, "      camera error: %s\n", err.c_str());
            app.warning = L"Camera error: " + widen(err);
        }

        if (now - lastStats < std::chrono::seconds(1)) {
            continue;
        }
        const double dt = std::chrono::duration<double>(now - lastStats).count();
        lastStats = now;
        const pmvision::PipelineStats st = pipeline->stats();
        const std::uint64_t n = observer.latencyCount.load(std::memory_order_relaxed);
        const std::uint64_t sum = observer.latencyNsSum.load(std::memory_order_relaxed);
        const double avgMs = n > prevLatencyCount ? static_cast<double>(sum - prevLatencySum) /
                                                        static_cast<double>(n - prevLatencyCount) * 1.0e-6
                                                  : 0.0;
        char line[512];
        std::snprintf(line, sizeof(line),
                      "%.1f fps processed | captured %llu, camera drops %llu, pipeline drops %llu | decodes %llu | "
                      "latency %.2f ms | ROI frames %llu | shutter %s (%.0f ns/line)",
                      static_cast<double>(st.framesProcessed - prev.framesProcessed) / dt,
                      static_cast<unsigned long long>(source.framesCaptured()),
                      static_cast<unsigned long long>(source.framesDropped()),
                      static_cast<unsigned long long>(st.framesDroppedCapture + st.framesDroppedDecode),
                      static_cast<unsigned long long>(st.codesDecoded), avgMs,
                      static_cast<unsigned long long>(observer.roiFrames.load(std::memory_order_relaxed)),
                      observer.rolling.load(std::memory_order_relaxed) ? "rolling" : "global",
                      observer.lineDelayNs.load(std::memory_order_relaxed));
        std::printf("%s\n", line);
        std::fflush(stdout);
        app.statsLine = widen(line);
        prev = st;
        prevLatencyCount = n;
        prevLatencySum = sum;
    }

    std::printf("stopping...\n");
    if (hwnd != nullptr && IsWindow(hwnd)) {
        DestroyWindow(hwnd);
    }
    pipeline->stop();
    source.close();
    if (app.font != nullptr) {
        DeleteObject(app.font);
    }
    if (app.bigFont != nullptr) {
        DeleteObject(app.bigFont);
    }
    const pmvision::PipelineStats st = pipeline->stats();
    std::printf("done: %llu frames processed, %llu codes decoded\n",
                static_cast<unsigned long long>(st.framesProcessed), static_cast<unsigned long long>(st.codesDecoded));
    return 0;
}
