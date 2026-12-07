# PMVision

[![CI](../../actions/workflows/ci.yml/badge.svg)](../../actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

PMVision is a C++20 library that captures, tracks and decodes QR codes
(ISO/IEC 18004) in live video. It is written for codes that move fast past
the camera: on conveyor belts, on vehicles, or in hand-held scanning, on
global- and rolling-shutter sensors.

The whole stack is written from scratch: image preprocessing, pattern
detection, geometry, Reed-Solomon/BCH error correction, the ISO/IEC 18004
bit-stream decoder, a Kalman tracker, a lock-free three-stage pipeline,
SIMD kernels and the camera adapters. It has **no third-party
dependencies**; it uses only the C++ standard library and the operating
system's own APIs (Media Foundation on Windows, V4L2 on Linux).

Version: **0.1.0**. Detailed documentation (in Turkish):
[docs/USAGE.md](docs/USAGE.md) (build, demos, integration, tuning) and
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (design, algorithms,
measurements per phase).

---

## Contents

- [Features](#features)
- [Supported platforms](#supported-platforms)
- [Building](#building)
- [Demos](#demos)
- [Using the library](#using-the-library)
- [Tuning for fast motion](#tuning-for-fast-motion)
- [Performance](#performance)
- [Robustness envelope](#robustness-envelope)
- [Architecture](#architecture)
- [Verification status and limitations](#verification-status-and-limitations)
- [Repository layout](#repository-layout)
- [License](#license)

## Features

**Decoding (ISO/IEC 18004)**
- QR versions 1–40, error-correction levels L/M/Q/H, all eight masks.
- Numeric, alphanumeric, byte and Kanji modes, ECI (UTF-8, ISO-8859-x,
  Shift JIS; optional GBK, Big5, EUC-KR), FNC1 (GS1 and AIM), Structured
  Append.
- Mirrored symbols. Erasure-aware Reed-Solomon decoding using per-module
  confidence. Misdecode protection: a result is returned only when error
  correction, format and version information all agree.
- Compile-time GF(2^8) tables, BCH(15,5) format and BCH(18,6) version
  decoding.

**Preprocessing and detection**
- Zero-copy luma extraction from Gray8, NV12, NV21, I420 and YV12 frames;
  RGB24/BGR24 converted once.
- Integral image and Bradley-Roth / Sauvola adaptive thresholding with a
  low-contrast range term. AVX2 (x86-64) and NEON (AArch64) kernels, with a
  scalar fallback that produces bit-identical output.
- Motion-blur analysis (direction and length from the structure tensor) and
  directional Landweber deblurring at O(1) cost per pixel per iteration.
- Finder pattern detection on a multi-scale pyramid, triplet grouping,
  alignment pattern search.

**Geometry**
- Sub-pixel corner measurement from finder edges, homography, alignment
  lattice refinement for large versions.
- Rolling-shutter compensation (per-row time model) and automatic detection
  of the shutter type from motion.
- Module sampling with per-module confidence.

**Tracking and pipeline**
- Constant-acceleration Kalman tracker per code. The predicted region of
  interest (ROI) is scanned instead of the full frame; a full scan runs
  every N frames to pick up new codes.
- Three-stage pipeline (capture → detect → decode) on separate threads,
  connected by lock-free single-producer/single-consumer ring buffers.
  A synchronous mode is available for applications that own their frame
  loop.
- Fork-join worker pool for the detection stage (thresholding, blur
  analysis, deblurring). Optional CPU affinity per stage.
- No heap allocation on the steady-state frame path: per-stage arena
  allocators are sized once at start.

**Cameras**
- `MediaFoundationFrameSource` (Windows): device enumeration, native format
  selection, manual exposure, start-up diagnostics with HRESULT causes.
- `V4l2FrameSource` (Linux, Jetson): mmap streaming, single- and
  multi-planar API, zero-copy GREY/NV12, conversion of YUYV, Y10/Y12/Y16
  and raw Bayer (8/10/12/16-bit) to gray.
- `MemoryFrameSource` for frames delivered by any other SDK, and the
  `IFrameSource` interface for writing your own adapter.

## Supported platforms

| Platform | Compiler | Status |
|---|---|---|
| Linux x86-64 | GCC 13, Clang 18 | Built and tested (140/140), ASan/UBSan/TSan clean |
| Linux AArch64 (Jetson Orin/Xavier, Raspberry Pi 4/5) | GCC 13 cross | Built; tests pass under qemu-aarch64, NEON active. Not yet run on hardware |
| Windows x86-64 | MSYS2 MinGW-w64 GCC | Cross-built without warnings. Phase 4 test suite passed on a user machine (GCC 15.2); current suite not yet run on Windows |
| Windows x86-64 | MSVC (Visual Studio 2022) | Not tested; warning set `/W4` is configured |

Requirements: CMake 3.20 or newer, a C++20 compiler. Ninja is
recommended.

## Building

### Linux

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
```

On Linux the V4L2 adapter and `pmvision_v4l2_demo` are built by default
(`PMVISION_V4L2=ON`). They use only kernel headers and POSIX calls.

### Windows (MSYS2 MinGW64)

In the MSYS2 "MINGW64" shell:

```bash
pacman -S --needed mingw-w64-x86_64-gcc mingw-w64-x86_64-cmake mingw-w64-x86_64-ninja
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
build/tests/pmvision_tests.exe
```

The Media Foundation adapter is built by default on Windows
(`PMVISION_MEDIA_FOUNDATION=ON`). It links only Windows system libraries:
`mfplat mf mfreadwrite mfuuid ole32 strmiids`; the preview demo also links
`user32 gdi32`.

### Jetson / ARM64

Native build on the board (the GCC shipped with JetPack is sufficient):

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-mcpu=cortex-a78ae   # Orin
cmake --build build
build/tests/pmvision_tests
build/benchmarks/pmvision_bench_detect 1
build/benchmarks/pmvision_bench_detect 4
```

Cross build from x86-64 Linux:

```bash
sudo apt install g++-aarch64-linux-gnu qemu-user      # qemu only for running tests
cmake -S . -B build-arm64 -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/toolchains/aarch64-linux-gnu.cmake
cmake --build build-arm64
ctest --test-dir build-arm64          # runs through qemu-aarch64; timings are meaningless
```

The test runner prints `active SIMD level: NEON` when the NEON kernels are
in use.

### Build options

| Option | Default | Effect |
|---|---|---|
| `BUILD_SHARED_LIBS` | `OFF` | Build a shared library instead of a static one |
| `PMVISION_ENABLE_SIMD` | `ON` | AVX2 / NEON kernels, selected at run time on x86-64. The scalar path is always compiled |
| `PMVISION_CJK_CHARSETS` | `ON` | GBK, Big5 and EUC-KR tables for ECI 28–30 (~100 KB). Shift JIS is always included |
| `PMVISION_V4L2` | `ON` (Linux) | V4L2 camera adapter |
| `PMVISION_MEDIA_FOUNDATION` | `ON` (Windows) | Media Foundation camera adapter |
| `PMVISION_BUILD_TESTS` | top-level | Unit test runner `pmvision_tests` |
| `PMVISION_BUILD_BENCHMARKS` | top-level | Benchmarks `pmvision_bench_*` |
| `PMVISION_BUILD_EXAMPLES` | top-level | Example programs |
| `PMVISION_WARNINGS_AS_ERRORS` | top-level | `-Werror` / `/WX` |
| `PMVISION_SANITIZER` | empty | `address;undefined`, `address`, `undefined` or `thread` |
| `PMVISION_INSTALL` | `ON` | Install and package export rules |

"top-level" means the option is on when PMVision is the main project and off
when it is added with `add_subdirectory`.

### Install and `find_package`

```bash
cmake --install build --prefix /opt/pmvision
```

```cmake
find_package(pmvision 0.1 REQUIRED)        # with CMAKE_PREFIX_PATH=/opt/pmvision
target_link_libraries(app PRIVATE pmvision::pmvision)
```

`add_subdirectory(pmvision)` works as well and provides the same
`pmvision::pmvision` target.

## Demos

| Program | Platform | What it does |
|---|---|---|
| `pmvision_scan_image image.pgm [...]` | all | Decodes every QR code in binary PGM (P5) images |
| `pmvision_camera_demo` | Windows | Live camera with a preview window: tracked ROIs, finder centres, symbol outlines (green = decoded, red = found but not decoded), decoded text and per-second statistics |
| `pmvision_v4l2_demo` | Linux, Jetson | Console only (works over SSH): prints each decoded code with track id and latency, and once a second the frame rate, drops and per-stage times |

```bash
# Windows
build/examples/pmvision_camera_demo.exe --list
build/examples/pmvision_camera_demo.exe --device 0 --size 1280x720 --fps 30

# Linux / Jetson
build/examples/pmvision_v4l2_demo --device 0 --size 1280x720 --fps 60 --exposure-us 200
```

Both camera demos run until the window is closed or Ctrl+C is pressed
(`--seconds N` stops earlier). Common options: `--exposure-us`,
`--shutter global|rolling|auto`, `--line-delay-ns`, `--cores`. The V4L2 demo
also takes `--format FOURCC`, `--shift N` (bit shift for 10/12-bit raw data)
and `--detect-threads N`. Troubleshooting tables for both demos are in
[docs/USAGE.md §2](docs/USAGE.md#2-kamera-demoları).

## Using the library

Everything is available through one header, `<pmvision/pmvision.hpp>`.

### Threaded mode (camera → pipeline)

```cpp
#include <pmvision/pmvision.hpp>

class Sink final : public pmvision::IResultObserver {
public:
    void onDetection(const pmvision::QrDetection& d) noexcept override {
        // d.decoded.text(): UTF-8 text; d.corners: image corners;
        // d.trackId: stays the same while the code is tracked.
        // By default unchanged content on a track is reported once.
    }
    void onFrameProcessed(const pmvision::FrameStats&) noexcept override {}
    void onError(pmvision::ErrorCode, std::uint64_t /*frameIndex*/) noexcept override {}
};

int main() {
    pmvision::V4l2FrameSource camera;          // Windows: pmvision::MediaFoundationFrameSource
    pmvision::CameraConfig cam;
    cam.setDeviceId("/dev/video0");
    cam.resolution = {1280, 720};
    cam.frameRate = {60, 1};
    cam.exposureNs = 200'000;                  // 200 µs manual exposure (0 = automatic)
    cam.shutter.mode = pmvision::ShutterMode::AutoDetect;
    if (!camera.open(cam)) {
        // camera.lastError() describes the cause
        return 1;
    }

    pmvision::PipelineConfig cfg;              // default: ThreeStage
    std::unique_ptr<pmvision::IQrPipeline> pipeline;
    (void)pmvision::createPipeline(cfg, pipeline);
    Sink sink;
    (void)pipeline->addObserver(sink);         // before start()
    (void)pipeline->start(camera);             // capture | detect | decode threads
    // ... run ...
    pipeline->stop();                          // joins threads, returns buffers
    camera.close();
}
```

Observer callbacks run on the decode thread and must not block. Copy results
into your own queue for network or database work.

### Synchronous mode (you own the frame loop)

```cpp
pmvision::PipelineConfig cfg;
cfg.threading = pmvision::ThreadingModel::Synchronous;
cfg.shutter.mode = pmvision::ShutterMode::GlobalShutter;
(void)pmvision::createPipeline(cfg, pipeline);
(void)pipeline->addObserver(sink);

pmvision::FrameMetadata meta;
meta.timestampNs = captureTimeNs;              // real time: used by tracking and shutter model
meta.frameIndex = index;
auto frame = pmvision::FrameView::fromContiguous(bytes, pmvision::PixelFormat::NV12,
                                                 width, height, stride, meta);
(void)pipeline->processFrame(*frame);          // observers run inside this call
```

`FrameView` does not copy pixel data.

### Your own camera source

For vendor SDKs (GenICam, GigE Vision, Jetson Argus) implement
`IFrameSource`:

- `acquire()` returns a `FrameView` over the driver buffer, tagged with
  `metadata().bufferToken`.
- `release(token)` is called exactly once per buffer, possibly from another
  thread, so it must be thread-safe.
- `capabilities().maxBuffersInFlight` must be at least 5.

The simpler alternative is `MemoryFrameSource::submit()` from the SDK
callback; it costs one copy.

## Tuning for fast motion

Exposure time is the most important setting. Motion blur equals image
speed × exposure. Blur up to 1.5 modules is read reliably (8/8 in the
robustness tests); above 2 modules the read rate drops.

```
max_exposure = 1.5 × module_px / speed_px_per_s
```

Example: a vehicle passes at 72 km/h (20 m/s), the code module is 0.5 mm and
3 px in the image. Then 1 mm = 6 px, speed = 120 000 px/s, and
max_exposure = 1.5 × 3 / 120 000 ≈ **37 µs**. Exposures this short need
strong, preferably strobed, lighting.

Other settings (`PipelineConfig`):

| Setting | Default | When to change |
|---|---|---|
| `threshold.bias` | 0.15 | 0.05 reads contrast down to 15 gray levels, at the cost of a lower read rate on small (2.5 px) modules |
| `detectThreads` | 0 (auto) | Worker count for the detection stage. Auto: 1 if hardware threads ≤ 4, otherwise min(4, hw − 3) |
| `fullScanIntervalFrames` | 15 | Lower = new codes found sooner, higher average latency |
| `maxPyramidLevels` | 3 | 4 for codes that fill the frame, 2 for small codes only |
| `maxCodesPerFrame` | 4 | Up to 8 codes per frame |
| `deduplicateResults` | true | false to be notified on every frame |
| `affinity` | none | Pin the three stages (and detection workers) to separate physical cores |
| `CameraConfig::shutter` | AutoDetect | Set `GlobalShutter`, or `RollingShutter` with `lineDelayNs`, when the sensor is known |

Camera choice: prefer a global-shutter sensor; aim for at least 3 px per
module; choose a frame rate that gives 3–4 frames while the code is in view.
Full table and explanations: [docs/USAGE.md §4](docs/USAGE.md#4-hızlı-hareket-için-ayar).

## Performance

Measured on a shared 4-vCPU cloud VM (Intel Xeon 2.1 GHz, GCC 13 `-O3`,
AVX2), 1920×1080. Values are p50 medians of three runs; consecutive runs on
this VM vary by up to ±30 %. **No measurements exist yet for Jetson or other
ARM hardware.**

Detection stage (`pmvision_bench_detect [threads]`):

| Operation | 1 thread | 4 threads |
|---|---|---|
| Integral image | 0.63 ms | 0.49 ms (serial path) |
| Bradley-Roth threshold (AVX2) | 1.47 ms | 0.71 ms |
| Blur analysis | 2.18 ms | 0.71 ms |
| Deblur, blur length 9 px | 41–47 ms | 13.8–14.2 ms |
| Full-frame scan, sharp code | 1.67 ms | 1.80 ms |
| Full-frame scan, 8 px motion blur | 17.9 ms | 9.1 ms |
| Full-frame scan, no code (worst case) | 4.3 ms | 4.0 ms |
| Predicted 400×400 ROI, blurred | 2.8 ms | 2.2 ms |

The difference between 1 and 4 threads on sharp frames is within measurement
noise; multi-threading pays off on blurred frames and deblurring.

Pipeline (`pmvision_bench_pipeline`, v4-Q code, 4 px/module, 1500 px/s motion):

| Scenario | 1280×720 p50 / p99 | 1920×1080 p50 / p99 |
|---|---|---|
| Synchronous, tracking on: predicted-ROI frames | 0.92 / 8.6 ms | 0.64 / 1.5 ms |
| Synchronous, tracking off (full scan every frame) | 3.1 / 10.7 ms | 4.3 / 13.9 ms |
| Three-stage, 60 fps producer, capture → decoded | 1.08 / 9.1 ms, 0 drops | 1.14 / 17.6 ms, 0 drops |
| Three-stage, 240 fps producer | 227.6 frames/s processed | 30/480 frames dropped |

The 1280×720 rows and the 60 fps row are Phase 5 measurements; the
1920×1080 tracking-off and 240 fps rows are Phase 7.

Matrix decoding (`pmvision_bench_decode`): v40 0.31 ms, v25 0.11 ms.

## Robustness envelope

Synthetic 640×480 images, one distortion varied per row, 8 orientations
each; the result is the number of orientations decoded. Source:
[tests/test_robustness.cpp](tests/test_robustness.cpp). The tests pin these
numbers and check that no case returns wrong content.

| Distortion | Result |
|---|---|
| Motion blur (v4, 6 px/module) | 0–1.5 modules 8/8; 2 modules 7/8; 2.5 modules 0/8 |
| Gaussian noise σ | 8/8 up to 50 gray levels |
| Horizontal illumination gradient | 8/8 up to 0.15 |
| Contrast, default bias | 8/8 down to 20 gray levels; 2/8 at 15; 0/8 at 12 |
| Contrast, bias 0.05 | 8/8 down to 15 gray levels; 1/8 at 12 |
| Module size (v10) | 1.5 px 4/8; 2 px 6/8; ≥ 2.5 px 8/8 |
| Perspective (keystone) | 8/8 up to 0.2; 7/8 at 0.3; 0/8 at 0.4 |

These are synthetic images. Limits on a real camera (focus, lens, glare,
dirt) need a regression set built from real recordings; that does not exist
yet.

## Architecture

```
IFrameSource ──► [capture thread] ──SPSC──► [detect thread + worker pool] ──SPSC──► [decode thread] ──► IResultObserver
 (camera,          acquire, shutter          luma, integral, threshold,             module sampling,
  memory)          metadata                  blur analysis, deblur,                 ECC, bit stream,
                                             finder/alignment search,               Kalman update,
                                             Kalman-predicted ROI                   deduplication
```

- Every stage is behind an interface (`IPreprocessor`, `IPatternDetector`,
  `ISymbolReader`, `IMotionTracker`, `IFrameSource`, ...) and assembled by a
  factory (`createPipeline`). Components can be replaced without changing
  the pipeline.
- Memory: each stage owns an arena allocator reset per frame; no heap
  allocation in the steady state (verified by an allocation-counting test).
- Concurrency: stages communicate only through lock-free SPSC rings; the
  worker pool uses an atomic ticket for work distribution and a bounded
  spin followed by a condition-variable sleep.
- SIMD: kernels are chosen at run time on x86-64 (AVX2 or scalar) and at
  compile time on AArch64 (NEON). SIMD and scalar results are bit-identical
  and tested against each other.

Class diagram, design patterns and per-component algorithm notes:
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Verification status and limitations

Tested in this project's build environment:

| Check | Result |
|---|---|
| GCC 13 Debug static and shared, `-Werror` | 0 warnings, 140/140 tests |
| Clang 18 Release shared, `-Werror` | 0 warnings, 140/140 tests |
| GCC ASan + UBSan, GCC TSan | clean, 140/140 |
| `PMVISION_ENABLE_SIMD=OFF`, `PMVISION_CJK_CHARSETS=OFF` | 140/140 |
| Every public header compiles on its own | passed |
| Heap allocations per frame (synchronous pipeline, steady state) | 0 |
| AArch64 cross build + tests under qemu | 0 warnings, 140/140, NEON bit-identical to scalar |
| MinGW-w64 cross build (library, tests, benchmarks, examples) | 0 warnings |
| `install` + `find_package` consumer | passed |

Not tested:

- **No real camera.** The Media Foundation and V4L2 adapters have not run
  against a physical device in this environment. The V4L2 state machine is
  tested with a simulated device, including end-to-end decoding.
- **No Jetson timing.** NEON correctness was checked under qemu only.
- **Windows executables** of the current version were not run (only
  cross-compiled).
- **MSVC** and Clang sanitizers were not tested.
- **CI** ([.github/workflows/ci.yml](.github/workflows/ci.yml)) is written
  but has not run yet; it runs on the first push.

Known limitations:

- Motion blur beyond about 2.3 modules destroys the information (the box
  kernel's zero falls on the module frequency); deblurring cannot recover
  it. The fix is shorter exposure and stronger light.
- A full-frame scan costs 4–18 ms at 1080p. With tracking on it runs every
  15 frames.
- MJPEG cameras are not supported; use the camera's YUYV mode or a camera
  that delivers GREY/YUYV.
- Raw Bayer is converted without an ISP: no black level, lens shading or
  white balance.
- Only QR codes are supported (no Micro QR, rMQR, Data Matrix or barcodes).

## Repository layout

```
include/pmvision/   public headers (core, camera, preprocessing, detection,
                    geometry, decoding, tracking, pipeline)
src/                implementation
tests/              unit, integration and robustness tests (own minimal framework)
benchmarks/         pmvision_bench_core / _ecc / _detect / _decode / _pipeline
examples/           scan_image, camera_demo (Windows), v4l2_demo (Linux)
cmake/              compiler options, sanitizers, package config, toolchains
tools/              generators for charset tables and golden test symbols (Python)
docs/               USAGE.md, ARCHITECTURE.md (Turkish)
```

Contribution rules: [CONTRIBUTING.md](CONTRIBUTING.md). Release history:
[CHANGELOG.md](CHANGELOG.md).

## License

Copyright 2026 Poyraz.

PMVision is licensed under the [Apache License, Version 2.0](LICENSE). You
may use, modify and distribute it, including in closed-source and commercial
products, provided that you keep the copyright and license notices, include
the [NOTICE](NOTICE) file with redistributions, and state significant
changes you made. The license includes an express patent grant from
contributors and terminates that grant for anyone who brings a patent claim
over the software. It is provided "AS IS", without warranty.

Every source file carries an SPDX header:

```
// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0
```

Contributions are accepted under the same license (Apache-2.0 §5).
