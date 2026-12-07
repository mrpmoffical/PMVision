# Changelog

All notable changes to this project are documented in this file. The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the
project uses [Semantic Versioning](https://semver.org/).

## [Unreleased]

## [0.1.0] - 2026-12-07

First public version. Developed in seven phases; details and measurements per
phase are in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) §9–§14.

### Added

- **Phase 1 – Architecture and core:** CMake package with static/shared
  builds and `find_package` export; `Status`/`ErrorCode`, `FrameView`
  (zero-copy, Gray8/NV12/NV21/I420/YV12/RGB24/BGR24), arena allocator, SPSC
  ring buffer, run-time SIMD detection; all abstract interfaces.
- **Phase 2 – Error correction:** constexpr GF(2^8), BCH(15,5) format and
  BCH(18,6) version decoding, Reed-Solomon with erasure support.
- **Phase 3 – Preprocessing and detection:** luma extraction, integral image,
  Bradley-Roth and Sauvola thresholding (AVX2), motion-blur analysis,
  directional Landweber deblurring, finder pattern detection and grouping,
  alignment pattern search, multi-scale pyramid scanner.
- **Phase 4 – Geometry and decoder:** finder-edge corner measurement,
  homography, global and rolling-shutter compensation, alignment lattice
  refinement, module sampling with confidence; complete ISO/IEC 18004
  decoder (all modes, ECI, FNC1, Structured Append, mirrored symbols,
  misdecode protection, erasure decoding).
- **Phase 5 – Tracking and pipeline:** constant-acceleration Kalman tracker
  with predicted ROIs; lock-free three-stage pipeline (`createPipeline`) and
  synchronous mode; rolling-shutter auto-detection; `MemoryFrameSource`;
  Windows Media Foundation camera adapter.
- **Phase 6 – Live preview and robustness:** `IResultObserver::onFrameAnnotated`;
  Win32/GDI preview window in `pmvision_camera_demo` running until closed;
  camera start-up diagnostics; measured robustness envelope
  (`tests/test_robustness.cpp`); usage guide.
- **Phase 7 – High speed, multi-core, ARM:** fork-join worker pool for the
  detection stage; AVX2/NEON integral and threshold kernels; low-contrast
  range term in thresholding; faster finder scan and module sampling; Linux
  V4L2 adapter (mmap, multi-planar, GREY/NV12/YUYV/Y10–16/Bayer) and
  `pmvision_v4l2_demo`; AArch64 cross toolchain with qemu test support.
- Repository: Apache-2.0 license, NOTICE, SPDX headers, GitHub Actions CI,
  contribution guide.

### Changed

- Project renamed from `qrvision` to **PMVision** (`pmvision` namespace,
  target, CMake package and directories; `PMVISION_` macros and options).

[Unreleased]: ../../compare/v0.1.0...HEAD
[0.1.0]: ../../releases/tag/v0.1.0
