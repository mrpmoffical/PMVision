# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20)

project(pmvision
    VERSION 0.1.0
    DESCRIPTION "Dependency-free C++20 QR code capture, tracking and decoding library"
    LANGUAGES CXX)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(BUILD_SHARED_LIBS               "Build pmvision as a shared library"            OFF)
option(PMVISION_BUILD_TESTS            "Build the unit test runner"                    ${PROJECT_IS_TOP_LEVEL})
option(PMVISION_BUILD_BENCHMARKS       "Build the benchmark suite"                     ${PROJECT_IS_TOP_LEVEL})
option(PMVISION_WARNINGS_AS_ERRORS     "Treat compiler warnings as errors"             ${PROJECT_IS_TOP_LEVEL})
option(PMVISION_ENABLE_SIMD            "Enable AVX2 / NEON kernels (scalar fallback always present)" ON)
option(PMVISION_INSTALL                "Generate install and package export rules"     ON)
option(PMVISION_BUILD_EXAMPLES         "Build the example programs (camera demo on Windows)" ${PROJECT_IS_TOP_LEVEL})
option(PMVISION_CJK_CHARSETS          "Include GBK, Big5 and EUC-KR tables for ECI 28-30 (~100 KB; Shift JIS is always included)" ON)
set(PMVISION_SANITIZER "" CACHE STRING
    "Sanitizer set: empty, 'address;undefined', 'thread', 'undefined'")
set_property(CACHE PMVISION_SANITIZER PROPERTY STRINGS "" "address;undefined" "address" "undefined" "thread")

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(PmvisionCompilerOptions)
include(PmvisionSanitizers)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# Library target
# ---------------------------------------------------------------------------
set(PMVISION_SOURCES
    src/version.cpp
    src/core/status.cpp
    src/core/pixel_format.cpp
    src/core/frame_view.cpp
    src/core/parallel.cpp
    src/core/arena_allocator.cpp
    src/core/simd.cpp
    src/camera/camera_config.cpp
    src/camera/shutter_model.cpp
    src/geometry/homography.cpp
    src/geometry/sampling_grid.cpp
    src/geometry/shutter_compensators.cpp
    src/geometry/alignment_grid_refiner.cpp
    src/geometry/grid_module_sampler.cpp
    src/geometry/symbol_edge_locator.cpp
    src/tracking/kalman_tracker.cpp
    src/camera/memory_frame_source.cpp
    src/camera/raw_convert.cpp
    src/pipeline/component_factory.cpp
    src/pipeline/standard_pipeline.cpp
    src/pipeline/symbol_reader.cpp
    src/decoding/qr_types.cpp
    src/decoding/gf256.cpp
    src/decoding/bch.cpp
    src/decoding/reed_solomon.cpp
    src/decoding/charset_tables.cpp
    src/decoding/charset_converter.cpp
    src/decoding/bitstream_parser.cpp
    src/decoding/function_info_reader.cpp
    src/decoding/standard_qr_decoder.cpp
    src/preprocessing/luma_extractor.cpp
    src/preprocessing/integral_image.cpp
    src/preprocessing/adaptive_thresholder.cpp
    src/preprocessing/blur_analyzer.cpp
    src/preprocessing/deblur_filter.cpp
    src/preprocessing/standard_preprocessor.cpp
    src/detection/finder_pattern_detector.cpp
    src/detection/finder_pattern_grouper.cpp
    src/detection/alignment_pattern_detector.cpp
    src/detection/pyramid_scanner.cpp
    src/interfaces/interface_anchors.cpp
)

add_library(pmvision ${PMVISION_SOURCES})
add_library(pmvision::pmvision ALIAS pmvision)

target_compile_features(pmvision PUBLIC cxx_std_20)
set_target_properties(pmvision PROPERTIES
    CXX_EXTENSIONS            OFF
    CXX_VISIBILITY_PRESET     hidden
    VISIBILITY_INLINES_HIDDEN ON
    POSITION_INDEPENDENT_CODE ON
    VERSION                   ${PROJECT_VERSION}
    SOVERSION                 ${PROJECT_VERSION_MAJOR}
    EXPORT_NAME               pmvision)

target_include_directories(pmvision
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)

if(BUILD_SHARED_LIBS)
    target_compile_definitions(pmvision PRIVATE PMVISION_BUILDING_LIBRARY)
    target_compile_definitions(pmvision PUBLIC  PMVISION_SHARED)
endif()

if(PMVISION_CJK_CHARSETS)
    target_compile_definitions(pmvision PRIVATE PMVISION_CJK_CHARSETS=1)
else()
    target_compile_definitions(pmvision PRIVATE PMVISION_CJK_CHARSETS=0)
endif()

if(PMVISION_ENABLE_SIMD)
    target_compile_definitions(pmvision PUBLIC PMVISION_SIMD_ENABLED=1)
else()
    target_compile_definitions(pmvision PUBLIC PMVISION_SIMD_ENABLED=0)
endif()

find_package(Threads REQUIRED)
target_link_libraries(pmvision PUBLIC Threads::Threads)

pmvision_apply_warnings(pmvision)
# Scalar and SIMD kernels must round identically: no implicit fused multiply-add.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(pmvision PRIVATE -ffp-contract=off)
elseif(MSVC)
    target_compile_options(pmvision PRIVATE /fp:precise)
endif()

# AVX2 kernels: separate translation units compiled with AVX2 code generation,
# selected at runtime (simd::activeLevel()), so a generic x86-64 build still
# runs on CPUs without AVX2.
if(PMVISION_ENABLE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64|x64|i[3-6]86)$")
    set(PMVISION_AVX2_SOURCES src/preprocessing/threshold_avx2.cpp src/preprocessing/integral_avx2.cpp)
    target_sources(pmvision PRIVATE ${PMVISION_AVX2_SOURCES})
    target_compile_definitions(pmvision PRIVATE PMVISION_HAVE_AVX2_KERNELS=1)
    if(MSVC)
        set_source_files_properties(${PMVISION_AVX2_SOURCES} PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
    else()
        set(_avx2_flags -mavx2)
        if(MINGW)
            # GCC on Windows cannot guarantee 32-byte stack alignment for
            # spilled YMM registers (GCC PR 54412); make the assembler emit
            # unaligned moves so spills can never fault.
            list(APPEND _avx2_flags -Wa,-muse-unaligned-vector-move)
        endif()
        set_source_files_properties(${PMVISION_AVX2_SOURCES} PROPERTIES COMPILE_OPTIONS "${_avx2_flags}")
    endif()
endif()
# NEON kernels: NEON is part of the AArch64 base ISA (and of armhf builds
# with -mfpu=neon), so no runtime dispatch is needed beyond forceScalar().
if(PMVISION_ENABLE_SIMD AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64|armv7.*|arm)$")
    target_sources(pmvision PRIVATE src/preprocessing/threshold_neon.cpp src/preprocessing/integral_neon.cpp)
    target_compile_definitions(pmvision PRIVATE PMVISION_HAVE_NEON_KERNELS=1)
endif()
pmvision_apply_sanitizers(pmvision)

# Video4Linux2 camera adapter (Linux UAPI headers + POSIX only).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    option(PMVISION_V4L2 "Build the V4L2 camera adapter" ON)
    if(PMVISION_V4L2)
        target_sources(pmvision PRIVATE src/camera/v4l2_source.cpp)
    endif()
endif()

# Windows Media Foundation camera adapter: system libraries only.
if(WIN32)
    option(PMVISION_MEDIA_FOUNDATION "Build the Media Foundation camera adapter" ON)
    if(PMVISION_MEDIA_FOUNDATION)
        target_sources(pmvision PRIVATE src/camera/media_foundation_source.cpp)
        target_compile_definitions(pmvision PRIVATE _WIN32_WINNT=0x0A00 WINVER=0x0A00)
        target_link_libraries(pmvision PRIVATE mfplat mf mfreadwrite mfuuid ole32 strmiids)
    endif()
endif()

# ---------------------------------------------------------------------------
# Tests and benchmarks
# ---------------------------------------------------------------------------
if(PMVISION_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(PMVISION_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(PMVISION_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# ---------------------------------------------------------------------------
# Install / find_package export
# ---------------------------------------------------------------------------
if(PMVISION_INSTALL)
    install(TARGETS pmvision
        EXPORT  pmvisionTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    install(DIRECTORY include/pmvision DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    install(EXPORT pmvisionTargets
        FILE        pmvisionTargets.cmake
        NAMESPACE   pmvision::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/pmvision)

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/pmvisionConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/pmvisionConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/pmvision)

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/pmvisionConfigVersion.cmake
        VERSION       ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion)

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/pmvisionConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/pmvisionConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/pmvision)
    install(FILES LICENSE NOTICE DESTINATION ${CMAKE_INSTALL_DATADIR}/doc/pmvision)
endif()
