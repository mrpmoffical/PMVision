# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

# ---------------------------------------------------------------------------
# Unit tests (zero external dependencies)
# ---------------------------------------------------------------------------
add_executable(pmvision_tests
    test_main.cpp
    test_core_types.cpp
    test_frame_view.cpp
    test_arena.cpp
    test_ring_buffer.cpp
    test_matrix_geometry.cpp
    test_camera.cpp
    test_simd.cpp
    test_interfaces.cpp
    test_ecc.cpp
    test_preprocessing.cpp
    test_detection.cpp
    test_decoding.cpp
    test_geometry.cpp
    test_tracking.cpp
    test_pipeline.cpp
    test_robustness.cpp
    test_v4l2.cpp
    test_parallel.cpp
    synthetic.cpp
    alloc_counter.cpp)
target_link_libraries(pmvision_tests PRIVATE pmvision::pmvision)
set_target_properties(pmvision_tests PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_tests)
add_test(NAME pmvision_unit_tests COMMAND pmvision_tests)

# ---------------------------------------------------------------------------
# Header self-containment: every public header must compile on its own.
# ---------------------------------------------------------------------------
file(GLOB_RECURSE PMVISION_PUBLIC_HEADERS
    RELATIVE ${PROJECT_SOURCE_DIR}/include
    CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/include/pmvision/*.hpp)
set(_header_check_sources "")
foreach(header IN LISTS PMVISION_PUBLIC_HEADERS)
    string(MAKE_C_IDENTIFIER "${header}" _id)
    set(_src "${CMAKE_CURRENT_BINARY_DIR}/header_check/${_id}.cpp")
    file(CONFIGURE OUTPUT "${_src}" CONTENT "#include \"${header}\"\n#include \"${header}\"\n")
    list(APPEND _header_check_sources "${_src}")
endforeach()
add_library(pmvision_header_check OBJECT ${_header_check_sources})
target_link_libraries(pmvision_header_check PRIVATE pmvision::pmvision)
pmvision_apply_warnings(pmvision_header_check)
