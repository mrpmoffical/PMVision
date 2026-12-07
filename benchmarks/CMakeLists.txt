# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

add_executable(pmvision_bench_core bench_core.cpp)
target_link_libraries(pmvision_bench_core PRIVATE pmvision::pmvision)
set_target_properties(pmvision_bench_core PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_bench_core)

add_executable(pmvision_bench_ecc bench_ecc.cpp)
target_link_libraries(pmvision_bench_ecc PRIVATE pmvision::pmvision)
set_target_properties(pmvision_bench_ecc PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_bench_ecc)

add_executable(pmvision_bench_detect bench_detect.cpp ${PROJECT_SOURCE_DIR}/tests/synthetic.cpp)
target_include_directories(pmvision_bench_detect PRIVATE ${PROJECT_SOURCE_DIR}/tests)
target_link_libraries(pmvision_bench_detect PRIVATE pmvision::pmvision)
set_target_properties(pmvision_bench_detect PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_bench_detect)

add_executable(pmvision_bench_decode bench_decode.cpp ${PROJECT_SOURCE_DIR}/tests/synthetic.cpp)
target_include_directories(pmvision_bench_decode PRIVATE ${PROJECT_SOURCE_DIR}/tests)
target_link_libraries(pmvision_bench_decode PRIVATE pmvision::pmvision)
set_target_properties(pmvision_bench_decode PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_bench_decode)

add_executable(pmvision_bench_pipeline bench_pipeline.cpp ${PROJECT_SOURCE_DIR}/tests/synthetic.cpp)
target_include_directories(pmvision_bench_pipeline PRIVATE ${PROJECT_SOURCE_DIR}/tests)
target_link_libraries(pmvision_bench_pipeline PRIVATE pmvision::pmvision)
set_target_properties(pmvision_bench_pipeline PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_bench_pipeline)
