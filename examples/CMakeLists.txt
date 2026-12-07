# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

add_executable(pmvision_scan_image scan_image.cpp)
target_link_libraries(pmvision_scan_image PRIVATE pmvision::pmvision)
set_target_properties(pmvision_scan_image PROPERTIES CXX_EXTENSIONS OFF)
pmvision_apply_warnings(pmvision_scan_image)

if(WIN32 AND PMVISION_MEDIA_FOUNDATION)
    add_executable(pmvision_camera_demo camera_demo.cpp)
    target_link_libraries(pmvision_camera_demo PRIVATE pmvision::pmvision user32 gdi32)
    set_target_properties(pmvision_camera_demo PROPERTIES CXX_EXTENSIONS OFF)
    pmvision_apply_warnings(pmvision_camera_demo)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND PMVISION_V4L2)
    add_executable(pmvision_v4l2_demo v4l2_demo.cpp)
    target_link_libraries(pmvision_v4l2_demo PRIVATE pmvision::pmvision)
    set_target_properties(pmvision_v4l2_demo PROPERTIES CXX_EXTENSIONS OFF)
    pmvision_apply_warnings(pmvision_v4l2_demo)
endif()
