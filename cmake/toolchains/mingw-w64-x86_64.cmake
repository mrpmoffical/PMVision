# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

# Cross-compilation from Linux to 64-bit Windows with MinGW-w64 (posix threads).
#   cmake -S . -B build-mingw -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/mingw-w64-x86_64.cmake
set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR x86_64)
set(PMVISION_MINGW_PREFIX x86_64-w64-mingw32 CACHE STRING "MinGW-w64 tool prefix")
set(CMAKE_C_COMPILER   ${PMVISION_MINGW_PREFIX}-gcc-posix)
set(CMAKE_CXX_COMPILER ${PMVISION_MINGW_PREFIX}-g++-posix)
set(CMAKE_RC_COMPILER  ${PMVISION_MINGW_PREFIX}-windres)
set(CMAKE_FIND_ROOT_PATH /usr/${PMVISION_MINGW_PREFIX})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
# Self-contained executables (no libstdc++/libgcc/winpthread DLLs to ship).
set(CMAKE_EXE_LINKER_FLAGS_INIT    "-static")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-static-libgcc -static-libstdc++")
