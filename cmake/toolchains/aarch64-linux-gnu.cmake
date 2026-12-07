# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

# Cross-compilation for 64-bit ARM Linux (NVIDIA Jetson Orin / Xavier, Raspberry Pi 4/5,
# other Cortex-A boards) with the GNU cross toolchain:
#   sudo apt install g++-aarch64-linux-gnu        (Debian / Ubuntu)
#   cmake -S . -B build-arm64 -DCMAKE_TOOLCHAIN_FILE=<abs path>/cmake/toolchains/aarch64-linux-gnu.cmake
# The resulting binaries run on the target, or on an x86 host under
# qemu-aarch64 (functional testing only: emulated timing says nothing about
# the target's speed). CMAKE_CROSSCOMPILING_EMULATOR lets ctest use qemu.
#
# Jetson Orin (Cortex-A78AE, ARMv8.2-A): add -DCMAKE_CXX_FLAGS=-mcpu=cortex-a78ae
# for target-specific scheduling, or build natively on the device.

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(_prefix aarch64-linux-gnu)
set(CMAKE_C_COMPILER ${_prefix}-gcc)
set(CMAKE_CXX_COMPILER ${_prefix}-g++)

set(CMAKE_FIND_ROOT_PATH /usr/${_prefix})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

find_program(PMVISION_QEMU_AARCH64 qemu-aarch64)
if(PMVISION_QEMU_AARCH64)
    set(CMAKE_CROSSCOMPILING_EMULATOR ${PMVISION_QEMU_AARCH64} -L /usr/${_prefix})
endif()
