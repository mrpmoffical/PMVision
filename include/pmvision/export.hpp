// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

// Symbol visibility for static and shared builds.
//  - PMVISION_SHARED            : defined (PUBLIC) when pmvision is a shared library.
//  - PMVISION_BUILDING_LIBRARY  : defined (PRIVATE) while compiling pmvision itself.

#if defined(PMVISION_SHARED)
#  if defined(_WIN32) || defined(__CYGWIN__)
#    if defined(PMVISION_BUILDING_LIBRARY)
#      define PMVISION_API __declspec(dllexport)
#    else
#      define PMVISION_API __declspec(dllimport)
#    endif
#  elif defined(__GNUC__) || defined(__clang__)
#    define PMVISION_API __attribute__((visibility("default")))
#  else
#    define PMVISION_API
#  endif
#else
#  if defined(__GNUC__) || defined(__clang__)
#    define PMVISION_API __attribute__((visibility("default")))
#  else
#    define PMVISION_API
#  endif
#endif

#if defined(__GNUC__) || defined(__clang__)
#  define PMVISION_LIKELY(x)   __builtin_expect(!!(x), 1)
#  define PMVISION_UNLIKELY(x) __builtin_expect(!!(x), 0)
#  define PMVISION_RESTRICT    __restrict__
#elif defined(_MSC_VER)
#  define PMVISION_LIKELY(x)   (x)
#  define PMVISION_UNLIKELY(x) (x)
#  define PMVISION_RESTRICT    __restrict
#else
#  define PMVISION_LIKELY(x)   (x)
#  define PMVISION_UNLIKELY(x) (x)
#  define PMVISION_RESTRICT
#endif
