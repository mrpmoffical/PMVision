# SPDX-FileCopyrightText: 2026 Poyraz
# SPDX-License-Identifier: Apache-2.0

# Applies the sanitizer set selected by PMVISION_SANITIZER (GCC / Clang only).
function(pmvision_apply_sanitizers target)
    if(NOT PMVISION_SANITIZER)
        return()
    endif()
    if(MSVC)
        if("address" IN_LIST PMVISION_SANITIZER)
            target_compile_options(${target} PUBLIC /fsanitize=address)
        endif()
        return()
    endif()
    if("thread" IN_LIST PMVISION_SANITIZER AND "address" IN_LIST PMVISION_SANITIZER)
        message(FATAL_ERROR "ThreadSanitizer cannot be combined with AddressSanitizer")
    endif()
    list(JOIN PMVISION_SANITIZER "," _san)
    target_compile_options(${target} PUBLIC
        -fsanitize=${_san} -fno-omit-frame-pointer -fno-sanitize-recover=all)
    target_link_options(${target} PUBLIC -fsanitize=${_san})
endfunction()
