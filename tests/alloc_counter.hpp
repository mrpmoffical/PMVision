// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>

namespace pmvision::test {

/// Number of global operator new calls (all forms) since program start.
/// Implemented by replacing the global allocation functions in this test
/// binary (alloc_counter.cpp).
[[nodiscard]] std::uint64_t heapAllocations() noexcept;

} // namespace pmvision::test
