// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string_view>

#include "pmvision/export.hpp"

namespace pmvision {

inline constexpr std::uint32_t kVersionMajor = 0;
inline constexpr std::uint32_t kVersionMinor = 1;
inline constexpr std::uint32_t kVersionPatch = 0;

/// Version string of the headers the caller was compiled against.
inline constexpr std::string_view kVersionString = "0.1.0";

/// Version string of the binary actually linked (detects header/binary mismatch).
[[nodiscard]] PMVISION_API std::string_view linkedVersion() noexcept;

} // namespace pmvision
