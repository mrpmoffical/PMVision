// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/decoding/qr_types.hpp"

#include <type_traits>

namespace pmvision {

static_assert(std::is_trivially_copyable_v<ModuleMatrix>, "ModuleMatrix must be arena/queue friendly");
static_assert(dimensionForVersion(kMaxVersion) == 177);
static_assert(versionForDimension(21) == 1 && versionForDimension(177) == 40);

std::string_view toString(EcLevel level) noexcept {
    switch (level) {
        case EcLevel::L: return "L";
        case EcLevel::M: return "M";
        case EcLevel::Q: return "Q";
        case EcLevel::H: return "H";
    }
    return "?";
}

std::string_view toString(SegmentMode mode) noexcept {
    switch (mode) {
        case SegmentMode::Terminator:       return "Terminator";
        case SegmentMode::Numeric:          return "Numeric";
        case SegmentMode::Alphanumeric:     return "Alphanumeric";
        case SegmentMode::StructuredAppend: return "StructuredAppend";
        case SegmentMode::Byte:             return "Byte";
        case SegmentMode::Fnc1First:        return "FNC1First";
        case SegmentMode::Eci:              return "ECI";
        case SegmentMode::Kanji:            return "Kanji";
        case SegmentMode::Fnc1Second:       return "FNC1Second";
    }
    return "Unknown";
}

} // namespace pmvision
