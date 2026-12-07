// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/pixel_format.hpp"

namespace pmvision {

std::string_view toString(PixelFormat f) noexcept {
    switch (f) {
        case PixelFormat::Gray8:  return "Gray8";
        case PixelFormat::NV12:   return "NV12";
        case PixelFormat::NV21:   return "NV21";
        case PixelFormat::I420:   return "I420";
        case PixelFormat::YV12:   return "YV12";
        case PixelFormat::RGB24:  return "RGB24";
        case PixelFormat::BGR24:  return "BGR24";
        case PixelFormat::Count_: break;
    }
    return "Unknown";
}

} // namespace pmvision
