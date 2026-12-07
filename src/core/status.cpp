// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#include "pmvision/core/status.hpp"

namespace pmvision {

std::string_view toString(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::Ok:                    return "Ok";
        case ErrorCode::InvalidArgument:       return "InvalidArgument";
        case ErrorCode::InvalidFrame:          return "InvalidFrame";
        case ErrorCode::UnsupportedFormat:     return "UnsupportedFormat";
        case ErrorCode::OutOfMemory:           return "OutOfMemory";
        case ErrorCode::QueueFull:             return "QueueFull";
        case ErrorCode::QueueEmpty:            return "QueueEmpty";
        case ErrorCode::Timeout:               return "Timeout";
        case ErrorCode::NotStarted:            return "NotStarted";
        case ErrorCode::AlreadyStarted:        return "AlreadyStarted";
        case ErrorCode::DeviceError:           return "DeviceError";
        case ErrorCode::EndOfStream:           return "EndOfStream";
        case ErrorCode::NotFound:              return "NotFound";
        case ErrorCode::GeometryDegenerate:    return "GeometryDegenerate";
        case ErrorCode::FormatInfoUnreadable:  return "FormatInfoUnreadable";
        case ErrorCode::VersionInfoUnreadable: return "VersionInfoUnreadable";
        case ErrorCode::TooManyErrors:         return "TooManyErrors";
        case ErrorCode::BitstreamCorrupt:      return "BitstreamCorrupt";
        case ErrorCode::UnsupportedFeature:    return "UnsupportedFeature";
        case ErrorCode::Internal:              return "Internal";
    }
    return "Unknown";
}

} // namespace pmvision
