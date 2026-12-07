// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdint>
#include <string_view>
#include <type_traits>
#include <utility>

#include "pmvision/export.hpp"

namespace pmvision {

/// Error codes shared by every subsystem. Exceptions are never thrown on the
/// frame-processing hot path; all fallible operations report through these.
enum class ErrorCode : std::uint8_t {
    Ok = 0,
    InvalidArgument,
    InvalidFrame,
    UnsupportedFormat,
    OutOfMemory,          ///< Arena or pool exhausted (no heap fallback on hot path).
    QueueFull,
    QueueEmpty,
    Timeout,
    NotStarted,
    AlreadyStarted,
    DeviceError,
    EndOfStream,
    NotFound,             ///< e.g. no finder pattern triplet in the region.
    GeometryDegenerate,   ///< Singular homography / collinear points.
    FormatInfoUnreadable, ///< BCH(15,5) failure.
    VersionInfoUnreadable,///< BCH(18,6) failure.
    TooManyErrors,        ///< Reed-Solomon capacity exceeded.
    BitstreamCorrupt,
    UnsupportedFeature,
    Internal
};

/// Static, human readable name. Never allocates.
[[nodiscard]] PMVISION_API std::string_view toString(ErrorCode code) noexcept;

/// Lightweight status value (one byte).
class [[nodiscard]] Status {
public:
    constexpr Status() noexcept = default;
    constexpr Status(ErrorCode code) noexcept : code_(code) {} // NOLINT(google-explicit-constructor)

    [[nodiscard]] static constexpr Status ok() noexcept { return Status{}; }

    [[nodiscard]] constexpr bool isOk() const noexcept { return code_ == ErrorCode::Ok; }
    [[nodiscard]] constexpr explicit operator bool() const noexcept { return isOk(); }
    [[nodiscard]] constexpr ErrorCode code() const noexcept { return code_; }
    [[nodiscard]] std::string_view message() const noexcept { return toString(code_); }

    friend constexpr bool operator==(Status, Status) noexcept = default;

private:
    ErrorCode code_ = ErrorCode::Ok;
};

/// Minimal value-or-error carrier (subset of C++23 std::expected).
/// T must be nothrow default constructible and nothrow movable so that the
/// type stays usable on noexcept paths.
template <typename T>
class [[nodiscard]] Result {
    static_assert(std::is_nothrow_default_constructible_v<T>, "Result<T> requires nothrow default construction");
    static_assert(std::is_nothrow_move_constructible_v<T>,    "Result<T> requires nothrow move construction");

public:
    constexpr Result(T value) noexcept(std::is_nothrow_move_constructible_v<T>) // NOLINT
        : value_(std::move(value)), code_(ErrorCode::Ok) {}

    constexpr Result(ErrorCode code) noexcept : value_(), code_(code) {} // NOLINT

    constexpr Result(Status status) noexcept : value_(), code_(status.code()) {} // NOLINT

    [[nodiscard]] constexpr bool hasValue() const noexcept { return code_ == ErrorCode::Ok; }
    [[nodiscard]] constexpr explicit operator bool() const noexcept { return hasValue(); }
    [[nodiscard]] constexpr ErrorCode error() const noexcept { return code_; }
    [[nodiscard]] constexpr Status status() const noexcept { return Status{code_}; }

    /// Precondition: hasValue(). Accessing an error result returns the
    /// default-constructed value; it is never undefined behaviour.
    [[nodiscard]] constexpr const T& value() const& noexcept { return value_; }
    [[nodiscard]] constexpr T& value() & noexcept { return value_; }
    [[nodiscard]] constexpr T&& value() && noexcept { return std::move(value_); }

    [[nodiscard]] constexpr const T& operator*() const& noexcept { return value_; }
    [[nodiscard]] constexpr T& operator*() & noexcept { return value_; }
    [[nodiscard]] constexpr const T* operator->() const noexcept { return &value_; }
    [[nodiscard]] constexpr T* operator->() noexcept { return &value_; }

    [[nodiscard]] constexpr T valueOr(T fallback) const noexcept(std::is_nothrow_copy_constructible_v<T>) {
        return hasValue() ? value_ : std::move(fallback);
    }

private:
    T value_;
    ErrorCode code_;
};

} // namespace pmvision
