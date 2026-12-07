// SPDX-FileCopyrightText: 2026 Poyraz
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <type_traits>

namespace pmvision {

namespace detail {
template <typename T>
[[nodiscard]] constexpr T constexprAbs(T v) noexcept { return v < T{0} ? -v : v; }
} // namespace detail

/// Fixed-size, row-major, stack-allocated dense matrix. Fully constexpr and
/// noexcept. Sized for the library's needs: 3x3 homographies, 8x8 DLT
/// systems, 6x6 / 4x6 Kalman states. Not intended for large matrices.
template <typename T, std::size_t Rows, std::size_t Cols>
    requires std::is_floating_point_v<T>
class Matrix {
public:
    using value_type = T;
    static constexpr std::size_t kRows = Rows;
    static constexpr std::size_t kCols = Cols;

    constexpr Matrix() noexcept = default;

    /// Row-major initialisation from exactly Rows*Cols values.
    template <typename... Args>
        requires(sizeof...(Args) == Rows * Cols && (std::is_convertible_v<Args, T> && ...))
    constexpr explicit Matrix(Args... values) noexcept : data_{static_cast<T>(values)...} {}

    [[nodiscard]] static constexpr Matrix zero() noexcept { return Matrix{}; }

    [[nodiscard]] static constexpr Matrix identity() noexcept
        requires(Rows == Cols)
    {
        Matrix m{};
        for (std::size_t i = 0; i < Rows; ++i) {
            m(i, i) = T{1};
        }
        return m;
    }

    [[nodiscard]] constexpr T& operator()(std::size_t r, std::size_t c) noexcept { return data_[r * Cols + c]; }
    [[nodiscard]] constexpr const T& operator()(std::size_t r, std::size_t c) const noexcept {
        return data_[r * Cols + c];
    }
    [[nodiscard]] constexpr T* data() noexcept { return data_.data(); }
    [[nodiscard]] constexpr const T* data() const noexcept { return data_.data(); }

    [[nodiscard]] constexpr Matrix<T, Cols, Rows> transposed() const noexcept {
        Matrix<T, Cols, Rows> t{};
        for (std::size_t r = 0; r < Rows; ++r) {
            for (std::size_t c = 0; c < Cols; ++c) {
                t(c, r) = (*this)(r, c);
            }
        }
        return t;
    }

    constexpr Matrix& operator+=(const Matrix& o) noexcept {
        for (std::size_t i = 0; i < Rows * Cols; ++i) {
            data_[i] += o.data_[i];
        }
        return *this;
    }
    constexpr Matrix& operator-=(const Matrix& o) noexcept {
        for (std::size_t i = 0; i < Rows * Cols; ++i) {
            data_[i] -= o.data_[i];
        }
        return *this;
    }
    constexpr Matrix& operator*=(T s) noexcept {
        for (T& v : data_) {
            v *= s;
        }
        return *this;
    }

    friend constexpr Matrix operator+(Matrix a, const Matrix& b) noexcept { return a += b; }
    friend constexpr Matrix operator-(Matrix a, const Matrix& b) noexcept { return a -= b; }
    friend constexpr Matrix operator*(Matrix a, T s) noexcept { return a *= s; }
    friend constexpr Matrix operator*(T s, Matrix a) noexcept { return a *= s; }
    friend constexpr bool operator==(const Matrix&, const Matrix&) noexcept = default;

    template <std::size_t K>
    [[nodiscard]] friend constexpr Matrix<T, Rows, K> operator*(const Matrix& a, const Matrix<T, Cols, K>& b) noexcept {
        Matrix<T, Rows, K> out{};
        for (std::size_t r = 0; r < Rows; ++r) {
            for (std::size_t k = 0; k < Cols; ++k) {
                const T av = a(r, k);
                for (std::size_t c = 0; c < K; ++c) {
                    out(r, c) += av * b(k, c);
                }
            }
        }
        return out;
    }

    [[nodiscard]] constexpr T trace() const noexcept
        requires(Rows == Cols)
    {
        T s{};
        for (std::size_t i = 0; i < Rows; ++i) {
            s += (*this)(i, i);
        }
        return s;
    }

    /// Symmetrise in place: (A + A^T) / 2. Keeps Kalman covariances PSD-stable.
    constexpr void symmetrize() noexcept
        requires(Rows == Cols)
    {
        for (std::size_t r = 0; r < Rows; ++r) {
            for (std::size_t c = r + 1; c < Cols; ++c) {
                const T m = ((*this)(r, c) + (*this)(c, r)) * T{0.5};
                (*this)(r, c) = m;
                (*this)(c, r) = m;
            }
        }
    }

private:
    std::array<T, Rows * Cols> data_{};
};

template <typename T, std::size_t N>
using Vector = Matrix<T, N, 1>;

using Mat3f = Matrix<float, 3, 3>;
using Mat3d = Matrix<double, 3, 3>;
using Vec3d = Vector<double, 3>;

/// Solves A x = b by Gaussian elimination with partial pivoting.
/// Returns false if A is singular (|pivot| <= epsilon). constexpr/noexcept.
template <typename T, std::size_t N, std::size_t M>
[[nodiscard]] constexpr bool solveLinear(Matrix<T, N, N> a, Matrix<T, N, M> b, Matrix<T, N, M>& x,
                                         T epsilon = T{1e-12}) noexcept {
    for (std::size_t col = 0; col < N; ++col) {
        std::size_t pivot = col;
        T best = detail::constexprAbs(a(col, col));
        for (std::size_t r = col + 1; r < N; ++r) {
            const T v = detail::constexprAbs(a(r, col));
            if (v > best) {
                best = v;
                pivot = r;
            }
        }
        if (best <= epsilon) {
            return false;
        }
        if (pivot != col) {
            for (std::size_t c = 0; c < N; ++c) {
                const T t = a(col, c);
                a(col, c) = a(pivot, c);
                a(pivot, c) = t;
            }
            for (std::size_t c = 0; c < M; ++c) {
                const T t = b(col, c);
                b(col, c) = b(pivot, c);
                b(pivot, c) = t;
            }
        }
        const T inv = T{1} / a(col, col);
        for (std::size_t r = col + 1; r < N; ++r) {
            const T f = a(r, col) * inv;
            if (f == T{0}) {
                continue;
            }
            for (std::size_t c = col; c < N; ++c) {
                a(r, c) -= f * a(col, c);
            }
            for (std::size_t c = 0; c < M; ++c) {
                b(r, c) -= f * b(col, c);
            }
        }
    }
    for (std::size_t i = N; i-- > 0;) {
        for (std::size_t c = 0; c < M; ++c) {
            T s = b(i, c);
            for (std::size_t k = i + 1; k < N; ++k) {
                s -= a(i, k) * x(k, c);
            }
            x(i, c) = s / a(i, i);
        }
    }
    return true;
}

/// Matrix inverse via solveLinear(A, I). Returns false if singular.
template <typename T, std::size_t N>
[[nodiscard]] constexpr bool invert(const Matrix<T, N, N>& a, Matrix<T, N, N>& out, T epsilon = T{1e-12}) noexcept {
    return solveLinear(a, Matrix<T, N, N>::identity(), out, epsilon);
}

/// Closed-form 3x3 determinant.
template <typename T>
[[nodiscard]] constexpr T determinant(const Matrix<T, 3, 3>& m) noexcept {
    return m(0, 0) * (m(1, 1) * m(2, 2) - m(1, 2) * m(2, 1)) -
           m(0, 1) * (m(1, 0) * m(2, 2) - m(1, 2) * m(2, 0)) +
           m(0, 2) * (m(1, 0) * m(2, 1) - m(1, 1) * m(2, 0));
}

} // namespace pmvision
