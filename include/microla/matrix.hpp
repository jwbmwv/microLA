// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file matrix.hpp
/// @brief Generic matrix class Mat<T,R,C> with full operator support
/// @details This header provides the template-based matrix class with comprehensive
///          operator support, SIMD optimizations (CMSIS-DSP, NEON, MVE), and specialized
///          functionality for embedded systems and real-time applications.

#pragma once

#ifndef MICROLA_MATRIX_HPP
#define MICROLA_MATRIX_HPP

#include "constants.hpp"          // Ensure constants are included for mathematical operations
#include "compiler_features.hpp"  // Ensure compiler-specific optimizations are included
#include "vector.hpp"
#include "high_precision.hpp"

#include <microutil/range.hpp>
#include <array>
#include <cstdint>
#include <cmath>
#include <initializer_list>
#include <cassert>
#include <type_traits>
#include "simd_helpers.hpp"
#include <algorithm>
// tuple, optional, variant, and stdexcept are used by decomposition and
// inversion APIs. On deeply embedded targets (MICROLA_EMBEDDED with a
// non-hosted stdlib) these may not be available; guard them so the core
// arithmetic surface compiles without them. The guarded APIs are excluded
// via the MICROLA_NO_EXCEPTIONS / MICROLA_HAS_DYNAMIC_ALLOC gates below.
#if !defined(MICROLA_EMBEDDED)
#include <bit>
#include <stdexcept>
#include <tuple>
#include <optional>
#include <variant>
#endif
#if MICROLA_HAS_DYNAMIC_ALLOC
#include <vector>
#endif

// SIMD support
#ifdef CONFIG_MICROLA_NEON
#include <arm_neon.h>
#endif

#ifdef CONFIG_MICROLA_CMSIS
#include <arm_math.h>
#endif

#ifdef CONFIG_MICROLA_RISCV
#include <riscv_vector.h>
#endif

namespace microla
{

// Forward declarations
/// @brief Fixed-size vector used by matrix/vector operations.
/// @tparam T Vector storage element type.
/// @tparam N Number of vector elements.
template<typename T, std::size_t N>
class Vec;

}  // namespace microla

namespace microla
{

// Forward declarations
template<typename T, std::size_t R, std::size_t C>
class Mat;

namespace detail
{
#ifndef MICROLA_EMBEDDED
/// @brief Jacobi scratch buffers shared by a matrix and its transpose.
/// @tparam T Element type.
/// @tparam Long Larger matrix dimension.
/// @tparam Short Smaller matrix dimension.
template<typename T, std::size_t Long, std::size_t Short>
struct JacobiStorage
{
    Mat<T, Long, Short>  work;
    std::array<T, Short> magnitudes;
    std::array<T, Long>  candidate;
};
#endif

template<typename T, std::size_t N>
class RightSolver;
}  // namespace detail

/// \brief Type traits for Mat class
/// \tparam T Scalar type
/// \tparam R Number of rows
/// \tparam C Number of columns
template<typename T, std::size_t R, std::size_t C>
struct mat_traits  // NOLINT(readability-identifier-naming)
{
    using scalar_type                              = T;
    using matrix_type                              = Mat<T, R, C>;
    static constexpr std::size_t rows              = R;
    static constexpr std::size_t cols              = C;
    static constexpr std::size_t size              = R * C;
    static constexpr std::size_t byte_size         = sizeof(T) * R * C;
    static constexpr bool        is_square         = (R == C);
    static constexpr bool        is_floating_point = std::is_floating_point_v<T>;
    static constexpr bool        is_integral       = std::is_integral_v<T>;
};

// ============================================================================
// Identity Matrix Helper
// ============================================================================

/// @brief Helper struct for creating identity matrices (forward declaration)
/// @tparam T Matrix element type.
/// @tparam R Number of rows, equal to C for identity construction.
/// @tparam C Number of columns.
/// @tparam Enable Reserved customization parameter, normally void.
template<typename T, std::size_t R, std::size_t C, typename Enable>
struct IdentityHelper;

/// @brief Generic matrix class template with fixed dimensions at compile time
/// @tparam T The element type (e.g., float, double, int)
/// @tparam R The number of rows
/// @tparam C The number of columns
/// @details This class provides a comprehensive matrix implementation with support for
///          arithmetic operations, transformations, decompositions, and specialized methods
///          for embedded systems and real-time applications. All dimensions are fixed at
///          compile time for optimal performance and memory layout. Includes SIMD optimizations
///          for ARM NEON/MVE and CMSIS-DSP when enabled.
template<typename T = float, std::size_t R = 4, std::size_t C = 4>
class Mat
{
public:
    enum class InverseError
    {
        Singular,
        IllConditioned
    };

    enum class EigenError
    {
        InvalidOutputBuffer,
        NotConverged
    };

    /// @brief Raw data storage for matrix elements in row-major order
    /// @details Aligned to 16 bytes for SIMD performance
    alignas(T) alignas(MICROLA_DATA_ALIGNMENT) T data[R * C] = {};

    /// @brief Number of rows (compile-time)
    /// @return Compile-time row count R.
    static constexpr auto rows() noexcept -> std::size_t { return R; }

    /// @brief Number of columns (compile-time)
    /// @return Compile-time column count C.
    static constexpr auto cols() noexcept -> std::size_t { return C; }

    /// @brief Pointer to underlying storage.
    /// @return Pointer to first element in row-major order.
    [[nodiscard]] auto data_ptr() noexcept -> T* { return data; }

    /// @brief Pointer to underlying storage (const).
    /// @return Const pointer to the first element in row-major order.
    [[nodiscard]] auto data_ptr() const noexcept -> const T* { return data; }

    /// @brief Default constructor - constexpr-trivial to allow compile-time use
    /// @details The `data` member is default-initialized at declaration, so the
    ///          default constructor is safe to be a constexpr trivial default.
    constexpr Mat() noexcept = default;

    /// @brief Copy constructor (default for fixed-size arrays).
    /// @param other Matrix whose elements are copied.
    constexpr Mat(const Mat& other) noexcept = default;

    /// @brief Move constructor (default for fixed-size arrays).
    /// @param other Matrix whose fixed-size element storage is moved.
    constexpr Mat(Mat&& other) noexcept = default;

    /// @brief Copy assignment operator.
    /// @param other Matrix whose elements replace this matrix.
    /// @return Reference to this matrix.
    constexpr auto operator=(const Mat& other) noexcept -> Mat& = default;

    /// @brief Move assignment operator (default for fixed-size arrays).
    /// @param other Matrix whose fixed-size element storage replaces this matrix.
    /// @return Reference to this matrix.
    constexpr auto operator=(Mat&& other) noexcept -> Mat& = default;

    /// @brief Destructor (defaulted to satisfy rule-of-five checkers).
    ~Mat() noexcept = default;

    /// @brief Variadic constexpr constructor to allow direct compile-time initialization
    ///        with a list of R*C values (enables Mat<T,R,C>{v0, v1, ...} in constexpr).
    /// @tparam U Types of the R * C input values, convertible to T.
    /// @param vals Matrix elements in row-major order.
    template<typename... U>
        requires(sizeof...(U) == (R * C))
    constexpr Mat(U... vals) noexcept : data{static_cast<T>(vals)...}
    {
    }

    /// @brief Constructs a matrix from an initializer list
    /// @param init Initializer list containing matrix elements in row-major order
    /// @throws Assertion failure if init.size() != R * C
    /// @details Elements should be provided in row-major order. Example:
    ///          Mat<float, 2, 2> m = {1.0f, 2.0f, 3.0f, 4.0f};
    constexpr Mat(std::initializer_list<T> init)
    {
        assert(init.size() == R * C);
        std::copy(init.begin(), init.end(), data);
    }

    /// @brief Constructs a matrix from nested initializer lists (rows)
    /// @param rows Nested initializer list where each inner list is a row
    /// @throws Assertion failure if rows.size() != R or any row.size() != C
    constexpr Mat(std::initializer_list<std::initializer_list<T>> rows)
    {
        assert(rows.size() == R);
        std::size_t i = 0;
        for (const auto& row : rows)
        {
            assert(row.size() == C);
            std::size_t j = 0;
            for (const T& val : row)
            {
                data[i * C + j] = val;
                ++j;
            }
            ++i;
        }
    }

    /// @brief Creates an identity matrix
    /// @return Identity matrix with 1s on the diagonal and 0s elsewhere
    /// @details Only available for square matrices (R == C). This is a constexpr function
    ///          allowing compile-time generation of identity matrices for all sizes.
    /// @note Static assertion will fail if called on non-square matrix types
    static constexpr auto identity() -> Mat { return IdentityHelper<T, R, C, void>::create(); }

    /// @brief Returns a reference to a cached identity matrix
    /// @return Const reference to a statically cached identity matrix
    /// @details Provides optimal performance for runtime identity matrix access by returning
    ///          a reference to a pre-computed cached instance. Use this in performance-critical
    ///          code where identity matrices are accessed frequently. The cached instance is
    ///          initialized once and reused across all calls.
    /// @note Only available for square matrices (R == C)
    static auto identity_cached() -> const Mat&
    {
        static const Mat cached = IdentityHelper<T, R, C, void>::create();
        return cached;
    }

    /// @brief Creates a zero matrix
    /// @return Matrix with all elements set to zero
    /// @details Creates a matrix where all elements are initialized to T(0).
    ///          This is a constexpr function for compile-time initialization.
    static constexpr auto zero() -> Mat
    {
        Mat result;
        if constexpr (std::is_same_v<T, float>)
        {
            if (!std::is_constant_evaluated())
            {
                microla::simd::fill_float(result.data, R * C, static_cast<float>(0));
                return result;
            }
        }
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = T(0);
        }
        return result;
    }

    /// @brief Creates a matrix with all elements set to one
    /// @return Matrix with all elements set to T(1)
    /// @details Creates a matrix where all elements are initialized to T(1).
    ///          This is a constexpr function for compile-time initialization.
    static constexpr auto ones() -> Mat
    {
        Mat result;
        if constexpr (std::is_same_v<T, float>)
        {
            if (!std::is_constant_evaluated())
            {
                microla::simd::fill_float(result.data, R * C, static_cast<float>(1));
                return result;
            }
        }
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = T(1);
        }
        return result;
    }

    /// @brief Creates a diagonal matrix from a vector
    /// @tparam N Vector dimension, required to equal R and C.
    /// @param diag The diagonal elements as a Vec<T, N> where N = min(R, C)
    /// @return Matrix with diagonal elements from the vector, zeros elsewhere
    /// @details Only available for square matrices (R == C).
    template<std::size_t N>
    static auto diagonal(const Vec<T, N>& diag) -> Mat
    {
        static_assert(R == C, "diagonal() is only available for square matrices");
        static_assert(N == R, "Vector size must match matrix dimension");
        Mat result = zero();
        for (std::size_t i = 0; i < N; ++i)
        {
            result(i, i) = diag[i];
        }
        return result;
    }

    /// @brief Subscript operator for row access (non-const)
    /// @param row The row index (0-based)
    /// @return Pointer to the first element of the specified row
    /// @details Allows accessing matrix elements using m[i][j] syntax
    [[nodiscard]] auto operator[](std::size_t row) noexcept -> T* { return &data[row * C]; }

    /// @brief Subscript operator for row access (const)
    /// @param row The row index (0-based)
    /// @return Const pointer to the first element of the specified row
    /// @details Allows accessing matrix elements using m[i][j] syntax on const matrices
    [[nodiscard]] auto operator[](std::size_t row) const noexcept -> const T* { return &data[row * C]; }

    /// @brief Function call operator for element access (non-const)
    /// @param row The row index (0-based)
    /// @param col The column index (0-based)
    /// @return Reference to the element at (row, col)
    /// @details Allows accessing matrix elements using m(i, j) syntax
    [[nodiscard]] constexpr auto operator()(std::size_t row, std::size_t col) noexcept -> T&
    {
        return data[row * C + col];
    }

    /// @brief Function call operator for element access (const)
    /// @param row The row index (0-based)
    /// @param col The column index (0-based)
    /// @return Const reference to the element at (row, col)
    /// @details Allows accessing matrix elements using m(i, j) syntax on const matrices
    [[nodiscard]] constexpr auto operator()(std::size_t row, std::size_t col) const noexcept -> const T&
    {
        return data[row * C + col];
    }

    /// @brief Extract a submatrix block
    /// @tparam BR Number of rows in the block
    /// @tparam BC Number of columns in the block
    /// @param start_row Starting row index (0-based)
    /// @param start_col Starting column index (0-based)
    /// @return New matrix containing the extracted block
    /// @details Extracts a BR×BC submatrix starting at (start_row, start_col).
    ///          This creates a copy of the block data.
    /// @note Compile-time assertion ensures the block fits within matrix bounds
    template<std::size_t BR, std::size_t BC>
    [[nodiscard]] auto block(std::size_t start_row, std::size_t start_col) const -> Mat<T, BR, BC>
    {
        assert(microutil::range_within(start_row, BR, R) && "Block exceeds matrix row bounds");
        assert(microutil::range_within(start_col, BC, C) && "Block exceeds matrix column bounds");

        Mat<T, BR, BC> result;
        if constexpr (std::is_same_v<T, float>)
        {
            for (std::size_t i = 0; i < BR; ++i)
            {
                const auto* src_row = data + ((start_row + i) * C + start_col);
                auto*       dst_row = result.data + (i * BC);
                microla::simd::copy_n_float(src_row, dst_row, BC);
            }
            return result;
        }

        for (std::size_t i = 0; i < BR; ++i)
        {
            for (std::size_t j = 0; j < BC; ++j)
            {
                result(i, j) = (*this)(start_row + i, start_col + j);
            }
        }
        return result;
    }

    /// @brief Set a submatrix block
    /// @tparam BR Number of rows in the block
    /// @tparam BC Number of columns in the block
    /// @param start_row Starting row index (0-based)
    /// @param start_col Starting column index (0-based)
    /// @param block_data Matrix containing data to insert
    /// @details Copies BR×BC elements from block_data into this matrix starting at (start_row, start_col)
    /// @note Compile-time assertion ensures the block fits within matrix bounds
    template<std::size_t BR, std::size_t BC>
    void set_block(std::size_t start_row, std::size_t start_col, const Mat<T, BR, BC>& block_data)
    {
        assert(microutil::range_within(start_row, BR, R) && "Block exceeds matrix row bounds");
        assert(microutil::range_within(start_col, BC, C) && "Block exceeds matrix column bounds");

        if constexpr (std::is_same_v<T, float>)
        {
            for (std::size_t i = 0; i < BR; ++i)
            {
                const auto* src_row = block_data.data + (i * BC);
                auto*       dst_row = data + ((start_row + i) * C + start_col);
                microla::simd::copy_n_float(src_row, dst_row, BC);
            }
            return;
        }

        for (std::size_t i = 0; i < BR; ++i)
        {
            for (std::size_t j = 0; j < BC; ++j)
            {
                (*this)(start_row + i, start_col + j) = block_data(i, j);
            }
        }
    }

    /// @brief Get a single row as a vector
    /// @param row_idx Row index (0-based)
    /// @return Row vector containing the row elements
    /// @details Extracts row_idx as a 1×C row vector (or Vec<T,C> if appropriate)
    [[nodiscard]] auto row(std::size_t row_idx) const -> Mat<T, 1, C>
    {
        assert(row_idx < R && "Row index out of bounds");
        Mat<T, 1, C> result;
        if constexpr (std::is_same_v<T, float>)
        {
            const auto* src_row = data + (row_idx * C);
            auto*       dst_row = result.data;
            microla::simd::copy_n_float(src_row, dst_row, C);
            return result;
        }

        for (std::size_t j = 0; j < C; ++j)
        {
            result(0, j) = (*this)(row_idx, j);
        }
        return result;
    }

    /// @brief Get a single column as a vector
    /// @param col_idx Column index (0-based)
    /// @return Column vector containing the column elements
    /// @details Extracts col_idx as an R×1 column vector
    [[nodiscard]] auto col(std::size_t col_idx) const -> Mat<T, R, 1>
    {
        assert(col_idx < C && "Column index out of bounds");
        Mat<T, R, 1> result;
        if constexpr (std::is_same_v<T, float>)
        {
            /* cppcheck-suppress invalidPointerCast */
            const auto* src = data;
            /* cppcheck-suppress invalidPointerCast */
            auto* dst = result.data;
            microla::simd::gather_strided_float(src, col_idx, C, dst, R);
            return result;
        }

        for (std::size_t i = 0; i < R; ++i)
        {
            result(i, 0) = (*this)(i, col_idx);
        }
        return result;
    }

    /// @brief Set a single row from a vector
    /// @param row_idx Row index (0-based)
    /// @param row_data Row vector containing data to insert
    /// @details Copies C elements from row_data into row row_idx
    void set_row(std::size_t row_idx, const Mat<T, 1, C>& row_data)
    {
        assert(row_idx < R && "Row index out of bounds");
        if constexpr (std::is_same_v<T, float>)
        {
            /* cppcheck-suppress invalidPointerCast */
            const auto* src = row_data.data;
            /* cppcheck-suppress invalidPointerCast */
            auto* dst = data + row_idx * C;
            microla::simd::copy_n_float(src, dst, C);
            return;
        }

        for (std::size_t j = 0; j < C; ++j)
        {
            (*this)(row_idx, j) = row_data(0, j);
        }
    }

    /// @brief Set a single column from a vector
    /// @param col_idx Column index (0-based)
    /// @param col_data Column vector containing data to insert
    /// @details Copies R elements from col_data into column col_idx
    void set_col(std::size_t col_idx, const Mat<T, R, 1>& col_data)
    {
        assert(col_idx < C && "Column index out of bounds");
        if constexpr (std::is_same_v<T, float>)
        {
            const auto* src = col_data.data;
            auto*       dst = data;
            microla::simd::scatter_strided_float(src, dst, col_idx, C, R);
            return;
        }

        for (std::size_t i = 0; i < R; ++i)
        {
            (*this)(i, col_idx) = col_data(i, 0);
        }
    }

    /// @brief Computes the determinant of the matrix
    /// @return The determinant value
    /// @details Implements analytical formulas for 2x2 and 3x3 matrices for performance.
    ///          For larger matrices, uses LU decomposition.
    ///          Only available for square matrices (R == C).
    [[nodiscard]] auto determinant() const -> T
    {
        static_assert(R == C, "Determinant is only defined for square matrices.");

        if constexpr (R == 1)
        {
            return data[0];
        }
        else if constexpr (R == 2)
        {
            return data[0] * data[3] - data[1] * data[2];
        }
        else if constexpr (R == 3)
        {
            return data[0] * (data[4] * data[8] - data[5] * data[7]) -
                   data[1] * (data[3] * data[8] - data[5] * data[6]) +
                   data[2] * (data[3] * data[7] - data[4] * data[6]);
        }
        else if constexpr (std::is_integral_v<T>)
        {
            using Work = std::conditional_t<(sizeof(T) < sizeof(std::int64_t)), std::int64_t, T>;
            std::array<Work, R * C> work{};
            for (std::size_t index = 0; index < R * C; ++index)
            {
                work[index] = static_cast<Work>(data[index]);
            }
            Work previous_pivot = Work(1);
            bool negative       = false;
            for (std::size_t column = 0; column + 1 < C; ++column)
            {
                std::size_t pivot_row = column;
                while (pivot_row < R && work[pivot_row * C + column] == Work(0))
                {
                    ++pivot_row;
                }
                if (pivot_row == R)
                {
                    return T(0);
                }
                if (pivot_row != column)
                {
                    for (std::size_t index = 0; index < C; ++index)
                    {
                        std::swap(work[column * C + index], work[pivot_row * C + index]);
                    }
                    negative = !negative;
                }
                const Work pivot = work[column * C + column];
                for (std::size_t row = column + 1; row < R; ++row)
                {
                    for (std::size_t index = column + 1; index < C; ++index)
                    {
                        work[row * C + index] =
                            (work[row * C + index] * pivot - work[row * C + column] * work[column * C + index]) /
                            previous_pivot;
                    }
                    work[row * C + column] = Work(0);
                }
                previous_pivot = pivot;
            }
            return static_cast<T>(negative ? -work.back() : work.back());
        }
        else
        {
            // Generic determinant using LU decomposition
            // det(A) = det(P) * det(L) * det(U) = det(P) * det(U)
            // det(L) = 1 (unit lower triangular), det(U) = product of diagonal
            Mat temp = *this;
            T   det  = T(1);

            for (std::size_t i = 0; i < R; ++i)
            {
                // Find pivot
                std::size_t pivot   = i;
                T           max_val = std::abs(temp(i, i));
                for (std::size_t k = i + 1; k < R; ++k)
                {
                    T abs_val = std::abs(temp(k, i));
                    if (abs_val > max_val)
                    {
                        max_val = abs_val;
                        pivot   = k;
                    }
                }

                if (max_val == T(0))
                {
                    return T(0);  // Singular matrix
                }

                // Swap rows if needed
                if (pivot != i)
                {
                    for (std::size_t j = 0; j < C; ++j)
                    {
                        std::swap(temp(i, j), temp(pivot, j));
                    }
                    det = -det;  // Row swap changes sign
                }

                // Multiply determinant by pivot
                det *= temp(i, i);

                // Eliminate column below pivot
                for (std::size_t k = i + 1; k < R; ++k)
                {
                    T factor = temp(k, i) / temp(i, i);
                    for (std::size_t j = i; j < C; ++j)
                    {
                        temp(k, j) -= factor * temp(i, j);
                    }
                }
            }

            return det;
        }
    }

    /// @brief Compute a non-throwing inverse into caller-owned storage.
    /// @param out Destination for the inverse; may alias this matrix and may be modified on failure.
    /// @return Whether inversion succeeded.
    /// @retval true An inverse was written to out.
    /// @retval false The input or computed inverse is invalid or a pivot is singular.
    /// @details Floating-point matrices use scaled, pivoted LU and solve X * A = I.
    ///          Only available for square matrices (R == C).
    [[nodiscard]] auto inverse(Mat& out) const noexcept -> bool
    {
        static_assert(R == C, "Inverse is only defined for square matrices.");
        // Warn if matrix size may cause stack overflow
        static_assert(R * C * sizeof(T) < 16384,
                      "Large matrix inverse may overflow embedded stack - consider dynamic allocation");

        if constexpr (std::is_floating_point_v<T>)
        {
            detail::RightSolver<T, R> solver;
            if (!solver.factor(*this))
            {
                return false;
            }
            out = identity();
            return solver.solve_right(out);
        }

        // Preserve the existing integral arithmetic paths.
        if (&out == this)
        {
            const Mat source = *this;
            return source.inverse(out);
        }

        // Fast paths for small matrices
        if constexpr (R == 2)
        {
            T det = data[0] * data[3] - data[1] * data[2];
            if (det == T(0)) [[unlikely]]
            {
                return false;
            }
            out(0, 0) = data[3] / det;
            out(0, 1) = -data[1] / det;
            out(1, 0) = -data[2] / det;
            out(1, 1) = data[0] / det;
            return out.is_finite();
        }
        else if constexpr (R == 3)
        {
            T det = data[0] * (data[4] * data[8] - data[5] * data[7]) -
                    data[1] * (data[3] * data[8] - data[5] * data[6]) +
                    data[2] * (data[3] * data[7] - data[4] * data[6]);
            if (det == T(0)) [[unlikely]]
            {
                return false;
            }
            // Compute adjugate and divide by determinant
            out(0, 0) = (data[4] * data[8] - data[5] * data[7]) / det;
            out(0, 1) = (data[2] * data[7] - data[1] * data[8]) / det;
            out(0, 2) = (data[1] * data[5] - data[2] * data[4]) / det;
            out(1, 0) = (data[5] * data[6] - data[3] * data[8]) / det;
            out(1, 1) = (data[0] * data[8] - data[2] * data[6]) / det;
            out(1, 2) = (data[2] * data[3] - data[0] * data[5]) / det;
            out(2, 0) = (data[3] * data[7] - data[4] * data[6]) / det;
            out(2, 1) = (data[1] * data[6] - data[0] * data[7]) / det;
            out(2, 2) = (data[0] * data[4] - data[1] * data[3]) / det;
            return out.is_finite();
        }
        else if constexpr (R == 4)
        {
            // Analytical inverse for 4x4 matrices using cofactor expansion
            // This is 2-3× faster than Gauss-Jordan elimination (~200 cycles saved)
            // Uses adjugate method: inv(A) = adj(A) / det(A)

            // Compute 2×2 subdeterminants (used multiple times in cofactor calculation)
            T s0 = data[0] * data[5] - data[4] * data[1];
            T s1 = data[0] * data[6] - data[4] * data[2];
            T s2 = data[0] * data[7] - data[4] * data[3];
            T s3 = data[1] * data[6] - data[5] * data[2];
            T s4 = data[1] * data[7] - data[5] * data[3];
            T s5 = data[2] * data[7] - data[6] * data[3];

            T c0 = data[10] * data[15] - data[14] * data[11];
            T c1 = data[9] * data[15] - data[13] * data[11];
            T c2 = data[9] * data[14] - data[13] * data[10];
            T c3 = data[8] * data[15] - data[12] * data[11];
            T c4 = data[8] * data[14] - data[12] * data[10];
            T c5 = data[8] * data[13] - data[12] * data[9];

            // Compute determinant using cofactor expansion
            T det = s0 * c0 - s1 * c1 + s2 * c2 + s3 * c3 - s4 * c4 + s5 * c5;

            if (det == T(0)) [[unlikely]]
            {
                return false;
            }

            T inv_det = T(1) / det;

            // Compute adjugate matrix (transpose of cofactor matrix) and scale by 1/det
            out(0, 0) = (data[5] * c0 - data[6] * c1 + data[7] * c2) * inv_det;
            out(0, 1) = (-data[1] * c0 + data[2] * c1 - data[3] * c2) * inv_det;
            out(0, 2) = (data[13] * s5 - data[14] * s4 + data[15] * s3) * inv_det;
            out(0, 3) = (-data[9] * s5 + data[10] * s4 - data[11] * s3) * inv_det;

            out(1, 0) = (-data[4] * c0 + data[6] * c3 - data[7] * c4) * inv_det;
            out(1, 1) = (data[0] * c0 - data[2] * c3 + data[3] * c4) * inv_det;
            out(1, 2) = (-data[12] * s5 + data[14] * s2 - data[15] * s1) * inv_det;
            out(1, 3) = (data[8] * s5 - data[10] * s2 + data[11] * s1) * inv_det;

            out(2, 0) = (data[4] * c1 - data[5] * c3 + data[7] * c5) * inv_det;
            out(2, 1) = (-data[0] * c1 + data[1] * c3 - data[3] * c5) * inv_det;
            out(2, 2) = (data[12] * s4 - data[13] * s2 + data[15] * s0) * inv_det;
            out(2, 3) = (-data[8] * s4 + data[9] * s2 - data[11] * s0) * inv_det;

            out(3, 0) = (-data[4] * c2 + data[5] * c4 - data[6] * c5) * inv_det;
            out(3, 1) = (data[0] * c2 - data[1] * c4 + data[2] * c5) * inv_det;
            out(3, 2) = (-data[12] * s3 + data[13] * s1 - data[14] * s0) * inv_det;
            out(3, 3) = (data[8] * s3 - data[9] * s1 + data[10] * s0) * inv_det;

            return out.is_finite();
        }
        else
        {
            // Generic Gauss-Jordan elimination for larger matrices
            // Create augmented matrix [A|I]
            T augmented[R][2 * C];
            for (std::size_t i = 0; i < R; ++i)
            {
                for (std::size_t j = 0; j < C; ++j)
                {
                    augmented[i][j]     = data[i * C + j];
                    augmented[i][j + C] = (i == j) ? T(1) : T(0);
                }
            }

            // Forward elimination with partial pivoting
            for (std::size_t i = 0; i < R; ++i)
            {
                // Find pivot
                std::size_t pivot   = i;
                T           max_val = std::abs(augmented[i][i]);
                for (std::size_t k = i + 1; k < R; ++k)
                {
                    T abs_val = std::abs(augmented[k][i]);
                    if (abs_val > max_val)
                    {
                        max_val = abs_val;
                        pivot   = k;
                    }
                }

                if (max_val == T(0))
                {
                    return false;
                }

                // Swap rows if needed
                if (pivot != i)
                {
                    for (std::size_t j = 0; j < 2 * C; ++j)
                    {
                        std::swap(augmented[i][j], augmented[pivot][j]);
                    }
                }

                // Scale pivot row
                T pivot_val = augmented[i][i];
                for (std::size_t j = 0; j < 2 * C; ++j)
                {
                    augmented[i][j] /= pivot_val;
                }

                // Eliminate column
                for (std::size_t k = 0; k < R; ++k)
                {
                    if (k != i)
                    {
                        T factor = augmented[k][i];
                        for (std::size_t j = 0; j < 2 * C; ++j)
                        {
                            augmented[k][j] -= factor * augmented[i][j];
                        }
                    }
                }
            }

            // Extract result from right half of augmented matrix
            for (std::size_t i = 0; i < R; ++i)
            {
                for (std::size_t j = 0; j < C; ++j)
                {
                    out(i, j) = augmented[i][j + C];
                }
            }
            return out.is_finite();
        }
    }

    /// @brief Solve A x = b with scaled pivoted LU. On failure out is unchanged.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    [[nodiscard]] auto solve(const Vec<T, R>& b, Vec<T, R>& out) const noexcept -> bool
        requires(R == C && std::is_floating_point_v<T>);

    /// @brief Solve A X = B for multiple columns. On failure out is unchanged.
    /// @tparam K Number of right-hand sides.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, R, K>& b, Mat<T, R, K>& out) const noexcept -> bool
        requires(R == C && std::is_floating_point_v<T>);

    /// @brief Computes a scale-aware checked inverse into caller-owned storage.
    /// @param out Destination, assigned only on success; may alias this matrix.
    /// @param threshold Maximum accepted infinity-norm condition estimate; must be at least one.
    /// @return Whether inversion and condition checking succeeded.
    /// @retval true An acceptable inverse was committed to out.
    /// @retval false Inversion failed or the condition/threshold check failed; out is unchanged.
    [[nodiscard]] auto inverse_checked(Mat& out, T threshold = T(1e6)) const noexcept -> bool
    {
        Mat candidate;
        if (!inverse(candidate))
        {
            return false;
        }
        const T condition = scaled_condition_number(candidate);
        if (!std::isfinite(condition) || !(threshold >= T(1)) || condition > threshold)
        {
            return false;
        }
        out = candidate;
        return true;
    }

    /// @brief Computes the inverse of the matrix
    /// @return The inverse matrix
    /// @throws std::runtime_error if the matrix is singular (determinant is zero) when exceptions are enabled
    [[nodiscard]] auto inverse() const -> Mat
    {
        Mat result;
        if (!inverse(result))
        {
#if MICROLA_HAS_EXCEPTIONS
            throw std::runtime_error("Matrix is singular and cannot be inverted.");
#else
            return Mat::zero();
#endif
        }
        return result;
    }

#if !defined(MICROLA_EMBEDDED)
    /// @brief Computes the inverse in a non-throwing way
    /// @return Inverse matrix on success, std::nullopt if singular
    [[nodiscard]] auto try_inverse() const noexcept -> std::optional<Mat>
    {
        Mat result;
        if (!inverse(result))
        {
            return std::nullopt;
        }
        return result;
    }

    /// @brief Computes the inverse with condition number checking
    /// @param threshold Maximum acceptable condition number (default: 1e6)
    /// @return Inverse matrix on success, or an InverseError on failure
    /// @details Checks the infinity-norm condition estimate of the computed inverse.
    [[nodiscard]] auto inverse_checked(T threshold = T(1e6)) const noexcept -> std::variant<Mat, InverseError>
    {
        static_assert(R == C, "Inverse is only defined for square matrices.");

        // Compute inverse
        auto inv_mat = try_inverse();
        if (!inv_mat.has_value())
        {
            return InverseError::Singular;
        }

        const T cond = scaled_condition_number(*inv_mat);

        if (!std::isfinite(cond) || !(threshold >= T(1)) || cond > threshold)
        {
            return InverseError::IllConditioned;
        }

        return *inv_mat;
    }

    /// @brief Computes a checked Moore-Penrose pseudoinverse.
    /// @param out Destination, assigned only on success; may alias this matrix.
    /// @param tolerance Absolute threshold at or below which singular values are discarded; finite and nonnegative.
    /// @param max_iterations Maximum number of Jacobi sweeps.
    /// @return True if the decomposition converged and the result is finite.
    /// @retval true The finite pseudoinverse was committed.
    /// @retval false Invalid input, nonconvergence or overflow left out unchanged.
    [[nodiscard]] auto pseudoinverse_checked(Mat<T, C, R>& out, T tolerance = T(1e-9),
                                             std::size_t max_iterations = 100) const -> bool
    {
        if (!std::isfinite(tolerance) || tolerance < T(0))
        {
            return false;
        }
        bool converged        = false;
        auto [u, singular, v] = svd(max_iterations, T(1e-9), &converged);
        if (!converged)
        {
            return false;
        }

        // Accumulate V[:, k] * U[:, k]^T / sigma directly; S+ is diagonal.
        Mat<T, C, R> candidate;
        for (std::size_t k = 0; k < std::min(R, C); ++k)
        {
            const T sigma = singular(k, k);
            if (!std::isfinite(sigma))
            {
                return false;
            }
            if (sigma <= tolerance)
            {
                continue;
            }
            for (std::size_t i = 0; i < C; ++i)
            {
                const T scaled = v(i, k) / sigma;
                for (std::size_t j = 0; j < R; ++j)
                {
                    candidate(i, j) += scaled * u(j, k);
                }
            }
        }
        if (!candidate.is_finite())
        {
            return false;
        }
        out = candidate;
        return true;
    }

    /// @brief Computes the Moore-Penrose pseudoinverse using SVD.
    /// @param tolerance Absolute threshold for discarding singular values; finite and nonnegative.
    /// @return The pseudoinverse. When exceptions are disabled, returns zero on failure.
    /// @throws std::runtime_error if SVD does not converge or the input or result is invalid.
    /// @note Use pseudoinverse_checked to report failures without exceptions.
    [[nodiscard]] auto pseudoinverse(T tolerance = T(1e-9)) const -> Mat<T, C, R>
    {
        Mat<T, C, R> result;
        if (!pseudoinverse_checked(result, tolerance))
        {
#if MICROLA_HAS_EXCEPTIONS
            throw std::runtime_error("Matrix pseudoinverse failed: invalid input or SVD did not converge.");
#else
            return Mat<T, C, R>::zero();
#endif
        }
        return result;
    }
#endif  // !MICROLA_EMBEDDED

    /// @brief Equality comparison operator
    /// @retval true All entries pass absolute or relative tolerance, or exact comparison for integral T.
    /// @retval false At least one entry comparison fails.
    /// @param other The matrix to compare with
    /// @return true if all elements are equal, false otherwise
    /// @details Performs element-wise comparison of all matrix elements
    [[nodiscard]] constexpr auto operator==(const Mat& other) const noexcept -> bool
    {
        if constexpr (std::is_floating_point_v<T>)
        {
            // Use a tolerant element-wise comparison for floating-point matrices
            const T rel_tol = T(100) * std::numeric_limits<T>::epsilon();
            const T abs_tol = std::numeric_limits<T>::epsilon();
            for (std::size_t i = 0; i < R * C; ++i)
            {
                T a    = data[i];
                T b    = other.data[i];
                T diff = std::abs(a - b);
                if (diff <= abs_tol)
                {
                    continue;
                }
                T max_abs = std::max(std::abs(a), std::abs(b));
                if (!std::isfinite(a) || !std::isfinite(b) || !(diff <= rel_tol * max_abs))
                {
                    return false;
                }
            }
            return true;
        }
        else
        {
            for (std::size_t i = 0; i < R * C; ++i)
            {
                if (data[i] != other.data[i])
                {
                    return false;
                }
            }
            return true;
        }
    }

    /// @brief Matrix inequality operator
    /// @retval true The matrix equality comparison fails.
    /// @retval false The matrix equality comparison succeeds.
    /// @param other The matrix to compare
    /// @return True if matrices are not equal, false otherwise
    /// @details Performs element-wise inequality comparison
    [[nodiscard]] constexpr auto operator!=(const Mat& other) const noexcept -> bool { return !(*this == other); }

    /// @brief Check whether a square matrix is approximately identity.
    /// @tparam RR Row count used by the square-matrix constraint; defaults to R.
    /// @tparam CC Column count used by the square-matrix constraint; defaults to C.
    /// @retval true All entries match identity within epsilon, or exactly for integral T.
    /// @retval false At least one identity-entry comparison fails.
    /// @param epsilon Tolerance for floating-point comparisons.
    /// @return True if diagonal entries are approximately one and off-diagonal entries are approximately zero.
    template<std::size_t RR = R, std::size_t CC = C>
        requires(RR == CC)
    [[nodiscard]] auto is_identity(T epsilon = std::numeric_limits<T>::epsilon() *
                                               static_cast<T>(8)) const noexcept -> bool
    {
        for (std::size_t row = 0; row < R; ++row)
        {
            for (std::size_t col = 0; col < C; ++col)
            {
                const T expected = row == col ? T(1) : T(0);
                if constexpr (std::is_floating_point_v<T>)
                {
                    if (!(std::abs((*this)(row, col) - expected) <= epsilon))
                    {
                        return false;
                    }
                }
                else if ((*this)(row, col) != expected)
                {
                    return false;
                }
            }
        }
        return true;
    }

    /// @brief Check every stored entry for finiteness.
    /// @return Whether every entry is neither infinity nor NaN.
    /// @retval true All entries are finite.
    /// @retval false At least one entry is infinite or NaN.
    [[nodiscard]] auto is_finite() const noexcept -> bool
    {
        for (const auto value : data)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        return true;
    }

    /// @brief Matrix addition operator
    /// @param other The matrix to add
    /// @return A new matrix containing the element-wise sum
    /// @details Performs element-wise addition: result[i][j] = this[i][j] + other[i][j]
    [[nodiscard]] constexpr auto operator+(const Mat& other) const noexcept -> Mat
    {
#ifdef CONFIG_MICROLA_CMSIS
        if constexpr (std::is_same_v<T, float>)
        {
            Mat                     result;
            arm_matrix_instance_f32 src1, src2, dst;
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src1, R, C, const_cast<float*>(data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src2, R, C, const_cast<float*>(other.data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&dst, R, C, result.data);
            arm_mat_add_f32(&src1, &src2, &dst);
            return result;
        }
#endif
        Mat result;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = data[i] + other.data[i];
        }
        return result;
    }

    /// @brief Matrix subtraction operator
    /// @param other The matrix to subtract
    /// @return A new matrix containing the element-wise difference
    /// @details Performs element-wise subtraction: result[i][j] = this[i][j] - other[i][j]
    [[nodiscard]] constexpr auto operator-(const Mat& other) const noexcept -> Mat
    {
#ifdef CONFIG_MICROLA_CMSIS
        if constexpr (std::is_same_v<T, float>)
        {
            Mat                     result;
            arm_matrix_instance_f32 src1, src2, dst;
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src1, R, C, const_cast<float*>(data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src2, R, C, const_cast<float*>(other.data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&dst, R, C, result.data);
            arm_mat_sub_f32(&src1, &src2, &dst);
            return result;
        }
#endif
        Mat result;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = data[i] - other.data[i];
        }
        return result;
    }

    /// @brief Matrix-matrix multiplication operator
    /// @tparam OtherC Number of columns in the other matrix
    /// @param other The matrix to multiply with (must have C rows)
    /// @return A new matrix of dimensions R x OtherC
    /// @details Performs standard matrix multiplication. The number of columns in this
    ///          matrix must equal the number of rows in the other matrix.
    ///          Includes SIMD optimizations for float matrices when available.
    template<std::size_t OtherC>
    [[nodiscard]] auto operator*(const Mat<T, C, OtherC>& other) const -> Mat<T, R, OtherC>
    {
        Mat<T, R, OtherC> result;

#ifdef CONFIG_MICROLA_RISCV
        // SIMD optimization for 4x4 float matrices using RISC-V V extension
        if constexpr (std::is_same_v<T, float> && (R == 4 && C == 4 && OtherC == 4))
        {
            /* cppcheck-suppress invalidPointerCast */
            const float* a = data;
            /* cppcheck-suppress invalidPointerCast */
            const float* b = other.data;
            /* cppcheck-suppress invalidPointerCast */
            float* r  = result.data;
            size_t vl = vsetvl_e32m1(4);

            for (std::size_t i = 0; i < 4; ++i)
            {
                vfloat32m1_t a_row = vle32_v_f32m1(&a[i * 4], vl);
                for (std::size_t j = 0; j < 4; ++j)
                {
                    float        b_col[4] = {b[j], b[4 + j], b[8 + j], b[12 + j]};
                    vfloat32m1_t b_col_v  = vle32_v_f32m1(b_col, vl);
                    vfloat32m1_t prod     = vfmul_vv_f32m1(a_row, b_col_v, vl);
                    vfloat32m1_t sum      = vfredsum_vs_f32m1_f32m1(vundefined_f32m1(), prod,
                                                                    vfmv_s_f_f32m1(vundefined_f32m1(), 0.0f, vl), vl);
                    r[i * 4 + j]          = vfmv_f_s_f32m1_f32(sum);
                }
            }
            return result;
        }
#endif
#ifdef CONFIG_MICROLA_NEON
        // SIMD optimization for 4x4 float matrices (common in graphics)
        if constexpr (std::is_same_v<T, float> && (R == 4 && C == 4 && OtherC == 4))
        {
            /* cppcheck-suppress invalidPointerCast */
            const float* a = data;
            /* cppcheck-suppress invalidPointerCast */
            const float* b = other.data;
            /* cppcheck-suppress invalidPointerCast */
            float* r = result.data;

            for (std::size_t i = 0; i < 4; ++i)
            {
                float32x4_t row = vmulq_n_f32(vld1q_f32(b), a[i * 4]);
                for (std::size_t inner = 1; inner < 4; ++inner)
                {
#if defined(__aarch64__) && defined(__ARM_FEATURE_FMA)
                    row = vfmaq_n_f32(row, vld1q_f32(b + inner * 4), a[i * 4 + inner]);
#else
                    row = vmlaq_n_f32(row, vld1q_f32(b + inner * 4), a[i * 4 + inner]);
#endif
                }
                vst1q_f32(r + i * 4, row);
            }
            return result;
        }
#endif

#ifdef CONFIG_MICROLA_CMSIS
        // Use CMSIS-DSP for matrix multiplication if available
        if constexpr (std::is_same_v<T, float>)
        {
            arm_matrix_instance_f32 src1, src2, dst;
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src1, R, C, const_cast<float*>(data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&src2, C, OtherC, const_cast<float*>(other.data));
            /* cppcheck-suppress invalidPointerCast */
            arm_mat_init_f32(&dst, R, OtherC, result.data);
            arm_mat_mult_f32(&src1, &src2, &dst);
            return result;
        }
#endif

        if constexpr (std::is_same_v<T, float>)
        {
            for (std::size_t row = 0; row < R; ++row)
            {
                for (std::size_t inner = 0; inner < C; ++inner)
                {
                    const float left = data[row * C + inner];
                    for (std::size_t col = 0; col < OtherC; ++col)
                    {
                        result.data[row * OtherC + col] += left * other.data[inner * OtherC + col];
                    }
                }
            }
        }
        else
        {
            // Cache-optimized blocked multiplication for large matrices
            // Use simple loop for small matrices where blocking overhead dominates
            constexpr std::size_t BLOCK_SIZE   = 32;  // Tuned for typical L1 cache (32KB)
            constexpr bool        use_blocking = (R >= BLOCK_SIZE && C >= BLOCK_SIZE && OtherC >= BLOCK_SIZE);

            if constexpr (use_blocking)
            {
                // Initialize result to zero
                for (std::size_t i = 0; i < R * OtherC; ++i)
                {
                    result.data[i] = T(0);
                }

                // Blocked matrix multiplication (ijk order with blocking)
                for (std::size_t ii = 0; ii < R; ii += BLOCK_SIZE)
                {
                    for (std::size_t jj = 0; jj < OtherC; jj += BLOCK_SIZE)
                    {
                        for (std::size_t kk = 0; kk < C; kk += BLOCK_SIZE)
                        {
                            // Compute block bounds
                            std::size_t i_end = (ii + BLOCK_SIZE < R) ? ii + BLOCK_SIZE : R;
                            std::size_t j_end = (jj + BLOCK_SIZE < OtherC) ? jj + BLOCK_SIZE : OtherC;
                            std::size_t k_end = (kk + BLOCK_SIZE < C) ? kk + BLOCK_SIZE : C;

                            // Multiply current block
                            for (std::size_t i = ii; i < i_end; ++i)
                            {
                                for (std::size_t j = jj; j < j_end; ++j)
                                {
                                    T sum = T(0);
                                    for (std::size_t k = kk; k < k_end; ++k)
                                    {
                                        sum += data[i * C + k] * other.data[k * OtherC + j];
                                    }
                                    result.data[i * OtherC + j] += sum;
                                }
                            }
                        }
                    }
                }
            }
            else
            {
                // Simple triple loop for small matrices
                for (std::size_t i = 0; i < R; ++i)
                {
                    for (std::size_t j = 0; j < OtherC; ++j)
                    {
                        result.data[i * OtherC + j] = T(0);
                        for (std::size_t k = 0; k < C; ++k)
                        {
                            result.data[i * OtherC + j] += data[i * C + k] * other.data[k * OtherC + j];
                        }
                    }
                }
            }
        }
        return result;
    }

    /// @brief Scale columns without constructing a diagonal matrix.
    /// @param diagonal Diagonal of the right factor.
    /// @return This matrix times diag(diagonal).
    [[nodiscard]] constexpr auto multiply_diagonal(const Vec<T, C>& diagonal) const noexcept -> Mat
    {
        Mat result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j < C; ++j)
            {
                result(i, j) = (*this)(i, j) * diagonal[j];
            }
        }
        return result;
    }

    /// @brief Scale rows without constructing a diagonal matrix.
    /// @param diagonal Diagonal of the left factor.
    /// @return diag(diagonal) times this matrix.
    [[nodiscard]] constexpr auto left_multiply_diagonal(const Vec<T, R>& diagonal) const noexcept -> Mat
    {
        Mat result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j < C; ++j)
            {
                result(i, j) = diagonal[i] * (*this)(i, j);
            }
        }
        return result;
    }

    /// @brief Form a symmetric row Gram matrix, computing only one triangle.
    /// @return This matrix times its transpose.
    [[nodiscard]] constexpr auto symmetric_product() const noexcept -> Mat<T, R, R>
    {
        Mat<T, R, R> result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j <= i; ++j)
            {
                T sum{};
                for (std::size_t k = 0; k < C; ++k)
                {
                    sum += (*this)(i, k) * (*this)(j, k);
                }
                result(i, j) = sum;
                result(j, i) = sum;
            }
        }
        return result;
    }

    /// @brief Form a weighted symmetric row Gram matrix without a dense diagonal.
    /// @param diagonal Column weights, including signed or zero weights.
    /// @return This matrix times diag(diagonal) times its transpose.
    [[nodiscard]] constexpr auto symmetric_product(const Vec<T, C>& diagonal) const noexcept -> Mat<T, R, R>
    {
        Mat<T, R, R> result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j <= i; ++j)
            {
                T sum{};
                for (std::size_t k = 0; k < C; ++k)
                {
                    sum += ((*this)(i, k) * diagonal[k]) * (*this)(j, k);
                }
                result(i, j) = sum;
                result(j, i) = sum;
            }
        }
        return result;
    }

    /// @brief Multiply by the transpose of another matrix without storing that transpose.
    /// @tparam K Number of rows in the right operand.
    /// @param other Matrix whose rows form the right-hand columns.
    /// @return This matrix times the transpose of other.
    template<std::size_t K>
    [[nodiscard]] constexpr auto multiply_transpose(const Mat<T, K, C>& other) const noexcept -> Mat<T, R, K>
    {
        Mat<T, R, K> result;
        for (std::size_t row = 0; row < R; ++row)
        {
            for (std::size_t col = 0; col < K; ++col)
            {
                T sum{};
                for (std::size_t inner = 0; inner < C; ++inner)
                {
                    sum += data[row * C + inner] * other.data[col * C + inner];
                }
                result.data[row * K + col] = sum;
            }
        }
        return result;
    }

    /// @brief Matrix-vector multiplication operator
    /// @tparam VecSize Size of the vector (must equal C)
    /// @param vec The vector to multiply with
    /// @return A new vector of size R
    /// @details Performs matrix-vector multiplication. The matrix must have C columns
    ///          matching the vector size. Includes SIMD optimizations when available.
    template<std::size_t VecSize>
    [[nodiscard]] auto operator*(const Vec<T, VecSize>& vec) const -> Vec<T, R>
    {
        static_assert(C == VecSize, "Matrix-Vector multiplication requires compatible dimensions.");
        Vec<T, R> result;

#ifdef CONFIG_MICROLA_RISCV
        // SIMD optimization for 4x4 float matrix * vec4 using RISC-V V extension
        if constexpr (std::is_same_v<T, float> && (R == 4 && C == 4))
        {
            const float* m       = data;
            const float* v       = vec.data;
            float*       r       = result.data;
            size_t       vl      = vsetvl_e32m1(4);
            vfloat32m1_t vec_val = vle32_v_f32m1(v, vl);

            for (std::size_t i = 0; i < 4; ++i)
            {
                vfloat32m1_t row  = vle32_v_f32m1(&m[i * 4], vl);
                vfloat32m1_t prod = vfmul_vv_f32m1(row, vec_val, vl);
                vfloat32m1_t sum =
                    vfredsum_vs_f32m1_f32m1(vundefined_f32m1(), prod, vfmv_s_f_f32m1(vundefined_f32m1(), 0.0f, vl), vl);
                r[i] = vfmv_f_s_f32m1_f32(sum);
            }
            return result;
        }
        // SIMD optimization for 3x3 float matrix * vec3 using RISC-V V extension
        else if constexpr (std::is_same_v<T, float> && (R == 3 && C == 3))
        {
            const float* m       = data;
            const float* v       = vec.data;
            float*       r       = result.data;
            size_t       vl      = vsetvl_e32m1(3);
            vfloat32m1_t vec_val = vle32_v_f32m1(v, vl);

            for (std::size_t i = 0; i < 3; ++i)
            {
                vfloat32m1_t row  = vle32_v_f32m1(&m[i * 3], vl);
                vfloat32m1_t prod = vfmul_vv_f32m1(row, vec_val, vl);
                vfloat32m1_t sum =
                    vfredsum_vs_f32m1_f32m1(vundefined_f32m1(), prod, vfmv_s_f_f32m1(vundefined_f32m1(), 0.0f, vl), vl);
                r[i] = vfmv_f_s_f32m1_f32(sum);
            }
            return result;
        }
#endif
#ifdef CONFIG_MICROLA_NEON
        // SIMD optimization for 4x4 float matrix * vec4
        if constexpr (std::is_same_v<T, float> && (R == 4 && C == 4))
        {
            const float* m = data;
            const float* v = vec.data;
            float*       r = result.data;

            float32x4_t vec_val = vld1q_f32(v);

            for (std::size_t i = 0; i < 4; ++i)
            {
                float32x4_t row  = vld1q_f32(&m[i * 4]);
                float32x4_t prod = vmulq_f32(row, vec_val);

                // Horizontal sum
                float32x2_t sum = vadd_f32(vget_low_f32(prod), vget_high_f32(prod));
                sum             = vpadd_f32(sum, sum);
                r[i]            = vget_lane_f32(sum, 0);
            }
            return result;
        }
        // SIMD optimization for 3x3 float matrix * vec3
        else if constexpr (std::is_same_v<T, float> && (R == 3 && C == 3))
        {
            const float* m = data;
            const float* v = vec.data;
            float*       r = result.data;

            // Extend vec3 to vec4 with 0 padding
            float       vec_padded[4] = {v[0], v[1], v[2], 0.0f};
            float32x4_t vec_val       = vld1q_f32(vec_padded);

            for (std::size_t i = 0; i < 3; ++i)
            {
                float       row_padded[4] = {m[i * 3], m[i * 3 + 1], m[i * 3 + 2], 0.0f};
                float32x4_t row           = vld1q_f32(row_padded);
                float32x4_t prod          = vmulq_f32(row, vec_val);

                // Horizontal sum
                float32x2_t sum = vadd_f32(vget_low_f32(prod), vget_high_f32(prod));
                sum             = vpadd_f32(sum, sum);
                r[i]            = vget_lane_f32(sum, 0);
            }
            return result;
        }
#endif

#ifdef CONFIG_MICROLA_CMSIS
        // Use CMSIS-DSP for matrix-vector multiplication
        if constexpr (std::is_same_v<T, float>)
        {
            arm_matrix_instance_f32 mat, vec_mat, result_mat;
            arm_mat_init_f32(&mat, R, C, const_cast<float*>(data));
            arm_mat_init_f32(&vec_mat, C, 1, const_cast<float*>(vec.data));
            arm_mat_init_f32(&result_mat, R, 1, result.data);
            arm_mat_mult_f32(&mat, &vec_mat, &result_mat);
            return result;
        }
#endif

        // Generic implementation
        for (std::size_t i = 0; i < R; ++i)
        {
            result[i] = T(0);
            for (std::size_t j = 0; j < C; ++j)
            {
                result[i] += data[i * C + j] * vec[j];
            }
        }
        return result;
    }

    /// @brief Matrix-scalar multiplication operator
    /// @param scalar The scalar value to multiply all elements by
    /// @return A new matrix with all elements multiplied by the scalar
    /// @details Performs element-wise scalar multiplication: result[i][j] = this[i][j] * scalar
    [[nodiscard]] constexpr auto operator*(T scalar) const noexcept -> Mat
    {
#ifdef CONFIG_MICROLA_CMSIS
        if constexpr (std::is_same_v<T, float>)
        {
            Mat                     result;
            arm_matrix_instance_f32 src, dst;
            arm_mat_init_f32(&src, R, C, const_cast<float*>(data));
            arm_mat_init_f32(&dst, R, C, result.data);
            arm_mat_scale_f32(&src, static_cast<float>(scalar), &dst);
            return result;
        }
#endif
        Mat result;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = data[i] * scalar;
        }
        return result;
    }

    /// @brief Compound addition assignment operator
    /// @param other The matrix to add to this matrix
    /// @return Reference to this matrix after addition
    /// @details Performs in-place element-wise addition: this[i][j] += other[i][j]
    constexpr auto operator+=(const Mat& other) noexcept -> Mat&
    {
        for (std::size_t i = 0; i < R * C; ++i)
        {
            data[i] += other.data[i];
        }
        return *this;
    }

    /// @brief Compound subtraction assignment operator
    /// @param other The matrix to subtract from this matrix
    /// @return Reference to this matrix after subtraction
    /// @details Performs in-place element-wise subtraction: this[i][j] -= other[i][j]
    constexpr auto operator-=(const Mat& other) noexcept -> Mat&
    {
        for (std::size_t i = 0; i < R * C; ++i)
        {
            data[i] -= other.data[i];
        }
        return *this;
    }

    /// @brief Compound scalar multiplication assignment operator
    /// @param scalar The scalar value to multiply all elements by
    /// @return Reference to this matrix after multiplication
    /// @details Performs in-place element-wise scalar multiplication: this[i][j] *= scalar
    constexpr auto operator*=(T scalar) noexcept -> Mat&
    {
        for (std::size_t i = 0; i < R * C; ++i)
        {
            data[i] *= scalar;
        }
        return *this;
    }

    /// @brief Scalar division operator
    /// @param scalar The scalar value to divide all elements by
    /// @return A new matrix with all elements divided by the scalar
    /// @details Performs element-wise scalar division: result[i][j] = this[i][j] / scalar
    [[nodiscard]] constexpr auto operator/(T scalar) const noexcept -> Mat
    {
        Mat result;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = data[i] / scalar;
        }
        return result;
    }

    /// @brief Compound scalar division assignment operator
    /// @param scalar The scalar value to divide all elements by
    /// @return Reference to this matrix after division
    /// @details Performs in-place element-wise scalar division: this[i][j] /= scalar
    constexpr auto operator/=(T scalar) noexcept -> Mat&
    {
        for (std::size_t i = 0; i < R * C; ++i)
        {
            data[i] /= scalar;
        }
        return *this;
    }

    /// @brief Computes the transpose of the matrix
    /// @return A new matrix of dimensions C x R that is the transpose of this matrix
    /// @details The transpose swaps rows and columns: result[j][i] = this[i][j]
    [[nodiscard]] constexpr auto transpose() const noexcept -> Mat<T, C, R>
    {
#ifdef CONFIG_MICROLA_CMSIS
        if constexpr (std::is_same_v<T, float>)
        {
            Mat<T, C, R>            result;
            arm_matrix_instance_f32 src, dst;
            arm_mat_init_f32(&src, R, C, const_cast<float*>(data));
            arm_mat_init_f32(&dst, C, R, result.data);
            arm_mat_trans_f32(&src, &dst);
            return result;
        }
#endif
        Mat<T, C, R> result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j < C; ++j)
            {
                result.data[j * R + i] = data[i * C + j];
            }
        }
        return result;
    }

    /// @brief Returns the total number of elements in the matrix
    /// @return The total number of elements (R * C)
    static constexpr auto size() noexcept -> std::size_t { return R * C; }

    /// @brief Returns the number of rows in the matrix
    /// @return The number of rows (R)
    // rows()/cols() helpers are declared earlier to avoid duplication

    /// @brief Creates a 3D rotation matrix around the X-axis
    /// @param angle The rotation angle in radians
    /// @return A 3x3 rotation matrix for rotation around the X-axis
    /// @details Only available for 3x3 matrices. Uses right-hand rule convention.
    ///          In C++26+, this function is constexpr when angle is known at compile-time.
    /// @note Requires R == 3 and C == 3
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation_x(T angle) -> Mat
    {
        static_assert(R == 3 && C == 3, "rotation_x is only defined for 3x3 matrices.");
        Mat result   = identity();
        result(1, 1) = std::cos(angle);
        result(1, 2) = -std::sin(angle);
        result(2, 1) = std::sin(angle);
        result(2, 2) = std::cos(angle);
        return result;
    }

    /// @brief Creates a 3D rotation matrix around the Y-axis
    /// @param angle The rotation angle in radians
    /// @return A 3x3 rotation matrix for rotation around the Y-axis
    /// @details Only available for 3x3 matrices. Uses right-hand rule convention.
    ///          In C++26+, this function is constexpr when angle is known at compile-time.
    /// @note Requires R == 3 and C == 3
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation_y(T angle) -> Mat
    {
        static_assert(R == 3 && C == 3, "rotation_y is only defined for 3x3 matrices.");
        Mat result   = identity();
        result(0, 0) = std::cos(angle);
        result(0, 2) = std::sin(angle);
        result(2, 0) = -std::sin(angle);
        result(2, 2) = std::cos(angle);
        return result;
    }

    /// @brief Creates a 3D rotation matrix around the Z-axis
    /// @param angle The rotation angle in radians
    /// @return A 3x3 rotation matrix for rotation around the Z-axis
    /// @details Only available for 3x3 matrices. Uses right-hand rule convention.
    ///          In C++26+, this function is constexpr when angle is known at compile-time.
    /// @note Requires R == 3 and C == 3
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation_z(T angle) -> Mat
    {
        static_assert(R == 3 && C == 3, "rotation_z is only defined for 3x3 matrices.");
        Mat result   = identity();
        result(0, 0) = std::cos(angle);
        result(0, 1) = -std::sin(angle);
        result(1, 0) = std::sin(angle);
        result(1, 1) = std::cos(angle);
        return result;
    }

    /// @brief Creates a 2D rotation matrix
    /// @param angle The rotation angle in radians
    /// @return A 2x2 rotation matrix
    /// @details Creates a standard 2D rotation matrix using cos and sin.
    ///          Positive angles rotate counter-clockwise.
    ///          In C++26+, this function is constexpr when angle is known at compile-time.
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation(T angle) -> Mat<T, 2, 2>
    {
        Mat<T, 2, 2> result = identity();
        result(0, 0)        = std::cos(angle);
        result(0, 1)        = -std::sin(angle);
        result(1, 0)        = std::sin(angle);
        result(1, 1)        = std::cos(angle);
        return result;
    }

    /// @brief Creates a 3D rotation matrix from axis and angle (Rodrigues' formula)
    /// @param axis The rotation axis (should be normalized)
    /// @param angle The rotation angle in radians
    /// @return A 3x3 rotation matrix
    /// @details Implements Rodrigues' rotation formula for rotation around an arbitrary axis.
    ///          R = I + sin(θ)K + (1-cos(θ))K², where K is the skew-symmetric cross-product matrix.
    ///          In C++26+, this function is constexpr when parameters are known at compile-time.
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation_axis_angle(const Vec<T, 3>& axis, T angle) -> Mat<T, 3, 3>
    {
        static_assert(R == 3 && C == 3, "rotation_axis_angle is only defined for 3x3 matrices.");

        const T c = std::cos(angle);
        const T s = std::sin(angle);
        const T t = T(1) - c;

        // Normalize axis (in case it's not already)
        const Vec<T, 3> a = axis.normalized();

        // Rodrigues' formula
        Mat<T, 3, 3> result;
        result(0, 0) = t * a[0] * a[0] + c;
        result(0, 1) = t * a[0] * a[1] - s * a[2];
        result(0, 2) = t * a[0] * a[2] + s * a[1];

        result(1, 0) = t * a[0] * a[1] + s * a[2];
        result(1, 1) = t * a[1] * a[1] + c;
        result(1, 2) = t * a[1] * a[2] - s * a[0];

        result(2, 0) = t * a[0] * a[2] - s * a[1];
        result(2, 1) = t * a[1] * a[2] + s * a[0];
        result(2, 2) = t * a[2] * a[2] + c;

        return result;
    }

    /// @brief Creates a rotation matrix that rotates from one vector to another
    /// @param from The source vector (should be normalized)
    /// @param to The destination vector (should be normalized)
    /// @return A 3x3 rotation matrix
    /// @details Computes the rotation matrix that transforms the 'from' vector to the 'to' vector.
    ///          Uses the axis-angle approach: axis = from × to, angle = acos(from · to).
    ///          Handles the special cases of parallel and antiparallel vectors.
    ///          In C++26+, this function is constexpr when parameters are known at compile-time.
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto rotation_from_to(const Vec<T, 3>& from,
                                                                      const Vec<T, 3>& to) -> Mat<T, 3, 3>
    {
        static_assert(R == 3 && C == 3, "rotation_from_to is only defined for 3x3 matrices.");

        const Vec<T, 3> v1 = from.normalized();
        const Vec<T, 3> v2 = to.normalized();

        const T dot_product = v1.dot(v2);

        // Check if vectors are parallel (same direction)
        if (dot_product >= T(0.999999))
        {
            return identity();
        }

        // Check if vectors are antiparallel (opposite direction)
        if (dot_product <= T(-0.999999))
        {
            // Find an orthogonal vector to use as rotation axis (180° rotation)
            Vec<T, 3> ortho;
            if (std::abs(v1[0]) < std::abs(v1[1]) && std::abs(v1[0]) < std::abs(v1[2]))
            {
                ortho = Vec<T, 3>(T(1), T(0), T(0));
            }
            else if (std::abs(v1[1]) < std::abs(v1[2]))
            {
                ortho = Vec<T, 3>(T(0), T(1), T(0));
            }
            else
            {
                ortho = Vec<T, 3>(T(0), T(0), T(1));
            }

            const Vec<T, 3> axis = v1.cross(ortho).normalized();
            return rotation_axis_angle(axis, constants::pi<T>());
        }

        // General case: compute rotation axis and angle
        const Vec<T, 3> axis  = v1.cross(v2).normalized();
        const T         angle = std::acos(dot_product);

        return rotation_axis_angle(axis, angle);
    }

    /// @brief Creates a look-at rotation matrix
    /// @param target Nonzero target direction vector (not position)
    /// @param up Nonzero up direction, not parallel to the target
    /// @return A 3x3 rotation matrix
    /// @details Creates a rotation matrix for orienting towards a target with a specified up direction.
    ///          Commonly used in graphics applications for camera orientation.
    ///          Rows form a right-handed basis mapping the target to positive Z and up toward positive Y.
    ///          In C++26+, this function is constexpr when parameters are known at compile-time.
    [[nodiscard]] static MICROLA_CONSTEXPR_TRIG auto look_at(const Vec<T, 3>& target,
                                                             const Vec<T, 3>& up) -> Mat<T, 3, 3>
    {
        static_assert(R == 3 && C == 3, "look_at is only defined for 3x3 matrices.");

        // Forward direction (normalized target)
        const Vec<T, 3> forward = target.normalized();

        // Right vector (perpendicular to forward and up)
        const Vec<T, 3> right = up.normalized().cross(forward).normalized();

        // Recalculate up vector to ensure orthogonality
        const Vec<T, 3> actual_up = forward.cross(right).normalized();

        // Build rotation matrix from orthonormal basis
        Mat<T, 3, 3> result;
        result(0, 0) = right[0];
        result(0, 1) = right[1];
        result(0, 2) = right[2];

        result(1, 0) = actual_up[0];
        result(1, 1) = actual_up[1];
        result(1, 2) = actual_up[2];

        result(2, 0) = forward[0];
        result(2, 1) = forward[1];
        result(2, 2) = forward[2];

        return result;
    }

    /// @brief Computes the trace of the matrix
    /// @return The sum of diagonal elements
    /// @details The trace is the sum of the diagonal elements: sum(M[i][i])
    ///          Only available for square matrices (R == C).
    [[nodiscard]] constexpr auto trace() const noexcept -> T
    {
        static_assert(R == C, "Trace is only defined for square matrices.");
        T sum = T(0);
        for (std::size_t i = 0; i < R; ++i)
        {
            sum += data[i * C + i];
        }
        return sum;
    }

    /// @brief Computes the Frobenius norm of the matrix
    /// @return The Frobenius norm (square root of sum of squared elements)
    /// @details The Frobenius norm is: ||A||_F = sqrt(sum(a_ij^2))
    ///          This is the matrix equivalent of the Euclidean vector norm.
    ///          Useful for measuring matrix "size" and convergence in iterative algorithms.
    ///          In C++26+, this function is constexpr when the matrix is known at compile-time.
    [[nodiscard]] MICROLA_CONSTEXPR_TRIG auto frobenius_norm() const noexcept -> T
    {
        T sum = T(0);
        if constexpr (std::is_same_v<T, float>)
        {
            const auto* src     = data;
            auto        n       = R * C;
            float       acc4[4] = {0.0F, 0.0F, 0.0F, 0.0F};
            std::size_t i       = 0;
            for (; n - i >= 4; i += 4)
            {
                float tmp[4];
                microla::simd::load_padded4(src + i, 4, tmp);
                microla::simd::fma4_accumulate(acc4, tmp, tmp);
            }
            sum = acc4[0] + acc4[1] + acc4[2] + acc4[3];
            for (; i < n; ++i)
            {
                sum += src[i] * src[i];
            }
        }
        else
        {
            for (const T value : data)
            {
                sum += value * value;
            }
        }
        return detail::norm_from_squared(data, sum);
    }

    /// @brief Computes the infinity norm (maximum absolute row sum)
    /// @return The infinity norm ||A||_∞
    /// @details The infinity norm is: ||A||_∞ = max_i(sum_j(|a_ij|))
    ///          This represents the maximum absolute row sum.
    [[nodiscard]] auto norm_inf() const noexcept -> T
    {
        T max_sum = static_cast<T>(0);
        for (std::size_t i = 0; i < R; ++i)
        {
            T row_sum = static_cast<T>(0);
            for (std::size_t j = 0; j < C; ++j)
            {
                row_sum += std::abs((*this)(i, j));
            }
            max_sum = std::max(max_sum, row_sum);
        }
        return max_sum;
    }

    /// @brief Computes the 1-norm (maximum absolute column sum)
    /// @return The 1-norm ||A||_1
    /// @details The 1-norm is: ||A||_1 = max_j(sum_i(|a_ij|))
    ///          This represents the maximum absolute column sum.
    [[nodiscard]] auto norm_1() const noexcept -> T
    {
        T max_sum = static_cast<T>(0);
        for (std::size_t j = 0; j < C; ++j)
        {
            T col_sum = static_cast<T>(0);
            for (std::size_t i = 0; i < R; ++i)
            {
                col_sum += std::abs((*this)(i, j));
            }
            max_sum = std::max(max_sum, col_sum);
        }
        return max_sum;
    }

    /// @brief Alias for norm_inf() - computes the infinity norm
    /// @return The infinity norm ||A||_∞
    [[nodiscard]] auto infinity_norm() const noexcept -> T { return norm_inf(); }

    /// @brief Alias for norm_1() - computes the 1-norm
    /// @return The 1-norm ||A||_1
    [[nodiscard]] auto one_norm() const noexcept -> T { return norm_1(); }

    /// @brief Estimates the condition number using norm_inf
    /// @return The condition number κ(A) = ||A||_∞ * ||A^-1||_∞
    /// @details The condition number measures how sensitive the solution to Ax=b is
    ///          to perturbations in A or b. Values close to 1 indicate well-conditioned
    ///          matrices, while large values indicate ill-conditioned matrices.
    ///          Only available for square matrices (R == C).
    /// @throws std::runtime_error on inversion failure when exceptions are enabled.
    /// @note Without exceptions, inversion failure returns infinity for floating-point types.
    ///       This requires computing the inverse, so it's relatively expensive.
    ///       For large matrices, consider iterative estimation methods.
    [[nodiscard]] auto condition_number() const -> T
    {
        static_assert(R == C, "Condition number is only defined for square matrices.");
#if MICROLA_HAS_EXCEPTIONS
        const Mat a_inv = inverse();
#else
        Mat a_inv;
        if (!inverse(a_inv))
        {
            return std::numeric_limits<T>::has_infinity ? std::numeric_limits<T>::infinity()
                                                        : std::numeric_limits<T>::max();
        }
#endif
        if constexpr (std::is_floating_point_v<T>)
        {
            return scaled_condition_number(a_inv);
        }
        return norm_inf() * a_inv.norm_inf();
    }

    /// @brief Scales a matrix by a scalar value (static method)
    /// @param m The matrix to scale
    /// @param scalar The scalar value
    /// @return A new matrix with all elements multiplied by the scalar
    /// @details Static helper function for scaling matrices: result[i][j] = m[i][j] * scalar
    [[nodiscard]] static constexpr auto scale(const Mat& m, T scalar) noexcept -> Mat
    {
        Mat result;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            result.data[i] = m.data[i] * scalar;
        }
        return result;
    }

    /// @brief Extracts Euler angles from a rotation matrix
    /// @return A 3D vector containing [roll, pitch, yaw] in radians
    /// @details Extracts Euler angles using the convention:
    ///          - angles[0] = roll (rotation around X)
    ///          - angles[1] = pitch (rotation around Y)
    ///          - angles[2] = yaw (rotation around Z)
    ///          In C++26+, this function is constexpr when the matrix is known at compile-time.
    /// @note Only available for 3x3 matrices. Assumes the matrix is a valid rotation matrix.
    [[nodiscard]] MICROLA_CONSTEXPR_TRIG auto euler_angles() const -> Vec<T, 3>
    {
        static_assert(R == 3 && C == 3, "Euler angles are only defined for 3x3 matrices.");
        Vec<T, 3> angles;
        angles[0] = std::atan2(data[7], data[8]);  // Roll
        angles[1] = std::asin(-data[6]);           // Pitch
        angles[2] = std::atan2(data[3], data[0]);  // Yaw
        return angles;
    }

#if !defined(MICROLA_EMBEDDED)
    /// @brief Performs LU decomposition with partial pivoting
    /// @return A tuple containing (L, U, P) where PA = LU
    /// @details Decomposes the matrix into:
    ///          - L: Lower triangular matrix with 1s on diagonal
    ///          - U: Upper triangular matrix
    ///          - P: Permutation matrix
    ///          Only available for square floating-point matrices.
    [[nodiscard]] auto lu() const -> std::tuple<Mat, Mat, Mat>
        requires(R == C && std::is_floating_point_v<T>)
    {
        static_assert(R == C, "LU decomposition is only defined for square matrices.");
        Mat l = identity();
        Mat u = *this;
        Mat p = identity();

        for (std::size_t i = 0; i < R; ++i)
        {
            // Pivoting
            std::size_t pivot = i;
            for (std::size_t j = i + 1; j < R; ++j)
            {
                if (std::abs(u(j, i)) > std::abs(u(pivot, i)))
                {
                    pivot = j;
                }
            }
            if (pivot != i)
            {
                std::swap_ranges(u.data + i * C, u.data + (i + 1) * C, u.data + pivot * C);
                std::swap_ranges(p.data + i * C, p.data + (i + 1) * C, p.data + pivot * C);
                for (std::size_t column = 0; column < i; ++column)
                {
                    std::swap(l(i, column), l(pivot, column));
                }
            }
            if (u(i, i) == T(0))
            {
                continue;
            }

            // Gaussian elimination
            for (std::size_t j = i + 1; j < R; ++j)
            {
                T factor = u(j, i) / u(i, i);
                l(j, i)  = factor;
                for (std::size_t k = i; k < C; ++k)
                {
                    u(j, k) -= factor * u(i, k);
                }
            }
        }
        return std::make_tuple(l, u, p);
    }

    /// @brief Performs Cholesky decomposition for symmetric positive-definite matrices
    /// @return Lower triangular matrix L such that A = L * L^T, or std::nullopt on failure
    /// @details Decomposes a symmetric positive-definite matrix into:
    ///          A = L * L^T where L is lower triangular.
    ///          This is more efficient than LU decomposition for this special case.
    ///          Only available for square matrices (R == C).
    /// @note Matrix must be symmetric and positive-definite for this decomposition to succeed.
    [[nodiscard]] auto cholesky() const noexcept -> std::optional<Mat>
    {
        Mat lower;
        if (!cholesky_checked(lower))
        {
            return std::nullopt;
        }
        return lower;
    }
#endif  // !MICROLA_EMBEDDED

    /// @brief Compute the lower Cholesky factor without optional storage.
    /// @param out Lower triangular factor. May alias the input.
    /// @return Whether factorization succeeded.
    /// @retval true The factor was written.
    /// @retval false Input or factor was invalid and out is unchanged.
    [[nodiscard]] auto cholesky_checked(Mat& out) const noexcept -> bool
    {
        static_assert(R == C, "Cholesky decomposition is only defined for square matrices.");

        if (!is_finite())
        {
            return false;
        }
        T scale = T(0);
        for (const T value : data)
        {
            scale = std::max(scale, std::abs(value));
        }
        if (scale == T(0))
        {
            return false;
        }
        for (std::size_t row = 0; row < R; ++row)
        {
            for (std::size_t col = row + 1; col < C; ++col)
            {
                if (std::abs((*this)(row, col) / scale - (*this)(col, row) / scale) >
                    T(100) * std::numeric_limits<T>::epsilon())
                {
                    return false;
                }
            }
        }
        Mat l;  // Initialize to zero

        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j <= i; ++j)
            {
                T sum = static_cast<T>(0);

                if (i == j)
                {
                    // Diagonal elements
                    for (std::size_t k = 0; k < j; ++k)
                    {
                        sum += l(j, k) * l(j, k);
                    }

                    T diag_val = (*this)(j, j) - sum;

                    // Check for positive-definiteness
                    if (!(diag_val > T(0)) || !std::isfinite(diag_val))
                    {
                        return false;
                    }

                    l(j, j) = std::sqrt(diag_val);
                }
                else
                {
                    // Off-diagonal elements
                    for (std::size_t k = 0; k < j; ++k)
                    {
                        sum += l(i, k) * l(j, k);
                    }

                    l(i, j) = ((*this)(i, j) - sum) / l(j, j);
                }
            }
        }

        if (!l.is_finite())
        {
            return false;
        }
        out = l;
        return true;
    }

    /// @details Uses iterative QR decomposition to compute eigenvalues.
    ///          Only available for square matrices (R == C).
    /// @note Convergence is not guaranteed for all matrices
    /// @brief Computes eigenvalues using the QR algorithm into a caller-provided buffer
    /// @param out_buffer Pointer to a buffer with space for at least R elements
    /// @param out_size Size of the provided buffer
    /// @param maxIterations Maximum number of QR iterations (default: 100)
    /// @param tolerance Convergence tolerance (default: 1e-6)
    /// @return true on success, false on failure (e.g., out_size < R or no convergence)
    /// @retval true QR converged and R diagonal estimates were written to out_buffer.
    /// @retval false Invalid buffer, input, tolerance, or no convergence; out_buffer is unchanged.
    [[nodiscard]] auto eigenvalues_qr(T* out_buffer, std::size_t out_size, std::size_t maxIterations = 100,
                                      T tolerance = 1e-6) const noexcept -> bool
    {
        static_assert(R == C, "Eigenvalue computation is only defined for square matrices.");
        if (out_buffer == nullptr || out_size < R || !std::isfinite(tolerance) || tolerance < T(0))
        {
            return false;
        }
        for (const auto value : data)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }

        Mat a = *this;
        Mat q;
        Mat r_mat;  // Renamed R to R_mat to avoid shadowing the template parameter

        bool converged = (R <= 1);
        for (std::size_t iter = 0; iter < maxIterations; ++iter)
        {
            // QR decomposition (call the embedded-safe helper that avoids tuple return)
            a.qr_step(q, r_mat);

            // Update A
            a = r_mat * q;

            // Check for convergence
            converged = true;
            for (std::size_t row = 0; row < R; ++row)
            {
                for (std::size_t column = 0; column < row; ++column)
                {
                    if (!(std::abs(a(row, column)) <= tolerance))
                    {
                        converged = false;
                    }
                }
            }
            if (converged)
            {
                break;
            }
        }

        if (!converged)
        {
            return false;
        }

        // Extract eigenvalues (diagonal elements)
        for (std::size_t i = 0; i < R; ++i)
        {
            out_buffer[i] = a(i, i);
        }
        return true;
    }

    MICROLA_DYNAMIC_ALLOC_ONLY(
        /// @brief Convenience wrapper that returns eigenvalues or an error
        /// @param maxIterations Maximum number of QR iterations.
        /// @param tolerance Absolute subdiagonal convergence tolerance.
        /// @return R eigenvalue estimates, or EigenError::NotConverged on failure.
        [[nodiscard]] auto eigenvalues_qr(std::size_t maxIterations = 100, T tolerance = 1e-6)
            const->std::variant<std::vector<T>, EigenError> {
                std::vector<T> result(R);
                const bool     ok = eigenvalues_qr(result.data(), result.size(), maxIterations, tolerance);
                if (!ok)
                {
                    return EigenError::NotConverged;
                }
                return result;
            })

    /// @brief Performs QR decomposition using Householder reflections
    /// @return A tuple containing (Q, R) where A = QR
    /// @details Decomposes the matrix into:
    ///          - Q: Orthogonal matrix (Q^T * Q = I)
    ///          - R: Upper triangular matrix
    ///          Only available for square matrices (R == C).
#if !defined(MICROLA_EMBEDDED)
    /// @brief Performs QR decomposition using Householder reflections
    /// @return A tuple containing (Q, R) where A = QR
    [[nodiscard]] auto qr() const -> std::tuple<Mat, Mat>
    {
        Mat q;
        Mat r_mat;
        qr_step(q, r_mat);
        return std::make_tuple(q, r_mat);
    }
#endif  // !MICROLA_EMBEDDED

#ifndef MICROLA_EMBEDDED
    /// @brief Reusable SVD scratch space. Give each simultaneous decomposition its own instance.
    using SVDWorkspace = detail::JacobiStorage<T, std::max(R, C), std::min(R, C)>;
    /// @brief Query caller-owned Jacobi scratch storage.
    /// @return Workspace bytes excluding output factors and transpose temporaries.
    [[nodiscard]] static constexpr auto svd_workspace_bytes() noexcept -> std::size_t { return sizeof(SVDWorkspace); }
#endif

    /// @brief Performs Singular Value Decomposition (SVD) using Jacobi algorithm
    /// @param maxIterations Maximum number of iterations (default: 100)
    /// @param tolerance Convergence tolerance (default: 1e-9)
    /// @return A tuple containing (U, S, V) where A = U * S * V^T
    /// @details Decomposes the matrix into:
    ///          - U: Left singular vectors (R×R orthogonal matrix)
    ///          - S: Singular values as diagonal matrix (R×C)
    ///          - V: Right singular vectors (C×C orthogonal matrix)
    ///          Uses the Jacobi algorithm which is stable for embedded systems.
    /// @param converged Optional output reporting whether the Jacobi sweeps converged.
    /// @note Uses one-sided Jacobi rotations without forming normal equations.
    ///       Results are approximate if the iteration limit is reached; inspect converged.
#if !defined(MICROLA_EMBEDDED)
    [[nodiscard]] auto svd(std::size_t maxIterations = 100, T tolerance = 1e-9,
                           bool* converged = nullptr) const -> std::tuple<Mat<T, R, R>, Mat<T, R, C>, Mat<T, C, C>>
    {
        SVDWorkspace scratch;
        return svd(scratch, maxIterations, tolerance, converged);
    }

    /// @brief Compute a Jacobi SVD using caller-owned working buffers.
    /// @param scratch Jacobi storage. An aliased input is rejected before any scratch writes.
    /// @param maxIterations Maximum number of Jacobi sweeps.
    /// @param tolerance Relative convergence tolerance.
    /// @param converged Optional convergence indicator.
    /// @return Factors U, S and V with A = U S V^T on convergence.
    [[nodiscard]] auto svd(SVDWorkspace& scratch, std::size_t maxIterations = 100, T tolerance = 1e-9,
                           bool* converged = nullptr) const -> std::tuple<Mat<T, R, R>, Mat<T, R, C>, Mat<T, C, C>>
    {
        Mat<T, R, R> u = Mat<T, R, R>::identity();
        Mat<T, C, C> v = Mat<T, C, C>::identity();
        Mat<T, R, C> s;
        if (converged != nullptr)
        {
            *converged = false;
        }
        if (&data[0] == &scratch.work.data[0])
        {
            return std::make_tuple(u, s, v);
        }
        if constexpr (R < C)
        {
            auto [transposed_u, transposed_s, transposed_v] =
                transpose().svd(scratch, maxIterations, tolerance, converged);
            return std::make_tuple(transposed_v, transposed_s.transpose(), transposed_u);
        }
        else
        {
            T scale = T(0);
            for (const auto value : data)
            {
                if (!std::isfinite(value))
                {
                    return std::make_tuple(u, s, v);
                }
                scale = std::max(scale, std::abs(value));
            }
            if (!std::isfinite(tolerance) || tolerance < T(0))
            {
                return std::make_tuple(u, s, v);
            }
            if (scale == T(0))
            {
                if (converged != nullptr)
                {
                    *converged = true;
                }
                return std::make_tuple(u, s, v);
            }
            auto& work = scratch.work;
            for (std::size_t index = 0; index < R * C; ++index)
            {
                work.data[index] = data[index] / scale;
            }
            const T relative_tolerance = std::max(tolerance, std::numeric_limits<T>::epsilon() * T(4));
            bool    finished           = C == 1;
            for (std::size_t sweep = 0; sweep < maxIterations; ++sweep)
            {
                finished = true;
                for (std::size_t first = 0; first < C; ++first)
                {
                    for (std::size_t second = first + 1; second < C; ++second)
                    {
                        detail::hi_t<T> alpha = 0;
                        detail::hi_t<T> beta  = 0;
                        detail::hi_t<T> gamma = 0;
                        for (std::size_t row = 0; row < R; ++row)
                        {
                            const detail::hi_t<T> left  = work(row, first);
                            const detail::hi_t<T> right = work(row, second);
                            alpha += left * left;
                            beta += right * right;
                            gamma += left * right;
                        }
                        if (std::abs(gamma) <= relative_tolerance * std::sqrt(alpha * beta))
                        {
                            continue;
                        }
                        finished                    = false;
                        const detail::hi_t<T> theta = (beta - alpha) / (static_cast<detail::hi_t<T>>(2) * gamma);
                        const T               tangent =
                            static_cast<T>(std::copysign(static_cast<detail::hi_t<T>>(1), theta) /
                                           (std::abs(theta) + std::hypot(static_cast<detail::hi_t<T>>(1), theta)));
                        const T cosine = T(1) / std::hypot(T(1), tangent);
                        const T sine   = tangent * cosine;
                        for (std::size_t row = 0; row < R; ++row)
                        {
                            const T left      = work(row, first);
                            const T right     = work(row, second);
                            work(row, first)  = cosine * left - sine * right;
                            work(row, second) = sine * left + cosine * right;
                        }
                        for (std::size_t row = 0; row < C; ++row)
                        {
                            const T left   = v(row, first);
                            const T right  = v(row, second);
                            v(row, first)  = cosine * left - sine * right;
                            v(row, second) = sine * left + cosine * right;
                        }
                    }
                }
                if (finished)
                {
                    break;
                }
            }
            auto& magnitudes = scratch.magnitudes;
            magnitudes.fill(T(0));
            for (std::size_t column = 0; column < C; ++column)
            {
                for (std::size_t row = 0; row < R; ++row)
                {
                    magnitudes[column] = std::hypot(magnitudes[column], work(row, column));
                }
            }
            for (std::size_t column = 0; column < C; ++column)
            {
                std::size_t largest = column;
                for (std::size_t candidate = column + 1; candidate < C; ++candidate)
                {
                    if (magnitudes[candidate] > magnitudes[largest])
                    {
                        largest = candidate;
                    }
                }
                std::swap(magnitudes[column], magnitudes[largest]);
                for (std::size_t row = 0; row < R; ++row)
                {
                    std::swap(work(row, column), work(row, largest));
                }
                for (std::size_t row = 0; row < C; ++row)
                {
                    std::swap(v(row, column), v(row, largest));
                }
            }
            const T rank_tolerance = std::numeric_limits<T>::epsilon() * T(R) * magnitudes[0];
            u                      = Mat<T, R, R>::zero();
            std::size_t rank       = 0;
            while (rank < C && magnitudes[rank] > rank_tolerance)
            {
                s(rank, rank) = magnitudes[rank] * scale;
                finished      = finished && std::isfinite(s(rank, rank));
                for (std::size_t row = 0; row < R; ++row)
                {
                    u(row, rank) = work(row, rank) / magnitudes[rank];
                }
                ++rank;
            }
            for (std::size_t column = rank; column < R; ++column)
            {
                for (std::size_t axis = 0; axis < R; ++axis)
                {
                    auto& candidate = scratch.candidate;
                    candidate.fill(T(0));
                    candidate[axis] = T(1);
                    for (int pass = 0; pass < 2; ++pass)
                    {
                        for (std::size_t previous = 0; previous < column; ++previous)
                        {
                            T projection = T(0);
                            for (std::size_t row = 0; row < R; ++row)
                            {
                                projection += candidate[row] * u(row, previous);
                            }
                            for (std::size_t row = 0; row < R; ++row)
                            {
                                candidate[row] -= projection * u(row, previous);
                            }
                        }
                    }
                    T length = T(0);
                    for (auto value : candidate)
                    {
                        length = std::hypot(length, value);
                    }
                    if (length > std::sqrt(std::numeric_limits<T>::epsilon()))
                    {
                        for (std::size_t row = 0; row < R; ++row)
                        {
                            u(row, column) = candidate[row] / length;
                        }
                        break;
                    }
                }
            }
            if (converged != nullptr)
            {
                *converged = finished;
            }
        }
        return std::make_tuple(u, s, v);
    }

    /// @brief Computes the rank of the matrix
    /// @return The rank (number of linearly independent rows/columns)
    /// @details Uses exact modular elimination for integers and scaled pivoting for floating-point inputs.
    [[nodiscard]] constexpr auto rank() const -> std::size_t
    {
        if constexpr (std::is_integral_v<T>)
        {
            // A nonzero k-minor has magnitude at most k! * max(|a|)^k. If all k-minors
            // vanish modulo distinct primes whose product exceeds that bound, they are zero.
            constexpr std::size_t order        = std::min(R, C);
            constexpr std::size_t bits_per_row = std::numeric_limits<T>::digits + std::bit_width(order);
            std::size_t           best         = 0;
            std::size_t           product_bits = 0;
            for (std::int64_t prime = 257; best < order && product_bits < (best + 1) * bits_per_row; prime += 2)
            {
                bool is_prime = true;
                for (std::int64_t factor = 3; factor * factor <= prime; factor += 2)
                {
                    if (prime % factor == 0)
                    {
                        is_prime = false;
                        break;
                    }
                }
                if (is_prime)
                {
                    best = std::max(best, rank_modulo(prime));
                    product_bits += 8;  // Every prime tested exceeds 2^8.
                }
            }
            return best;
        }
        else
        {
            Mat temp  = *this;
            T   scale = T(0);
            for (const T value : data)
            {
                if (!std::isfinite(value))
                {
                    return 0;
                }
                scale = std::max(scale, std::abs(value));
            }
            if (scale == T(0))
            {
                return 0;
            }
            for (T& value : temp.data)
            {
                value /= scale;
            }
            std::size_t r   = 0;
            const T     tol = T(100) * std::numeric_limits<T>::epsilon();

            for (std::size_t col = 0; col < C && r < R; ++col)
            {
                // Find pivot row with largest absolute value in column
                std::size_t pivot   = r;
                T           max_val = std::abs(temp(r, col));
                for (std::size_t k = r + 1; k < R; ++k)
                {
                    T abs_val = std::abs(temp(k, col));
                    if (abs_val > max_val)
                    {
                        max_val = abs_val;
                        pivot   = k;
                    }
                }

                // Skip column if all values below tolerance
                if (max_val <= tol)
                {
                    continue;
                }

                // Swap rows if needed
                if (pivot != r)
                {
                    for (std::size_t j = col; j < C; ++j)
                    {
                        std::swap(temp(r, j), temp(pivot, j));
                    }
                }

                // Eliminate below
                for (std::size_t i = r + 1; i < R; ++i)
                {
                    T factor = temp(i, col) / temp(r, col);
                    for (std::size_t j = col; j < C; ++j)
                    {
                        temp(i, j) -= factor * temp(r, j);
                    }
                }
                ++r;
            }
            return r;
        }
    }

#endif  // !MICROLA_EMBEDDED

private:
#if !defined(MICROLA_EMBEDDED)
    /// @brief Count independent rows over a prime field without division or growing integer minors.
    /// @param prime Small positive prime modulus.
    /// @return Rank modulo the supplied prime, a lower bound on the integral rank.
    [[nodiscard]] constexpr auto rank_modulo(std::int64_t prime) const noexcept -> std::size_t
    {
        Mat<std::int64_t, R, C> work;
        for (std::size_t i = 0; i < R * C; ++i)
        {
            work.data[i] = static_cast<std::int64_t>(data[i] % prime);
        }
        std::size_t rank = 0;
        for (std::size_t col = 0; col < C && rank < R; ++col)
        {
            std::size_t pivot_row = rank;
            while (pivot_row < R && work(pivot_row, col) == 0)
            {
                ++pivot_row;
            }
            if (pivot_row == R)
            {
                continue;
            }
            if (pivot_row != rank)
            {
                for (std::size_t j = col; j < C; ++j)
                {
                    std::swap(work(rank, j), work(pivot_row, j));
                }
            }
            for (std::size_t row = rank + 1; row < R; ++row)
            {
                if (work(row, col) == 0)
                {
                    continue;
                }
                for (std::size_t j = col + 1; j < C; ++j)
                {
                    work(row, j) = (work(row, j) * work(rank, col) - work(row, col) * work(rank, j)) % prime;
                }
            }
            ++rank;
        }
        return rank;
    }
#endif

    /// @brief Estimate the infinity-norm condition number using scaled row sums.
    /// @param inverse_matrix Computed inverse of this square matrix.
    /// @return Product of source and inverse infinity norms, or infinity for an invalid source scale.
    [[nodiscard]] auto scaled_condition_number(const Mat& inverse_matrix) const noexcept -> T
    {
        T scale = T(0);
        for (const T value : data)
        {
            scale = std::max(scale, std::abs(value));
        }
        if (!(scale > T(0)) || !std::isfinite(scale))
        {
            return std::numeric_limits<T>::infinity();
        }
        T source_norm  = T(0);
        T inverse_norm = T(0);
        for (std::size_t row = 0; row < R; ++row)
        {
            T source_sum  = T(0);
            T inverse_sum = T(0);
            for (std::size_t col = 0; col < C; ++col)
            {
                source_sum += std::abs((*this)(row, col)) / scale;
                inverse_sum += std::abs(inverse_matrix(row, col)) * scale;
            }
            source_norm  = std::max(source_norm, source_sum);
            inverse_norm = std::max(inverse_norm, inverse_sum);
        }
        return source_norm * inverse_norm;
    }

    /// @brief Internal Householder QR step: fills q_out and r_out without returning a tuple.
    /// @param q_out Destination for the orthogonal factor; must not alias r_out or this matrix.
    /// @param r_out Destination for the upper-triangular factor; must not alias q_out or this matrix.
    /// @details Used by eigenvalues_qr (embedded-safe) and by the public qr() wrapper.
    ///          Only available for square matrices (R == C).
    void qr_step(Mat& q_out, Mat& r_out) const noexcept
    {
        static_assert(R == C, "QR decomposition is only defined for square matrices.");
        q_out   = identity();
        r_out   = *this;
        T scale = T(0);
        for (const T value : data)
        {
            scale = std::max(scale, std::abs(value));
        }
        if (!(scale > T(0)) || !std::isfinite(scale))
        {
            return;
        }
        for (T& value : r_out.data)
        {
            value /= scale;
        }

        for (std::size_t k = 0; k < std::min(R - 1, C); ++k)
        {
            T norm = T(0);
            for (std::size_t i = k; i < R; ++i)
            {
                norm = std::hypot(norm, r_out(i, k));
            }

            if (norm == T(0))
            {
                continue;
            }

            T sign = (r_out(k, k) >= T(0)) ? T(1) : T(-1);
            T u1   = r_out(k, k) / norm + sign;

            Vec<T, R> v;
            v[k] = u1;
            for (std::size_t i = k + 1; i < R; ++i)
            {
                v[i] = r_out(i, k) / norm;
            }

            T v_norm_sq = u1 * u1;
            for (std::size_t i = k + 1; i < R; ++i)
            {
                v_norm_sq += v[i] * v[i];
            }
            T beta = T(2) / v_norm_sq;

            for (std::size_t j = k; j < C; ++j)
            {
                T sum = T(0);
                for (std::size_t i = k; i < R; ++i)
                {
                    sum += v[i] * r_out(i, j);
                }
                for (std::size_t i = k; i < R; ++i)
                {
                    r_out(i, j) -= beta * sum * v[i];
                }
            }

            for (std::size_t i = 0; i < R; ++i)
            {
                T sum = T(0);
                for (std::size_t j = k; j < R; ++j)
                {
                    sum += q_out(i, j) * v[j];
                }
                for (std::size_t j = k; j < R; ++j)
                {
                    q_out(i, j) -= beta * sum * v[j];
                }
            }
        }
        for (T& value : r_out.data)
        {
            value *= scale;
        }
    }
};

namespace detail
{
/// @brief Fixed-size pivoted solve for X * A = B, shared by inversion and innovation updates.
/// @tparam T Matrix scalar type.
/// @tparam N Order of the square coefficient matrix.
template<typename T, std::size_t N>
class RightSolver
{
    using Work                            = std::common_type_t<T, hi_t<T>>;
    using Row                             = std::array<Work, N>;
    static constexpr Work      max_result = std::numeric_limits<T>::max();
    std::array<Row, N>         lu{};
    std::array<std::size_t, N> pivots{};
    Row                        scales{};

    /// @brief For A = D * B with each row of B scaled to unit maximum, solve B^T y = b.
    /// @param rhs Right-hand side, replaced by y. The unscaled solution is D^-1 y.
    void solve_scaled(Row& rhs) const noexcept
    {
        for (std::size_t i = 0; i < N; ++i)
        {
            std::swap(rhs[i], rhs[pivots[i]]);
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            for (std::size_t j = 0; j < i; ++j)
            {
                rhs[i] -= lu[i][j] * rhs[j];
            }
        }
        for (std::size_t i = N; i-- > 0;)
        {
            for (std::size_t j = i + 1; j < N; ++j)
            {
                rhs[i] -= lu[i][j] * rhs[j];
            }
            rhs[i] /= lu[i][i];
        }
    }

public:
    /// @brief Factor the transpose of the row-scaled coefficient matrix with partial pivoting.
    /// @param a Coefficient matrix in X * A = B.
    /// @retval true Factors are ready for one or more solves.
    /// @retval false The matrix is non-finite or numerically singular.
    [[nodiscard]] auto factor(const Mat<T, N, N>& a) noexcept -> bool
    {
        static_assert(N * N * sizeof(T) < 16384, "Large linear system may overflow embedded stack");
        for (std::size_t row = 0; row < N; ++row)
        {
            Work scale = 0;
            for (std::size_t col = 0; col < N; ++col)
            {
                const Work value = a(row, col);
                if (!std::isfinite(value))
                {
                    return false;
                }
                scale = std::max(scale, std::abs(value));
            }
            if (scale == 0)
            {
                return false;
            }
            scales[row] = scale;
            for (std::size_t col = 0; col < N; ++col)
            {
                lu[col][row] = static_cast<Work>(a(row, col)) / scale;
            }
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            std::size_t pivot = i;
            for (std::size_t j = i + 1; j < N; ++j)
            {
                if (std::abs(lu[j][i]) > std::abs(lu[pivot][i]))
                {
                    pivot = j;
                }
            }
            if (std::abs(lu[pivot][i]) <= N * std::numeric_limits<Work>::epsilon())
            {
                return false;
            }
            pivots[i] = pivot;
            if (pivot != i)
            {
                std::swap(lu[i], lu[pivot]);
            }
            for (std::size_t j = i + 1; j < N; ++j)
            {
                lu[j][i] /= lu[i][i];
                for (std::size_t k = i + 1; k < N; ++k)
                {
                    lu[j][k] -= lu[j][i] * lu[i][k];
                }
            }
        }
        return true;
    }

    /// @brief Check the infinity-norm condition limit one inverse row at a time, without storing an inverse.
    /// @param a Coefficient matrix in X * A = B.
    /// @param threshold Maximum accepted condition number.
    /// @retval true The factors are usable and satisfy the limit.
    /// @retval false Factorization failed or the condition limit was exceeded.
    [[nodiscard]] auto factor_checked(const Mat<T, N, N>& a, T threshold = T(1e6)) noexcept -> bool
    {
        if (!factor(a))
        {
            return false;
        }
        const Work scale = *std::max_element(scales.begin(), scales.end());
        Work       norm  = 0;
        for (std::size_t row = 0; row < N; ++row)
        {
            Work sum = 0;
            for (std::size_t col = 0; col < N; ++col)
            {
                sum += std::abs(static_cast<Work>(a(row, col))) / scale;
            }
            norm = std::max(norm, sum);
        }
        for (std::size_t row = 0; row < N; ++row)
        {
            Row rhs{};
            rhs[row] = 1;
            solve_scaled(rhs);
            Work sum = 0;
            for (std::size_t col = 0; col < N; ++col)
            {
                sum += std::abs(rhs[col]) * (scale / scales[col]);
            }
            if (!(norm * sum <= static_cast<Work>(threshold)))
            {
                return false;
            }
        }
        return true;
    }

    /// @brief Solve one right-hand side directly in the working precision.
    /// @param b Right-hand side.
    /// @param out Solution vector. May alias b.
    /// @return Whether the solution is representable.
    /// @retval true The solution was committed.
    /// @retval false The solution was invalid and out is unchanged.
    [[nodiscard]] auto solve_vector(const Vec<T, N>& b, Vec<T, N>& out) const noexcept -> bool
    {
        Row rhs{};
        std::copy_n(b.data, N, rhs.begin());
        solve_scaled(rhs);
        for (std::size_t i = 0; i < N; ++i)
        {
            rhs[i] /= scales[i];
            if (!(std::abs(rhs[i]) <= max_result))
            {
                return false;
            }
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            out[i] = static_cast<T>(rhs[i]);
        }
        return true;
    }

    /// @brief Replace B with X in X * A = B after successful factorization.
    /// @tparam Rows Number of right-hand sides.
    /// @param b Input and output storage; may be partially overwritten on failure.
    /// @retval true All solution entries are representable.
    /// @retval false A solution entry is non-finite or out of range.
    template<std::size_t Rows>
    [[nodiscard]] auto solve_right(Mat<T, Rows, N>& b) const noexcept -> bool
    {
        for (std::size_t row = 0; row < Rows; ++row)
        {
            Row rhs{};
            std::copy_n(b.data + row * N, N, rhs.begin());
            solve_scaled(rhs);
            for (std::size_t col = 0; col < N; ++col)
            {
                const Work value = rhs[col] / scales[col];
                if (!(std::abs(value) <= max_result))
                {
                    return false;
                }
                b(row, col) = static_cast<T>(value);
            }
        }
        return true;
    }

    /// @brief Compute v^T A^-1 v after successful factorization.
    /// @param v Innovation vector.
    /// @return Nonnegative normalized innovation squared or infinity for invalid results.
    [[nodiscard]] auto normalized_innovation_squared(const Vec<T, N>& v) const noexcept -> T
    {
        Row rhs{};
        std::copy_n(v.data, N, rhs.begin());
        solve_scaled(rhs);
        Work nis = 0;
        for (std::size_t i = 0; i < N; ++i)
        {
            nis += (rhs[i] / scales[i]) * static_cast<Work>(v[i]);
        }
        return nis >= 0 && nis <= max_result ? static_cast<T>(nis) : std::numeric_limits<T>::infinity();
    }
};
}  // namespace detail

/// @brief Reusable scaled, pivoted LU for A X = B. A failed factor invalidates previous factors.
/// @tparam T Floating-point scalar.
/// @tparam N Order of the square matrix.
template<typename T, std::size_t N>
    requires std::is_floating_point_v<T>
class LUSolver
{
    detail::RightSolver<T, N> solver_{};
    bool                      ready_ = false;

public:
    /// @brief Factor A once. Returns false for singular or nonfinite coefficients.
    /// @param a Square coefficient matrix.
    /// @return Whether factorization succeeded.
    /// @retval true Factors are ready for repeated solves.
    /// @retval false The matrix was rejected and previous factors are invalid.
    [[nodiscard]] auto factor(const Mat<T, N, N>& a) noexcept -> bool
    {
        // X^T A^T = B^T lets us reuse the innovation solver.
        ready_ = solver_.factor(a.transpose());
        return ready_;
    }

    /// @brief Solve for each column of b. Supports aliasing and leaves out unchanged on failure.
    /// @tparam K Number of right-hand sides.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, N, K>& b, Mat<T, N, K>& out) const noexcept -> bool
    {
        if (!ready_)
        {
            return false;
        }
        auto work = b.transpose();
        if (!solver_.solve_right(work))
        {
            return false;
        }
        out = work.transpose();
        return true;
    }

    /// @brief Solve for a single vector. Supports aliasing and leaves out unchanged on failure.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    [[nodiscard]] auto solve(const Vec<T, N>& b, Vec<T, N>& out) const noexcept -> bool
    {
        return ready_ && solver_.solve_vector(b, out);
    }
};

template<typename T, std::size_t R, std::size_t C>
auto Mat<T, R, C>::solve(const Vec<T, R>& b, Vec<T, R>& out) const noexcept -> bool
    requires(R == C && std::is_floating_point_v<T>)
{
    LUSolver<T, R> solver;
    return solver.factor(*this) && solver.solve(b, out);
}

template<typename T, std::size_t R, std::size_t C>
template<std::size_t K>
auto Mat<T, R, C>::solve(const Mat<T, R, K>& b, Mat<T, R, K>& out) const noexcept -> bool
    requires(R == C && std::is_floating_point_v<T>)
{
    LUSolver<T, R> solver;
    return solver.factor(*this) && solver.solve(b, out);
}

/// @brief Reusable Cholesky factorization for symmetric positive-definite systems.
/// @tparam T Floating-point scalar.
/// @tparam N Order of the coefficient matrix.
template<typename T, std::size_t N>
    requires std::is_floating_point_v<T>
class CholeskySolver
{
    Mat<T, N, N> lower_{};
    bool         ready_ = false;

public:
    /// @brief Factor A = L L^T. Failure clears any previous factor.
    /// @param a Square coefficient matrix.
    /// @return Whether factorization succeeded.
    /// @retval true Factors are ready for repeated solves.
    /// @retval false The matrix was rejected and previous factors are invalid.
    [[nodiscard]] auto factor(const Mat<T, N, N>& a) noexcept -> bool
    {
        ready_ = a.cholesky_checked(lower_);
        return ready_;
    }

    /// @brief Solve A x = b by substitution. Failure leaves out unchanged.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    [[nodiscard]] auto solve(const Vec<T, N>& b, Vec<T, N>& out) const noexcept -> bool
    {
        if (!ready_)
        {
            return false;
        }
        const auto& l = lower_;
        using Work    = detail::hi_t<T>;
        std::array<Work, N> x{};
        for (std::size_t i = 0; i < N; ++i)
        {
            Work sum = b[i];
            for (std::size_t j = 0; j < i; ++j)
            {
                sum -= l(i, j) * x[j];
            }
            x[i] = sum / l(i, i);
        }
        for (std::size_t i = N; i-- > 0;)
        {
            Work sum = x[i];
            for (std::size_t j = i + 1; j < N; ++j)
            {
                sum -= l(j, i) * x[j];
            }
            x[i] = sum / l(i, i);
            if (!(std::abs(x[i]) <= std::numeric_limits<T>::max()))
            {
                return false;
            }
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            out[i] = static_cast<T>(x[i]);
        }
        return true;
    }

    /// @brief Solve A X = B column by column. Failure leaves out unchanged.
    /// @tparam K Number of right-hand sides.
    /// @param b Right-hand side or matrix of right-hand side columns.
    /// @param out Solution storage, which may alias b.
    /// @return Whether the system was solved.
    /// @retval true The solution was written to out.
    /// @retval false Factorization or substitution failed and out is unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, N, K>& b, Mat<T, N, K>& out) const noexcept -> bool
    {
        Mat<T, N, K> result;
        for (std::size_t col = 0; col < K; ++col)
        {
            Vec<T, N> rhs;
            for (std::size_t row = 0; row < N; ++row)
            {
                rhs[row] = b(row, col);
            }
            if (!solve(rhs, rhs))
            {
                return false;
            }
            for (std::size_t row = 0; row < N; ++row)
            {
                result(row, col) = rhs[row];
            }
        }
        out = result;
        return true;
    }
};

// ============================================================================
// Identity Matrix Helper
// ============================================================================

/// @brief Helper struct for creating identity matrices (general case with loops)
/// @tparam T Matrix element type.
/// @tparam R Number of rows, equal to C for identity construction.
/// @tparam C Number of columns.
/// @tparam Enable Reserved customization parameter, normally void.
template<typename T, std::size_t R, std::size_t C, typename Enable = void>
struct IdentityHelper
{
    /// @brief Construct the square identity matrix with element-wise initialization.
    /// @return Matrix with ones on its diagonal and zeros elsewhere.
    static constexpr auto create() -> Mat<T, R, C>
    {
        static_assert(R == C, "Identity matrix is only defined for square matrices.");
        Mat<T, R, C> result;
        for (std::size_t i = 0; i < R; ++i)
        {
            for (std::size_t j = 0; j < C; ++j)
            {
                result(i, j) = (i == j) ? T(1) : T(0);
            }
        }
        return result;
    }
};

}  // namespace microla

namespace microla
{

/// @brief Type alias for square matrices
/// @tparam T The element type
/// @tparam N The dimension (N x N matrix)
/// @details Convenience alias for creating square matrices where rows == cols
template<typename T, std::size_t N>
using SquareMat = Mat<T, N, N>;

// ============================================================================
// Type Aliases for Common Matrix Types
// ============================================================================

// Float matrices
using Mat2f   = Mat<float, 2, 2>;
using Mat3f   = Mat<float, 3, 3>;
using Mat4f   = Mat<float, 4, 4>;
using Mat2x3f = Mat<float, 2, 3>;
using Mat2x4f = Mat<float, 2, 4>;
using Mat3x2f = Mat<float, 3, 2>;
using Mat3x4f = Mat<float, 3, 4>;
using Mat4x2f = Mat<float, 4, 2>;
using Mat4x3f = Mat<float, 4, 3>;

// Double matrices
using Mat2d   = Mat<double, 2, 2>;
using Mat3d   = Mat<double, 3, 3>;
using Mat4d   = Mat<double, 4, 4>;
using Mat2x3d = Mat<double, 2, 3>;
using Mat2x4d = Mat<double, 2, 4>;
using Mat3x2d = Mat<double, 3, 2>;
using Mat3x4d = Mat<double, 3, 4>;
using Mat4x2d = Mat<double, 4, 2>;
using Mat4x3d = Mat<double, 4, 3>;

}  // namespace microla

#endif  // MICROLA_MATRIX_HPP
