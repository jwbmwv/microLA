// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file solvers.hpp
/// @brief Reusable fixed-storage QR and symmetric indefinite solvers.
#pragma once

#ifndef MICROLA_SOLVERS_HPP
#define MICROLA_SOLVERS_HPP

#include "matrix.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <cstdint>
#include <microutil/range.hpp>
#include <microutil/alignment.hpp>
#include <type_traits>

namespace microla
{
namespace detail
{
/// @brief Check both workspace element and byte counts before instantiating storage.
/// @tparam Work Intermediate scalar.
/// @tparam Rows Elements per column.
/// @tparam K Right-hand sides.
/// @return Workspace length in elements.
template<typename Work, std::size_t Rows, std::size_t K>
consteval auto workspace_extent() -> std::size_t
{
    static_assert(K > 0 && Rows > 0 && Rows <= std::numeric_limits<std::size_t>::max() / K);
    static_assert(
        []
        {
            std::size_t bytes{};
            return !microutil::checked_size_bytes<Work>(Rows * K, bytes);
        }(),
        "Solver workspace size overflows size_t");
    return Rows * K;
}

/// @brief Swaps and numerical rank for optional QR column pivoting.
/// @tparam Cols Column count.
template<std::size_t Cols>
struct ColumnPivots
{
    std::array<std::size_t, Cols> swaps{};
    std::size_t                   rank{};
};
struct NoColumnPivots
{
};

/// @brief Stage complete solutions in caller storage so aliasing and failure are safe.
/// @tparam T Input and output scalar.
/// @tparam Rows Input rows.
/// @tparam Cols Output rows.
/// @tparam K Right-hand side count.
/// @tparam Work Intermediate scalar.
/// @tparam Solve In-place substitution callable.
/// @param rhs Input columns in row-major storage.
/// @param out Solution in row-major storage.
/// @param scratch Column-major staging area.
/// @param solve Operation replacing a column with its solution.
/// @return Whether all solutions were committed.
/// @retval true Output written.
/// @retval false Scratch overlap or nonrepresentable result left output unchanged.
template<typename T, std::size_t Rows, std::size_t Cols, std::size_t K, typename Work, typename Solve>
auto solve_columns(const T* rhs, T* out, std::array<Work, Rows * K>& scratch, Solve solve) noexcept -> bool
{
    const auto overlaps = [&scratch](const T* data, std::size_t count)
    {
        return microutil::ranges_overlap<std::uintptr_t>(reinterpret_cast<std::uintptr_t>(scratch.data()),
                                                         sizeof(Work) * scratch.size(),
                                                         reinterpret_cast<std::uintptr_t>(data), sizeof(T) * count);
    };
    if (overlaps(rhs, Rows * K) || overlaps(out, Cols * K))
    {
        return false;
    }
    for (std::size_t col = 0; col < K; ++col)
    {
        auto* column = scratch.data() + Rows * col;
        for (std::size_t i = 0; i < Rows; ++i)
        {
            column[i] = rhs[i * K + col];
        }
        solve(column);
        for (std::size_t i = 0; i < Cols; ++i)
        {
            if (!(std::abs(column[i]) <= std::numeric_limits<T>::max()))
            {
                return false;
            }
        }
    }
    for (std::size_t col = 0; col < K; ++col)
    {
        for (std::size_t i = 0; i < Cols; ++i)
        {
            out[i * K + col] = static_cast<T>(scratch[col * Rows + i]);
        }
    }
    return true;
}
}  // namespace detail

/// @brief Compact Householder QR for full-column-rank least squares.
/// @tparam T Floating-point element type.
/// @tparam Rows Number of observations.
/// @tparam Cols Number of unknowns, at most Rows.
/// @tparam Pivot Enable column pivoting and rank diagnostics.
template<typename T, std::size_t Rows, std::size_t Cols = Rows, bool Pivot = false>
    requires(std::is_floating_point_v<T> && Rows >= Cols && Cols > 0)
class QRSolver
{
    using Work = std::common_type_t<T, detail::hi_t<T>>;
    // Strict lower triangle stores reflector tails. The leading entries are one.
    Mat<Work, Rows, Cols>                                                                               qr_{};
    std::array<Work, Cols>                                                                              tau_{};
    [[no_unique_address]] std::conditional_t<Pivot, detail::ColumnPivots<Cols>, detail::NoColumnPivots> pivots_{};
    Work                                                                                                scale_{};
    bool                                                                                                ready_ = false;

    /// @brief Apply a stored Householder reflection.
    /// @param k Reflector index.
    /// @param column Work vector updated in place.
    void apply(std::size_t k, Work* column) const noexcept
    {
        Work projection = column[k];
        for (std::size_t i = k + 1; i < Rows; ++i)
        {
            projection += qr_(i, k) * column[i];
        }
        projection *= tau_[k];
        column[k] -= projection;
        for (std::size_t i = k + 1; i < Rows; ++i)
        {
            column[i] -= qr_(i, k) * projection;
        }
    }

    /// @brief Apply the stored factors to one right-hand side.
    /// @param column Work vector overwritten by the solution.
    void substitute(Work* column) const noexcept
    {
        // Normalize large systems before reflection to keep Q^T b in range.
        if (scale_ > 1)
        {
            for (std::size_t i = 0; i < Rows; ++i)
            {
                column[i] /= scale_;
            }
        }
        for (std::size_t k = 0; k < Cols; ++k)
        {
            apply(k, column);
        }
        for (std::size_t i = Cols; i-- > 0;)
        {
            Work value = scale_ > 1 ? column[i] : column[i] / scale_;
            for (std::size_t j = i + 1; j < Cols; ++j)
            {
                value -= qr_(i, j) * column[j];
            }
            column[i] = value / qr_(i, i);
        }
        if constexpr (Pivot)
        {
            for (std::size_t i = Cols; i-- > 0;)
            {
                std::swap(column[i], column[pivots_.swaps[i]]);
            }
        }
    }

public:
    /// @brief Number of accepted pivots from the latest factorization attempt.
    /// @return Numerical rank or zero before factorization or for invalid input.
    [[nodiscard]] auto rank() const noexcept -> std::size_t
        requires Pivot
    {
        return pivots_.rank;
    }

    /// @brief Map each factored column to the original column of A.
    /// @return Indices p satisfying A[:,p] = Q R after successful factorization.
    [[nodiscard]] auto permutation() const noexcept -> std::array<std::size_t, Cols>
        requires Pivot
    {
        std::array<std::size_t, Cols> order{};
        std::iota(order.begin(), order.end(), std::size_t{0});
        for (std::size_t i = 0; i < pivots_.rank; ++i)
        {
            std::swap(order[i], order[pivots_.swaps[i]]);
        }
        return order;
    }

    /// @brief Factor A after normalization by its largest absolute entry.
    /// @param a Finite square or tall coefficient matrix.
    /// @param tolerance Relative cutoff for normalized triangular pivots.
    /// @return Whether the factors are usable.
    /// @retval true All columns were independent at the selected tolerance.
    /// @retval false Invalid input or deficient rank invalidated the previous
    /// factors.
    [[nodiscard]] auto factor(const Mat<T, Rows, Cols>& a,
                              T tolerance = std::numeric_limits<T>::epsilon() * static_cast<T>(Rows)) noexcept -> bool
    {
        ready_ = false;
        if constexpr (Pivot)
        {
            pivots_.rank = 0;
        }
        if (!a.is_finite() || !(tolerance >= T(0)) || !std::isfinite(tolerance))
        {
            return false;
        }
        scale_ = 0;
        for (const T value : a.data)
        {
            scale_ = std::max(scale_, std::abs(static_cast<Work>(value)));
        }
        if (scale_ == 0)
        {
            return false;
        }
        for (std::size_t i = 0; i < Rows * Cols; ++i)
        {
            qr_.data[i] = a.data[i] / scale_;
        }
        for (std::size_t k = 0; k < Cols; ++k)
        {
            // Recompute trailing norms to avoid drift from subtractive norm downdates.
            Work              norm = 0;
            std::size_t       best = k;
            const std::size_t end  = Pivot ? Cols : k + 1;
            for (std::size_t j = k; j < end; ++j)
            {
                Work candidate = 0;
                for (std::size_t i = k; i < Rows; ++i)
                {
                    candidate = std::hypot(candidate, qr_(i, j));
                }
                if (candidate > norm)
                {
                    norm = candidate;
                    best = j;
                }
            }
            if (!(norm > tolerance))
            {
                return false;
            }
            if constexpr (Pivot)
            {
                pivots_.swaps[k] = best;
                pivots_.rank     = k + 1;
                if (best != k)
                {
                    for (std::size_t i = 0; i < Rows; ++i)
                    {
                        std::swap(qr_(i, k), qr_(i, best));
                    }
                }
            }
            const Work beta  = -std::copysign(norm, qr_(k, k));
            const Work first = qr_(k, k) - beta;
            tau_[k]          = -first / beta;
            for (std::size_t i = k + 1; i < Rows; ++i)
            {
                qr_(i, k) /= first;
            }
            qr_(k, k) = beta;
            for (std::size_t j = k + 1; j < Cols; ++j)
            {
                Work projection = qr_(k, j);
                for (std::size_t i = k + 1; i < Rows; ++i)
                {
                    projection += qr_(i, k) * qr_(i, j);
                }
                projection *= tau_[k];
                qr_(k, j) -= projection;
                for (std::size_t i = k + 1; i < Rows; ++i)
                {
                    qr_(i, j) -= qr_(i, k) * projection;
                }
            }
        }
        ready_ = true;
        return true;
    }

    /// @brief Export thin Q and upper triangular R for A or its column permutation.
    /// @param q Orthonormal columns, distinct from r.
    /// @param r Upper triangular factor in original units.
    /// @return Whether both factors were exported.
    /// @retval true Both factors were written.
    /// @retval false Missing factors, overlapping outputs or unrepresentable R
    /// left outputs unchanged.
    [[nodiscard]] auto unpack(Mat<T, Rows, Cols>& q, Mat<T, Cols, Cols>& r) const noexcept -> bool
    {
        if (!ready_ || &q.data[0] == &r.data[0])
        {
            return false;
        }
        for (std::size_t i = 0; i < Cols; ++i)
        {
            for (std::size_t j = i; j < Cols; ++j)
            {
                if (!(std::abs(qr_(i, j) * scale_) <= std::numeric_limits<T>::max()))
                {
                    return false;
                }
            }
        }
        for (std::size_t j = 0; j < Cols; ++j)
        {
            std::array<Work, Rows> column{};
            column[j] = 1;
            for (std::size_t k = Cols; k-- > 0;)
            {
                apply(k, column.data());
            }
            for (std::size_t i = 0; i < Rows; ++i)
            {
                q(i, j) = static_cast<T>(column[i]);
            }
            for (std::size_t i = 0; i < Cols; ++i)
            {
                r(i, j) = i <= j ? static_cast<T>(qr_(i, j) * scale_) : T(0);
            }
        }
        return true;
    }
    /// @brief Temporary storage for K right-hand sides. Contents are overwritten.
    /// @tparam K Number of right-hand sides.
    template<std::size_t K = 1>
    using Workspace = std::array<Work, detail::workspace_extent<Work, Rows, K>()>;

    /// @brief Storage required for an explicit solve workspace.
    /// @tparam K Right-hand sides.
    /// @return Workspace size in bytes, excluding factors and outputs.
    template<std::size_t K = 1>
    [[nodiscard]] static constexpr auto workspace_bytes() noexcept -> std::size_t
    {
        return sizeof(Workspace<K>);
    }

    /// @brief Solve least squares using caller storage.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @param scratch Caller-owned workspace, independent of the factors.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    [[nodiscard]] auto solve(const Vec<T, Rows>& b, Vec<T, Cols>& out, Workspace<1>& scratch) const noexcept -> bool
    {
        return ready_ && b.is_finite() &&
               detail::solve_columns<T, Rows, Cols, 1>(b.data, out.data, scratch,
                                                       [this](Work* column) { substitute(column); });
    }

    /// @brief Solve least squares using local scratch storage.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    [[nodiscard]] auto solve(const Vec<T, Rows>& b, Vec<T, Cols>& out) const noexcept -> bool
    {
        Workspace<1> scratch;
        return solve(b, out, scratch);
    }

    /// @brief Solve least squares using caller storage.
    /// @tparam K Number of right-hand sides.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @param scratch Caller-owned workspace, independent of the factors.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, Rows, K>& b, Mat<T, Cols, K>& out,
                             Workspace<K>& scratch) const noexcept -> bool
    {
        return ready_ && b.is_finite() &&
               detail::solve_columns<T, Rows, Cols, K>(b.data, out.data, scratch,
                                                       [this](Work* column) { substitute(column); });
    }

    /// @brief Solve least squares using local scratch storage.
    /// @tparam K Number of right-hand sides.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, Rows, K>& b, Mat<T, Cols, K>& out) const noexcept -> bool
    {
        Workspace<K> scratch;
        return solve(b, out, scratch);
    }
};

/// @brief Column-pivoted Householder QR with rank detection.
/// @tparam T Floating-point type.
/// @tparam Rows Number of observations.
/// @tparam Cols Number of unknowns.
template<typename T, std::size_t Rows, std::size_t Cols = Rows>
using PivotedQRSolver = QRSolver<T, Rows, Cols, true>;

/// @brief Symmetric indefinite LDLT with symmetric permutations and 1x1 or 2x2
/// pivots.
/// @tparam T Floating-point element type.
/// @tparam N Square matrix order.
template<typename T, std::size_t N>
    requires(std::is_floating_point_v<T> && N > 0)
class LDLTSolver
{
    using Work = std::common_type_t<T, detail::hi_t<T>>;
    Mat<Work, N, N>            factors_{};
    std::array<Work, N>        coupling_{};
    std::array<std::size_t, N> swaps_{};
    Work                       scale_{};
    bool                       ready_ = false;

    /// @brief Store and apply one symmetric permutation.
    /// @param i Pivot destination.
    /// @param j Pivot source.
    void pivot(std::size_t i, std::size_t j) noexcept
    {
        swaps_[i] = j;
        if (i == j)
        {
            return;
        }
        for (std::size_t k = 0; k < N; ++k)
        {
            std::swap(factors_(i, k), factors_(j, k));
        }
        for (std::size_t k = 0; k < N; ++k)
        {
            std::swap(factors_(k, i), factors_(k, j));
        }
    }

    /// @brief Apply the stored factors to one right-hand side.
    /// @param column Work vector overwritten by the solution.
    void substitute(Work* column) const noexcept
    {
        for (std::size_t i = 0; i < N; ++i)
        {
            std::swap(column[i], column[swaps_[i]]);
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            column[i] /= scale_;
            for (std::size_t j = 0; j < i; ++j)
            {
                column[i] -= factors_(i, j) * column[j];
            }
        }
        for (std::size_t i = 0; i < N; ++i)
        {
            if (coupling_[i] == 0)
            {
                column[i] /= factors_(i, i);
            }
            else
            {
                solve_block(i, column[i], column[i + 1]);
                ++i;
            }
        }
        for (std::size_t i = N; i-- > 0;)
        {
            for (std::size_t j = i + 1; j < N; ++j)
            {
                column[i] -= factors_(j, i) * column[j];
            }
        }
        for (std::size_t i = N; i-- > 0;)
        {
            std::swap(column[i], column[swaps_[i]]);
        }
    }

    /// @brief Solve a pivot block scaled by its dominant off-diagonal entry.
    /// @param k Index of first block row.
    /// @param x First right-hand side element, replaced by its solution.
    /// @param y Second right-hand side element, replaced by its solution.
    void solve_block(std::size_t k, Work& x, Work& y) const noexcept
    {
        const Work off    = coupling_[k];
        const Work left   = factors_(k, k) / off;
        const Work right  = factors_(k + 1, k + 1) / off;
        const Work det    = left * right - 1;
        const Work first  = x / off;
        const Work second = y / off;
        x                 = (right * first - second) / det;
        y                 = (left * second - first) / det;
    }

public:
    /// @brief Factor a symmetric matrix, allowing negative and off-diagonal
    /// pivots.
    /// @param a Finite symmetric coefficients. The lower triangle defines the
    /// accepted matrix.
    /// @param tolerance Relative symmetry and pivot tolerance after scaling.
    /// @return Whether the factors are usable.
    /// @retval true A nonsingular symmetric system was factored.
    /// @retval false Invalid input or a small pivot invalidated previous factors.
    [[nodiscard]] auto factor(const Mat<T, N, N>& a,
                              T tolerance = std::numeric_limits<T>::epsilon() * static_cast<T>(N)) noexcept -> bool
    {
        ready_ = false;
        if (!a.is_finite() || !(tolerance >= T(0)) || !std::isfinite(tolerance))
        {
            return false;
        }
        scale_ = 0;
        for (const T value : a.data)
        {
            scale_ = std::max(scale_, std::abs(static_cast<Work>(value)));
        }
        if (scale_ == 0)
        {
            return false;
        }
        coupling_.fill(0);
        for (std::size_t i = 0; i < N; ++i)
        {
            for (std::size_t j = 0; j <= i; ++j)
            {
                const Work value = a(i, j) / scale_;
                if (std::abs(value - a(j, i) / scale_) > tolerance)
                {
                    return false;
                }
                factors_(i, j) = value;
                factors_(j, i) = value;
            }
        }
        for (std::size_t k = 0; k < N;)
        {
            Work        diagonal = 0;
            Work        off      = 0;
            std::size_t single   = k;
            std::size_t first    = k;
            std::size_t second   = k;
            for (std::size_t i = k; i < N; ++i)
            {
                if (std::abs(factors_(i, i)) > diagonal)
                {
                    diagonal = std::abs(factors_(i, i));
                    single   = i;
                }
                for (std::size_t j = k; j < i; ++j)
                {
                    if (std::abs(factors_(i, j)) > off)
                    {
                        off    = std::abs(factors_(i, j));
                        first  = j;
                        second = i;
                    }
                }
            }
            if (std::max(diagonal, off) <= tolerance)
            {
                return false;
            }
            const bool pair = diagonal < off * Work(0.5);
            if (!pair && diagonal <= tolerance)
            {
                return false;
            }
            pivot(k, pair ? first : single);
            if (pair)
            {
                pivot(k + 1, second);
                coupling_[k]       = factors_(k + 1, k);
                factors_(k + 1, k) = 0;
            }
            const std::size_t next = k + (pair ? 2 : 1);
            // Preserve the original pivot columns in the upper triangle for the Schur
            // update.
            for (std::size_t i = next; i < N; ++i)
            {
                if (pair)
                {
                    solve_block(k, factors_(i, k), factors_(i, k + 1));
                }
                else
                {
                    factors_(i, k) /= factors_(k, k);
                }
                for (std::size_t j = next; j <= i; ++j)
                {
                    Work value = factors_(i, j) - factors_(i, k) * factors_(k, j);
                    if (pair)
                    {
                        value -= factors_(i, k + 1) * factors_(k + 1, j);
                    }
                    if (!std::isfinite(value))
                    {
                        return false;
                    }
                    factors_(i, j) = value;
                    factors_(j, i) = value;
                }
            }
            k = next;
        }
        ready_ = true;
        return true;
    }
    /// @brief Temporary storage for K right-hand sides. Contents are overwritten.
    /// @tparam K Number of right-hand sides.
    template<std::size_t K = 1>
    using Workspace = std::array<Work, detail::workspace_extent<Work, N, K>()>;

    /// @brief Storage required for an explicit solve workspace.
    /// @tparam K Right-hand sides.
    /// @return Workspace size in bytes, excluding factors and outputs.
    template<std::size_t K = 1>
    [[nodiscard]] static constexpr auto workspace_bytes() noexcept -> std::size_t
    {
        return sizeof(Workspace<K>);
    }

    /// @brief Solve the symmetric system using caller storage.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @param scratch Caller-owned workspace, independent of the factors.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    [[nodiscard]] auto solve(const Vec<T, N>& b, Vec<T, N>& out, Workspace<1>& scratch) const noexcept -> bool
    {
        return ready_ && b.is_finite() &&
               detail::solve_columns<T, N, N, 1>(b.data, out.data, scratch,
                                                 [this](Work* column) { substitute(column); });
    }

    /// @brief Solve the symmetric system using local scratch storage.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    [[nodiscard]] auto solve(const Vec<T, N>& b, Vec<T, N>& out) const noexcept -> bool
    {
        Workspace<1> scratch;
        return solve(b, out, scratch);
    }

    /// @brief Solve the symmetric system using caller storage.
    /// @tparam K Number of right-hand sides.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @param scratch Caller-owned workspace, independent of the factors.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, N, K>& b, Mat<T, N, K>& out, Workspace<K>& scratch) const noexcept -> bool
    {
        return ready_ && b.is_finite() &&
               detail::solve_columns<T, N, N, K>(b.data, out.data, scratch,
                                                 [this](Work* column) { substitute(column); });
    }

    /// @brief Solve the symmetric system using local scratch storage.
    /// @tparam K Number of right-hand sides.
    /// @param b Input right-hand side or columns.
    /// @param out Solution, allowed to alias b when dimensions match.
    /// @return Whether all solutions were computed.
    /// @retval true All results were committed.
    /// @retval false Invalid factors or nonrepresentable results left out
    /// unchanged.
    template<std::size_t K>
    [[nodiscard]] auto solve(const Mat<T, N, K>& b, Mat<T, N, K>& out) const noexcept -> bool
    {
        Workspace<K> scratch;
        return solve(b, out, scratch);
    }
};
}  // namespace microla

#endif  // MICROLA_SOLVERS_HPP
