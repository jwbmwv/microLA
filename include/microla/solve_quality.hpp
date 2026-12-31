// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file solve_quality.hpp
/// @brief Normwise diagnostics and iterative refinement for factored square
/// systems.
#pragma once

#ifndef MICROLA_SOLVE_QUALITY_HPP
#define MICROLA_SOLVE_QUALITY_HPP

#include "matrix.hpp"
#include <array>
#include <cmath>
#include <limits>
#include <type_traits>

namespace microla
{
namespace detail
{
/// @brief Compute the relative infinity-norm backward error with power-of-two
/// scaling.
/// @tparam T Input scalar type.
/// @tparam N Order of the system.
/// @tparam Work Intermediate scalar type.
/// @param a Coefficient matrix.
/// @param b Right-hand side.
/// @param x Proposed solution.
/// @param residual Scaled residual vector.
/// @param exponent Power of two needed to restore the residual.
/// @return Normwise error or infinity for nonfinite input.
template<typename T, std::size_t N, typename Work>
auto scaled_residual(const Mat<T, N, N>& a, const Vec<T, N>& b, const Vec<T, N>& x, std::array<Work, N>& residual,
                     int& exponent) noexcept -> Work
{
    if (!a.is_finite() || !b.is_finite() || !x.is_finite())
    {
        return std::numeric_limits<Work>::infinity();
    }
    Work largest = 0;
    Work x_norm  = 0;
    Work b_norm  = 0;
    for (const auto value : a.data)
    {
        largest = std::max(largest, std::abs(static_cast<Work>(value)));
    }
    for (std::size_t i = 0; i < N; ++i)
    {
        x_norm = std::max(x_norm, std::abs(static_cast<Work>(x[i])));
        b_norm = std::max(b_norm, std::abs(static_cast<Work>(b[i])));
    }
    int a_exp = 0;
    int x_exp = 0;
    int b_exp = 0;
    std::frexp(largest, &a_exp);
    std::frexp(x_norm, &x_exp);
    std::frexp(b_norm, &b_exp);
    const bool zero_product = largest == 0 || x_norm == 0;
    exponent                = zero_product ? b_exp : a_exp + x_exp;
    if (b_norm != 0)
    {
        exponent = std::max(exponent, b_exp);
    }
    // Normalize A and x separately so neither the dot product nor its norm
    // overflows.
    Work matrix_norm   = 0;
    Work residual_norm = 0;
    for (std::size_t row = 0; row < N; ++row)
    {
        Work value   = std::scalbn(static_cast<Work>(b[row]), -exponent);
        Work row_sum = 0;
        if (!zero_product)
        {
            for (std::size_t j = 0; j < N; ++j)
            {
                const Work coefficient = std::scalbn(static_cast<Work>(a(row, j)), -a_exp);
                const Work component   = std::scalbn(static_cast<Work>(x[j]), a_exp - exponent);
                value                  = std::fma(-coefficient, component, value);
                row_sum += std::abs(coefficient);
            }
        }
        residual[row] = value;
        matrix_norm   = std::max(matrix_norm, row_sum);
        residual_norm = std::max(residual_norm, std::abs(value));
    }
    const Work denominator =
        matrix_norm * (zero_product ? Work(0) : std::scalbn(x_norm, a_exp - exponent)) + std::scalbn(b_norm, -exponent);
    return denominator == 0 ? Work(0) : residual_norm / denominator;
}
}  // namespace detail

/// @brief Measure ||b - A x||∞ / (||A||∞ ||x||∞ + ||b||∞).
/// @tparam T Floating-point element type.
/// @tparam N Order of the system.
/// @param a Coefficient matrix.
/// @param b Right-hand side.
/// @param x Solution to evaluate.
/// @return Relative backward error, zero for the zero system, infinity for
/// invalid inputs.
template<typename T, std::size_t N>
    requires std::is_floating_point_v<T>
[[nodiscard]] auto backward_error(const Mat<T, N, N>& a, const Vec<T, N>& b, const Vec<T, N>& x) noexcept -> T
{
    std::array<std::common_type_t<T, detail::hi_t<T>>, N> residual{};
    int                                                   exponent = 0;
    return static_cast<T>(detail::scaled_residual(a, b, x, residual, exponent));
}

/// @brief Estimate the reciprocal infinity-norm condition number using N scaled
/// basis solves.
/// @tparam T Floating-point element type.
/// @tparam N Order of the system.
/// @tparam Solver Reusable square solver type.
/// @param a Original matrix used to factor solver.
/// @param solver Solver with valid factors for a.
/// @return Value in [0,1]. Zero indicates invalid data, failed solves or
/// unrepresentable conditioning.
template<typename T, std::size_t N, typename Solver>
    requires std::is_floating_point_v<T>
[[nodiscard]] auto reciprocal_condition(const Mat<T, N, N>& a, const Solver& solver) noexcept -> T
{
    if (!a.is_finite())
    {
        return T{0};
    }
    using Work = std::common_type_t<T, detail::hi_t<T>>;
    T scale    = 0;
    for (const T value : a.data)
    {
        scale = std::max(scale, std::abs(value));
    }
    if (scale == 0)
    {
        return T{0};
    }
    Work                norm = 0;
    std::array<Work, N> sums{};
    for (std::size_t i = 0; i < N; ++i)
    {
        Work      row = 0;
        Vec<T, N> basis;
        basis[i] = scale;
        if (!solver.solve(basis, basis))
        {
            return T{0};
        }
        for (std::size_t j = 0; j < N; ++j)
        {
            row += std::abs(static_cast<Work>(a(i, j)) / scale);
            sums[j] += std::abs(static_cast<Work>(basis[j]));
        }
        norm = std::max(norm, row);
    }
    const Work inverse_norm = *std::max_element(sums.begin(), sums.end());
    if (!(inverse_norm > 0))
    {
        return T{0};
    }
    return static_cast<T>(std::min(Work(1), (Work(1) / norm) / inverse_norm));
}

/// @brief Solve then accept only corrections that reduce backward error.
/// @tparam T Floating-point element type.
/// @tparam N Order of the system.
/// @tparam Solver Reusable square solver type.
/// @param a Original matrix used to factor solver.
/// @param solver Solver with valid factors for a.
/// @param b Right-hand side.
/// @param out Best solution found, allowed to alias b.
/// @param max_steps Maximum correction solves. Zero returns the initial
/// solution.
/// @param target Stop when the measured relative backward error is at most this
/// value.
/// @return Whether a finite solution was produced. Check backward_error to
/// verify tolerance.
/// @retval true The best solution was committed, including on stagnation or
/// iteration limit.
/// @retval false Invalid data or a failed solve left out unchanged.
template<typename T, std::size_t N, typename Solver>
    requires std::is_floating_point_v<T>
[[nodiscard]] auto solve_refined(const Mat<T, N, N>& a, const Solver& solver, const Vec<T, N>& b, Vec<T, N>& out,
                                 std::size_t max_steps = 3, T target = T{0}) noexcept -> bool
{
    using Work = std::common_type_t<T, detail::hi_t<T>>;
    Vec<T, N> best;
    if (!std::isfinite(target) || target < 0 || !solver.solve(b, best))
    {
        return false;
    }
    std::array<Work, N> residual{};
    int                 exponent = 0;
    Work                error    = detail::scaled_residual(a, b, best, residual, exponent);
    if (!std::isfinite(error))
    {
        return false;
    }
    for (std::size_t step = 0; step < max_steps && error > target; ++step)
    {
        Vec<T, N> correction;
        for (std::size_t i = 0; i < N; ++i)
        {
            const Work value = std::scalbn(residual[i], exponent);
            if (!(std::abs(value) <= std::numeric_limits<T>::max()))
            {
                return false;
            }
            correction[i] = static_cast<T>(value);
        }
        if (!solver.solve(correction, correction))
        {
            return false;
        }
        const auto candidate = best + correction;
        const Work next      = detail::scaled_residual(a, b, candidate, residual, exponent);
        if (!(next < error))
        {
            break;
        }
        best  = candidate;
        error = next;
    }
    out = best;
    return true;
}
}  // namespace microla

#endif  // MICROLA_SOLVE_QUALITY_HPP
