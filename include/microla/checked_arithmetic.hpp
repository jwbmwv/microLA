// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file checked_arithmetic.hpp
/// @brief Checked fixed-size integer arithmetic with transactional output.
#pragma once

#ifndef MICROLA_CHECKED_ARITHMETIC_HPP
#define MICROLA_CHECKED_ARITHMETIC_HPP

#include "matrix.hpp"
#include <concepts>
#include <iterator>
#include <limits>
#include <microutil/checked.hpp>

namespace microla
{
namespace detail
{
/// @brief Integer elements supported by microUtil.
/// @tparam T Candidate element type.
template<typename T>
concept IntegerScalar = std::integral<T> && !std::same_as<T, bool>;

/// @brief Require lossless widening for both input operands.
/// @tparam Accumulator Output and intermediate integer type.
/// @tparam T Input integer type.
template<typename Accumulator, typename T>
concept LosslessAccumulator = IntegerScalar<Accumulator> && IntegerScalar<T> &&
                              (std::numeric_limits<Accumulator>::digits >= std::numeric_limits<T>::digits) &&
                              (!std::is_signed_v<T> || std::is_signed_v<Accumulator>);

template<typename>
inline constexpr bool integer_storage = false;
/// @brief Accept a vector of checked integers.
/// @tparam T Element type.
/// @tparam N Vector length.
template<IntegerScalar T, std::size_t N>
inline constexpr bool integer_storage<Vec<T, N>> = true;
/// @brief Accept a matrix of checked integers.
/// @tparam T Element type.
/// @tparam R Matrix rows.
/// @tparam C Matrix columns.
template<IntegerScalar T, std::size_t R, std::size_t C>
inline constexpr bool integer_storage<Mat<T, R, C>> = true;

/// @brief Commit an elementwise operation after all elements succeed.
/// @tparam Storage Vector or matrix type.
/// @tparam Op Checked binary function.
/// @param a Left operand.
/// @param b Right operand.
/// @param out Destination.
/// @param op Function returning true on overflow.
/// @return Whether the entire operation succeeded.
/// @retval true Output written.
/// @retval false Overflow left output unchanged.
template<typename Storage, typename Op>
constexpr auto checked_elements(const Storage& a, const Storage& b, Storage& out, Op op) noexcept -> bool
{
    Storage result;
    for (std::size_t index = 0; index < std::size(a.data); ++index)
    {
        if (op(a.data[index], b.data[index], result.data[index]))
        {
            return false;
        }
    }
    out = result;
    return true;
}
}  // namespace detail

/// @brief Add integer vectors or matrices element by element.
/// @tparam Storage Integer vector or matrix type.
/// @param a Left operand.
/// @param b Right operand.
/// @param out Result, which may alias either input.
/// @return Whether the sum is representable.
/// @retval true The entire sum was written.
/// @retval false Overflow left out unchanged.
template<typename Storage>
    requires detail::integer_storage<Storage>
[[nodiscard]] constexpr auto checked_add(const Storage& a, const Storage& b, Storage& out) noexcept -> bool
{
    return detail::checked_elements(a, b, out, [](auto left, auto right, auto& value)
                                    { return microutil::checked_add(left, right, value); });
}

/// @brief Subtract integer vectors or matrices element by element.
/// @tparam Storage Integer vector or matrix type.
/// @param a Left operand.
/// @param b Right operand.
/// @param out Result, which may alias either input.
/// @return Whether the difference is representable.
/// @retval true The entire difference was written.
/// @retval false Overflow left out unchanged.
template<typename Storage>
    requires detail::integer_storage<Storage>
[[nodiscard]] constexpr auto checked_sub(const Storage& a, const Storage& b, Storage& out) noexcept -> bool
{
    return detail::checked_elements(a, b, out, [](auto left, auto right, auto& value)
                                    { return microutil::checked_sub(left, right, value); });
}

/// @brief Compute an integer dot product with checked products and partial
/// sums.
/// @tparam T Input element type.
/// @tparam Accumulator Output type able to represent every T value.
/// @tparam N Vector dimension.
/// @param a Left vector.
/// @param b Right vector.
/// @param out Scalar result.
/// @return Whether every intermediate fits Accumulator.
/// @retval true The scalar result was written.
/// @retval false Overflow left out unchanged.
template<detail::IntegerScalar Accumulator, std::size_t N, detail::IntegerScalar T>
    requires detail::LosslessAccumulator<Accumulator, T>
[[nodiscard]] constexpr auto checked_dot(const Vec<T, N>& a, const Vec<T, N>& b, Accumulator& out) noexcept -> bool
{
    Accumulator sum{};
    for (std::size_t i = 0; i < N; ++i)
    {
        if (microutil::checked_mul_add(static_cast<Accumulator>(a[i]), static_cast<Accumulator>(b[i]), sum, sum))
        {
            return false;
        }
    }
    out = sum;
    return true;
}

/// @brief Multiply integer matrices with checked products and partial sums.
/// @tparam T Input element type.
/// @tparam Accumulator Output type able to represent every T value.
/// @tparam R Output rows.
/// @tparam C Inner dimension.
/// @tparam K Output columns.
/// @param a Left matrix.
/// @param b Right matrix.
/// @param out Result, allowed to alias either input when shapes match.
/// @return Whether every intermediate fits Accumulator.
/// @retval true The entire product was written.
/// @retval false Overflow left out unchanged.
template<detail::IntegerScalar Accumulator, std::size_t R, std::size_t C, std::size_t K, detail::IntegerScalar T>
    requires detail::LosslessAccumulator<Accumulator, T>
[[nodiscard]] constexpr auto checked_multiply(const Mat<T, R, C>& a, const Mat<T, C, K>& b,
                                              Mat<Accumulator, R, K>& out) noexcept -> bool
{
    Mat<Accumulator, R, K> result;
    for (std::size_t i = 0; i < R; ++i)
    {
        for (std::size_t j = 0; j < K; ++j)
        {
            for (std::size_t k = 0; k < C; ++k)
            {
                auto& sum = result(i, j);
                if (microutil::checked_mul_add(static_cast<Accumulator>(a(i, k)), static_cast<Accumulator>(b(k, j)),
                                               sum, sum))
                {
                    return false;
                }
            }
        }
    }
    out = result;
    return true;
}

/// @brief Multiply an integer matrix by a vector with checked products and
/// partial sums.
/// @tparam T Input element type.
/// @tparam Accumulator Output type able to represent every T value.
/// @tparam R Output dimension.
/// @tparam C Input dimension.
/// @param a Left matrix.
/// @param b Right vector.
/// @param out Result, allowed to alias b when shapes match.
/// @return Whether every intermediate fits Accumulator.
/// @retval true The entire product was written.
/// @retval false Overflow left out unchanged.
template<detail::IntegerScalar Accumulator, std::size_t R, std::size_t C, detail::IntegerScalar T>
    requires detail::LosslessAccumulator<Accumulator, T>
[[nodiscard]] constexpr auto checked_multiply(const Mat<T, R, C>& a, const Vec<T, C>& b,
                                              Vec<Accumulator, R>& out) noexcept -> bool
{
    Vec<Accumulator, R> result;
    for (std::size_t i = 0; i < R; ++i)
    {
        for (std::size_t j = 0; j < C; ++j)
        {
            if (microutil::checked_mul_add(static_cast<Accumulator>(a(i, j)), static_cast<Accumulator>(b[j]), result[i],
                                           result[i]))
            {
                return false;
            }
        }
    }
    out = result;
    return true;
}
}  // namespace microla

#endif  // MICROLA_CHECKED_ARITHMETIC_HPP
