// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file fixed_point.hpp
/// @brief Fixed-point matrix-vector arithmetic for microLA integer storage.
#pragma once

#ifndef MICROLA_FIXED_POINT_HPP
#define MICROLA_FIXED_POINT_HPP

#include <microfplib/limits.hpp>
#include <microfplib/math.hpp>
#include <microla/matrix.hpp>
#include <concepts>
#include <limits>
#include <cstddef>
#include <cstdint>

namespace microla::fixed_point
{

/// @brief Multiply raw decimal or binary fixed-point matrices and vectors.
/// @details Each row uses microFPlib's checked accumulator, with one rounding
///          and saturation step after accumulation. The output may alias the
///          input when the matrix is square. Each partial sum must fit in a
///          signed 64-bit integer, even if later products would cancel it.
/// @tparam Fixed   Signed microFPlib format with up to 32 storage bits.
/// @tparam Rows    Number of matrix rows and output elements.
/// @tparam Columns Number of matrix columns and input elements.
/// @param[in]  matrix Matrix of raw values in the Fixed format.
/// @param[in]  input  Vector of raw values in the same Fixed format.
/// @param[out] out    Result in raw Fixed units, unchanged on failure.
/// @param[in]  mode   Rounding rule applied to each accumulated row.
/// @return True if every row was computed. False if accumulation overflowed.
template<class Fixed, std::size_t Rows, std::size_t Columns>
    requires(std::signed_integral<typename Fixed::storage_type> &&
             sizeof(typename Fixed::storage_type) <= sizeof(std::int32_t) && microfplib::fixed_point<Fixed>)
[[nodiscard]] constexpr bool
try_multiply_raw(const microla::Mat<typename Fixed::storage_type, Rows, Columns>& matrix,
                 const microla::Vec<typename Fixed::storage_type, Columns>&       input,
                 microla::Vec<typename Fixed::storage_type, Rows>&                out,
                 microfplib::binary_rounding mode = microfplib::binary_rounding::toward_zero) noexcept
{
    microla::Vec<typename Fixed::storage_type, Rows> result{};
    for (std::size_t row = 0; row < Rows; ++row)
    {
        microfplib::accumulator<Fixed> sum;
        for (std::size_t col = 0; col < Columns; ++col)
        {
            if (!sum.try_mac(Fixed::from_raw(matrix(row, col)), Fixed::from_raw(input[col])))
            {
                return false;
            }
        }
        result[row] = sum.value(mode).raw_value();
    }
    out = result;
    return true;
}

/// @tparam T Signed scalar supporting raw vector operations.
template<class T>
concept vector_scalar = microfplib::fixed_point<T> && std::signed_integral<typename T::storage_type> &&
                        sizeof(typename T::storage_type) <= 4;
template<class T>
using raw = typename T::storage_type;
/// @tparam A Matrix format.
/// @tparam B Input format.
/// @tparam D Output format.
/// @tparam M Output rows.
/// @tparam K Shared dimension.
/// @param matrix Raw coefficient matrix.
/// @param input Raw input vector.
/// @param[out] out Raw result, unchanged on accumulator overflow.
/// @param mode Rounding after each row.
template<microfplib::fixed_point A, microfplib::fixed_point B, microfplib::fixed_point D, std::size_t M, std::size_t K>
constexpr bool try_multiply_as(const Mat<raw<A>, M, K>& matrix, const Vec<raw<B>, K>& input, Vec<raw<D>, M>& out,
                               microfplib::rounding mode = microfplib::rounding::toward_zero) noexcept
{
    Vec<raw<D>, M> result{};
    for (std::size_t i = 0; i < M; ++i)
    {
        microfplib::wide_accumulator<A, B> sum;
        for (std::size_t k = 0; k < K; ++k)
        {
            if (!sum.try_mac(A::from_raw(matrix(i, k)), B::from_raw(input[k])))
                return false;
        }
        result[i] = sum.template value<D>(mode).raw_value();
    }
    out = result;
    return true;
}
/// @tparam A Left matrix format.
/// @tparam B Right matrix format.
/// @tparam D Output format.
/// @tparam M Output rows.
/// @tparam K Shared dimension.
/// @tparam N Output columns.
/// @param a Raw left matrix.
/// @param b Raw right matrix.
/// @param[out] out Raw result, unchanged on 128-bit overflow. May alias either input.
/// @param mode Rounding after each inner product.
template<microfplib::fixed_point A, microfplib::fixed_point B = A, microfplib::fixed_point D = A, std::size_t M,
         std::size_t K, std::size_t N>
constexpr bool try_multiply_raw(const Mat<raw<A>, M, K>& a, const Mat<raw<B>, K, N>& b, Mat<raw<D>, M, N>& out,
                                microfplib::rounding mode = microfplib::rounding::toward_zero) noexcept
{
    Mat<raw<D>, M, N> result{};
    for (std::size_t i = 0; i < M; ++i)
    {
        for (std::size_t j = 0; j < N; ++j)
        {
            microfplib::wide_accumulator<A, B> sum;
            for (std::size_t k = 0; k < K; ++k)
            {
                if (!sum.try_mac(A::from_raw(a(i, k)), B::from_raw(b(k, j))))
                    return false;
            }
            result(i, j) = sum.template value<D>(mode).raw_value();
        }
    }
    out = result;
    return true;
}
namespace detail
{
/// @tparam R Signed raw type of up to 32 bits.
/// @tparam N Number of components.
/// @param input Raw vector.
/// @param[out] sum Sum of squares, valid on success.
template<class R, std::size_t N>
constexpr bool squares(const Vec<R, N>& input, std::uint64_t& sum) noexcept
{
    sum = 0;
    for (std::size_t i = 0; i < N; ++i)
    {
        const auto v = static_cast<std::int64_t>(input[i]);
        const auto p = static_cast<std::uint64_t>(v * v);
        if (p > UINT64_MAX - sum)
            return false;
        sum += p;
    }
    return true;
}
}  // namespace detail
/// @tparam F Signed fixed format.
/// @tparam N Vector length.
/// @param input Raw vector.
/// @param[out] out Saturated raw magnitude, unchanged on sum overflow.
template<vector_scalar F, std::size_t N>
constexpr bool try_magnitude_raw(const Vec<raw<F>, N>& input, raw<F>& out) noexcept
{
    std::uint64_t sum{};
    if (!detail::squares(input, sum))
        return false;
    out = microfplib::root_sum_squares<F>(sum).raw_value();
    return true;
}
/// @tparam F Signed fixed format.
/// @tparam N Vector length.
/// @param input Raw vector.
/// @param[out] out Unit vector truncated toward zero, unchanged on zero norm or sum overflow.
template<vector_scalar F, std::size_t N>
constexpr bool try_normalize_raw(const Vec<raw<F>, N>& input, Vec<raw<F>, N>& out) noexcept
{
    std::uint64_t sum{};
    if (!detail::squares(input, sum) || sum == 0)
        return false;
    for (std::size_t i = 0; i < N; ++i)
        out[i] = microfplib::unit_component(F::from_raw(input[i]), sum).raw_value();
    return true;
}
/// @tparam F Signed fixed format.
/// @param a Raw left vector.
/// @param b Raw right vector.
/// @param[out] out Right-handed cross product, unchanged on overflow.
template<vector_scalar F>
constexpr bool try_cross_raw(const Vec<raw<F>, 3>& a, const Vec<raw<F>, 3>& b, Vec<raw<F>, 3>& out) noexcept
{
    Vec<raw<F>, 3> result{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        const auto                      j = (i + 1) % 3;
        const auto                      k = (i + 2) % 3;
        microfplib::wide_accumulator<F> sum;
        if (!sum.try_mac(F::from_raw(a[j]), F::from_raw(b[k])) ||
            !sum.try_mac(F::from_raw(a[k]), F::from_raw(b[j]), true))
            return false;
        result[i] = sum.value().raw_value();
    }
    out = result;
    return true;
}
/// @tparam F Signed fixed format.
/// @tparam N Spatial dimension.
/// @param transform Raw affine matrix with translation in its last column.
/// @param point Raw input position.
/// @param[out] out Transformed point, unchanged on overflow.
template<vector_scalar F, std::size_t N>
constexpr bool try_transform_raw(const Mat<raw<F>, N, N + 1>& transform, const Vec<raw<F>, N>& point,
                                 Vec<raw<F>, N>& out) noexcept
{
    Vec<raw<F>, N> result{};
    for (std::size_t i = 0; i < N; ++i)
    {
        microfplib::wide_accumulator<F> sum;
        for (std::size_t k = 0; k < N; ++k)
            if (!sum.try_mac(F::from_raw(transform(i, k)), F::from_raw(point[k])))
                return false;
        // The normalized formats can represent -1 exactly, even when +1 is outside their range.
        const auto minus_one = F::from_raw(static_cast<raw<F>>(-static_cast<std::int64_t>(F::scale)));
        if (!sum.try_mac(F::from_raw(transform(i, N)), minus_one, true))
            return false;
        result[i] = sum.value().raw_value();
    }
    out = result;
    return true;
}
/// @tparam F Signed fixed format.
/// @param a Left quaternion in raw (w,x,y,z) order.
/// @param b Right quaternion in raw (w,x,y,z) order.
/// @param[out] out Hamilton product in the same order, unchanged on overflow.
template<vector_scalar F>
constexpr bool try_quaternion_multiply_raw(const Vec<raw<F>, 4>& a, const Vec<raw<F>, 4>& b,
                                           Vec<raw<F>, 4>& out) noexcept
{
    Vec<raw<F>, 4> result{};
    // Each row lists signed, one-based right-factor indices for w,x,y,z on the left.
    constexpr int factors[4][4] = {{1, -2, -3, -4}, {2, 1, 4, -3}, {3, -4, 1, 2}, {4, 3, -2, 1}};
    for (std::size_t i = 0; i < 4; ++i)
    {
        microfplib::wide_accumulator<F> sum;
        for (std::size_t j = 0; j < 4; ++j)
        {
            const int  f     = factors[i][j];
            const auto index = static_cast<std::size_t>((f < 0 ? -f : f) - 1);
            if (!sum.try_mac(F::from_raw(a[j]), F::from_raw(b[index]), f < 0))
                return false;
        }
        result[i] = sum.value().raw_value();
    }
    out = result;
    return true;
}
}  // namespace microla::fixed_point
#endif
