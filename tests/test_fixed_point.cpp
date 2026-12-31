// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <microla/fixed_point.hpp>
#include <cstdint>
#include <limits>

template<class Fixed>
bool check_binary_multiply()
{
    using rep = typename Fixed::storage_type;
    using microfplib::binary_rounding;
    using microla::fixed_point::try_multiply_raw;
    constexpr auto half = static_cast<rep>(Fixed::scale / 2U);
    constexpr auto min  = std::numeric_limits<rep>::min();
    constexpr auto max  = std::numeric_limits<rep>::max();

    const microla::Mat<rep, 3, 2> factors{half, half, -half, half, -half, 0};
    const microla::Vec<rep, 2>    input{1, 1};
    microla::Vec<rep, 3>          result{};
    if (!try_multiply_raw<Fixed>(factors, input, result) || result[0] != 1 || result[1] != 0 || result[2] != 0 ||
        !try_multiply_raw<Fixed>(factors, input, result, binary_rounding::nearest) || result[2] != -1)
    {
        return false;
    }

    const microla::Mat<rep, 2, 2> large{min, 0, max, max};
    microla::Vec<rep, 2>          aliased{min, min};
    return try_multiply_raw<Fixed>(large, aliased, aliased) && aliased[0] == max && aliased[1] == min;
}

int main()
{
    using q = microfplib::q16_16;
    const microla::Mat<std::int32_t, 2, 2> gain{131072, 0, -65536, 32768};
    microla::Vec<std::int32_t, 2>          signal{98304, 65536};
    if (!microla::fixed_point::try_multiply_raw<q>(gain, signal, signal) || signal[0] != 196608 || signal[1] != -65536)
    {
        return 6;
    }

    using namespace microla::fixed_point;
    using vec = microla::Vec<std::int32_t, 3>;
    vec          a{3, 4, 0};
    std::int32_t length{};
    if (!try_magnitude_raw<q>(a, length) || length != 5 || !try_normalize_raw<q>(a, a) || a[0] != 39321 ||
        a[1] != 52428)
        return 8;
    if (try_normalize_raw<q>(vec{}, a) || a[0] != 39321)
        return 9;
    vec x{65536, 0, 0}, y{0, 65536, 0};
    if (!try_cross_raw<q>(x, y, x) || x[2] != 65536)
        return 10;
    microla::Vec<std::int32_t, 4> i{0, 65536, 0, 0}, j{0, 0, 65536, 0};
    if (!try_quaternion_multiply_raw<q>(i, j, i) || i[3] != 65536)
        return 11;
    microla::Mat<std::int32_t, 2, 3> affine{65536, 0, 65536, 0, 65536, -65536};
    if (!try_transform_raw<q>(affine, signal, signal) || signal[0] != 262144 || signal[1] != -131072)
        return 12;
    microla::Mat<std::int16_t, 2, 2> half_gain{16384, 0, 0, 16384};
    if (!try_multiply_as<microfplib::q15, q, q>(half_gain, signal, signal) || signal[0] != 131072)
        return 13;
    auto product = gain;
    if (!try_multiply_raw<microfplib::q15, q, q>(half_gain, product, product) || product(0, 0) != 65536 ||
        product(1, 1) != 16384)
        return 14;
    using sample = microfplib::fixed<std::int16_t, 3>;
    // Each product in the first row represents half a raw unit.
    const microla::Mat<std::int16_t, 2, 2> factors{500, 500, 1000, -1000};
    const microla::Vec<std::int16_t, 2>    input{1, 1};
    microla::Vec<std::int16_t, 2>          out{};
    if (!microla::fixed_point::try_multiply_raw<sample>(factors, input, out) || out[0] != 1 || out[1] != 0)
    {
        return 1;
    }

    constexpr auto                         max_sample = std::numeric_limits<std::int16_t>::max();
    const microla::Mat<std::int16_t, 2, 2> large{max_sample, max_sample, -max_sample, -max_sample};
    const microla::Vec<std::int16_t, 2>    full{max_sample, max_sample};
    if (!microla::fixed_point::try_multiply_raw<sample>(large, full, out) || out[0] != max_sample ||
        out[1] != std::numeric_limits<std::int16_t>::min())
    {
        return 2;
    }

    using wide                                        = microfplib::fixed<std::int32_t, 3>;
    constexpr auto                         min_sample = std::numeric_limits<std::int32_t>::min();
    const microla::Mat<std::int32_t, 1, 2> overflow{min_sample, min_sample};
    const microla::Vec<std::int32_t, 2>    values{min_sample, min_sample};
    microla::Vec<std::int32_t, 1>          unchanged{42};
    if (microla::fixed_point::try_multiply_raw<wide>(overflow, values, unchanged) || unchanged[0] != 42)
    {
        return 3;
    }
    if (!check_binary_multiply<microfplib::q7>())
    {
        return 4;
    }
    if (!check_binary_multiply<microfplib::q15>())
    {
        return 5;
    }

    if (!check_binary_multiply<microfplib::q31>())
    {
        return 6;
    }

    // The first row fits. The second row adds two positive 2^62 products.
    const microla::Mat<std::int32_t, 2, 2> q31_overflow{min_sample, 0, min_sample, min_sample};
    microla::Vec<std::int32_t, 2>          q31_unchanged{42, -7};
    if (microla::fixed_point::try_multiply_raw<microfplib::q31>(q31_overflow, values, q31_unchanged) ||
        q31_unchanged[0] != 42 || q31_unchanged[1] != -7)
    {
        return 7;
    }
}
