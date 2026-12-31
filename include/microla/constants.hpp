// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file constants.hpp
/// @brief Mathematical constants with C++20-C++26 optimizations
/// @details Provides compile-time mathematical constants for various numeric types.
///          This header is independent and can be used by any component.

#pragma once

#ifndef MICROLA_CONSTANTS_HPP
#define MICROLA_CONSTANTS_HPP

#include <cstdint>
#include <limits>
#include <numbers>
#include <type_traits>

#include "compiler_features.hpp"

/// @namespace constants
/// @brief Mathematical constants for common calculations
/// @details Constants are exposed as inline variable templates and remain
///          callable via proxy operator(), so both constants::pi<T> and
///          constants::pi<T>() are supported.
namespace microla
{
namespace constants
{
namespace detail
{
/// @brief Evaluate pi in the requested numeric type.
/// @tparam T Numeric result type.
/// @return Pi converted to T, using the standard-library constant for floating-point types.
template<typename T>
constexpr auto pi_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::pi_v<T>;
    }
    return static_cast<T>(std::numbers::pi_v<long double>);
}

/// @brief Evaluate the angle of one full revolution.
/// @tparam T Numeric result type.
/// @return Two times pi in radians, converted to T.
template<typename T>
constexpr auto two_pi_value() noexcept -> T
{
    return T(6.28318530717958647692);
}

/// @brief Evaluate the angle of a quarter revolution.
/// @tparam T Numeric result type.
/// @return Pi divided by two in radians, converted to T.
template<typename T>
constexpr auto half_pi_value() noexcept -> T
{
    return T(1.57079632679489661923);
}

/// @brief Evaluate the angle of an eighth revolution.
/// @tparam T Numeric result type.
/// @return Pi divided by four in radians, converted to T.
template<typename T>
constexpr auto quarter_pi_value() noexcept -> T
{
    return T(0.78539816339744830962);
}

/// @brief Evaluate Euler's number in the requested numeric type.
/// @tparam T Numeric result type.
/// @return The base of natural logarithms, converted to T.
template<typename T>
constexpr auto e_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::e_v<T>;
    }
    return static_cast<T>(std::numbers::e_v<long double>);
}

/// @brief Evaluate the golden ratio in the requested numeric type.
/// @tparam T Numeric result type.
/// @return The golden ratio, converted to T.
template<typename T>
constexpr auto golden_ratio_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::phi_v<T>;
    }
    return static_cast<T>(std::numbers::phi_v<long double>);
}

/// @brief Evaluate the square root of two.
/// @tparam T Numeric result type.
/// @return The positive square root of two, converted to T.
template<typename T>
constexpr auto sqrt2_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::sqrt2_v<T>;
    }
    return static_cast<T>(std::numbers::sqrt2_v<long double>);
}

/// @brief Evaluate the square root of three.
/// @tparam T Numeric result type.
/// @return The positive square root of three, converted to T.
template<typename T>
constexpr auto sqrt3_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::sqrt3_v<T>;
    }
    return static_cast<T>(std::numbers::sqrt3_v<long double>);
}

/// @brief Evaluate the natural logarithm of two.
/// @tparam T Numeric result type.
/// @return The natural logarithm of two, converted to T.
template<typename T>
constexpr auto ln2_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::ln2_v<T>;
    }
    return static_cast<T>(std::numbers::ln2_v<long double>);
}

/// @brief Evaluate the natural logarithm of ten.
/// @tparam T Numeric result type.
/// @return The natural logarithm of ten, converted to T.
template<typename T>
constexpr auto ln10_value() noexcept -> T
{
    if constexpr (std::is_floating_point_v<T>)
    {
        return std::numbers::ln10_v<T>;
    }
    return static_cast<T>(std::numbers::ln10_v<long double>);
}

/// @brief Evaluate the relaxed single-precision comparison tolerance.
/// @return Eight times float machine epsilon.
constexpr auto epsilon_f_value() noexcept -> float
{
    return std::numeric_limits<float>::epsilon() * 8.0F;  // ≈ 9.5e-7
}

/// @brief Evaluate the relaxed double-precision comparison tolerance.
/// @return 4.5 million times double machine epsilon, approximately 1e-9.
constexpr auto epsilon_d_value() noexcept -> double
{
    return std::numeric_limits<double>::epsilon() * 4.5e6;  // ≈ 1e-9 (relaxed from 1e-12)
}

/// @brief Evaluate the generic comparison tolerance.
/// @tparam T Numeric type whose machine epsilon is used.
/// @return One hundred times the machine epsilon of T.
template<typename T>
constexpr auto epsilon_value() noexcept -> T
{
    return std::numeric_limits<T>::epsilon() * T(100);
}

/// @brief Evaluate the degrees-to-radians conversion factor.
/// @tparam T Numeric result type.
/// @return Pi divided by 180, converted to T.
template<typename T>
constexpr auto deg_to_rad_value() noexcept -> T
{
    return T(0.01745329251994329577);
}

/// @brief Evaluate the radians-to-degrees conversion factor.
/// @tparam T Numeric result type.
/// @return 180 divided by pi, converted to T.
template<typename T>
constexpr auto rad_to_deg_value() noexcept -> T
{
    return T(57.29577951308232087680);
}

/// @brief Evaluate standard gravitational acceleration.
/// @tparam T Numeric result type.
/// @return 9.80665 metres per second squared, converted to T.
template<typename T>
constexpr auto gravity_value() noexcept -> T
{
    return T(9.80665);
}

/// @brief Evaluate the speed of light in vacuum.
/// @tparam T Numeric result type.
/// @return 299792458 metres per second, converted to T.
template<typename T>
constexpr auto speed_of_light_value() noexcept -> T
{
    return T(299792458.0);
}

/// @brief Expose a constant through both conversion and function-call syntax.
/// @tparam T Numeric value type.
/// @tparam Fn Function that evaluates the constant without arguments.
template<typename T, T (*Fn)()>
struct ConstantProxy
{
    /// @brief Invoke the constant as a function.
    /// @return Constant value.
    constexpr auto operator()() const noexcept -> T { return Fn(); }
    /// @brief Implicit conversion to the constant value.
    /// @return The numeric value produced by Fn.
    constexpr operator T() const noexcept { return Fn(); }  // NOLINT(hicpp-explicit-conversions)
};
}  // namespace detail

/// @brief Pi (π) - Ratio of circle's circumference to diameter
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::pi_value<T>> pi{};

/// @brief Two times Pi (2π)
/// @tparam T Numeric type (default: double)
/// @details Used for full circle calculations (360 degrees = 2π radians)
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::two_pi_value<T>> two_pi{};

/// @brief Half Pi (π/2)
/// @tparam T Numeric type (default: double)
/// @details 90 degrees in radians
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::half_pi_value<T>> half_pi{};

/// @brief Quarter Pi (π/4)
/// @tparam T Numeric type (default: double)
/// @details 45 degrees in radians
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::quarter_pi_value<T>> quarter_pi{};

/// @brief Euler's number (e) - Base of natural logarithms
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::e_value<T>> e{};

/// @brief Golden ratio (φ) - (1 + √5) / 2
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::golden_ratio_value<T>> golden_ratio{};

/// @brief Square root of 2 (√2)
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::sqrt2_value<T>> sqrt2{};

/// @brief Square root of 3 (√3)
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::sqrt3_value<T>> sqrt3{};

/// @brief Natural logarithm of 2 (ln(2))
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::ln2_value<T>> ln2{};

/// @brief Natural logarithm of 10 (ln(10))
/// @tparam T Numeric type (default: double)
/// @details Precision: 20 decimal places
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::ln10_value<T>> ln10{};

/// @brief Default epsilon for floating-point comparisons (float)
/// @details Scaled machine epsilon (~8x) for practical comparison tolerance.
///          Use for approximate equality: abs(a - b) < epsilon_f()
inline constexpr detail::ConstantProxy<float, detail::epsilon_f_value> epsilon_f{};

/// @brief Default epsilon for floating-point comparisons (double)
/// @details Scaled machine epsilon (~4.5e6x) for practical comparison tolerance.
///          Use for approximate equality: abs(a - b) < epsilon_d()
inline constexpr detail::ConstantProxy<double, detail::epsilon_d_value> epsilon_d{};

/// @brief Default epsilon for floating-point comparisons (generic)
/// @tparam T Numeric type (default: double)
/// @details Scaled machine epsilon for practical comparison tolerance.
///          Uses 100x machine epsilon for both float and double.
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::epsilon_value<T>> epsilon{};

// ==================== Conversion Factors ====================

/// @brief Degrees to radians multiplier (π/180)
/// @tparam T Numeric type (default: double)
/// @details Multiply degrees by this to get radians
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::deg_to_rad_value<T>> deg_to_rad{};

/// @brief Radians to degrees multiplier (180/π)
/// @tparam T Numeric type (default: double)
/// @details Multiply radians by this to get degrees
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::rad_to_deg_value<T>> rad_to_deg{};

// ==================== Physical Constants (Optional - Commonly Used in Embedded) ====================

/// @brief Gravity acceleration at Earth's surface (m/s²)
/// @tparam T Numeric type (default: double)
/// @details Standard gravity: 9.80665 m/s²
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::gravity_value<T>> gravity{};

/// @brief Speed of light in vacuum (m/s)
/// @tparam T Numeric type (default: double)
/// @details Exact value: 299,792,458 m/s
template<typename T = double>
inline constexpr detail::ConstantProxy<T, detail::speed_of_light_value<T>> speed_of_light{};

}  // namespace constants
}  // namespace microla

#endif  // MICROLA_CONSTANTS_HPP
