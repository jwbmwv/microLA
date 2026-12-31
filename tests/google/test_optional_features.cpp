// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <microla/compiler_features.hpp>
#include <microla/matrix.hpp>

TEST(OptionalLanguageFeatures, IfConstevalSelectsCompileTimeAndRuntimePaths)
{
    constexpr auto select_path = []() constexpr
    {
        MICROLA_IF_CONSTEVAL
        {
            return 1;
        }
        return 2;
    };

    constexpr auto constexpr23_path = []() MICROLA_CONSTEXPR23 { return 3; };
    static_assert(select_path() == 1);
    static_assert(constexpr23_path() == 3);
    EXPECT_EQ(select_path(), 2);
    EXPECT_EQ(constexpr23_path(), 3);

#if defined(__cpp_if_consteval) && (__cpp_if_consteval >= 202106L)
    EXPECT_EQ(MICROLA_HAS_IF_CONSTEVAL, 1);
#else
    EXPECT_EQ(MICROLA_HAS_IF_CONSTEVAL, 0);
#endif
}

#if MICROLA_HAS_CONSTEXPR_CMATH
TEST(OptionalLanguageFeatures, ConstexprMathEnablesCompileTimeRotation)
{
    constexpr auto rotation = microla::Mat<float, 3, 3>::rotation_z(0.25F);
    static_assert(rotation(0, 0) > 0.96F && rotation(0, 0) < 0.97F);
    static_assert(rotation(1, 0) > 0.24F && rotation(1, 0) < 0.25F);

    EXPECT_NEAR(rotation(0, 0), 0.9689124F, 0.00001F);
    EXPECT_NEAR(rotation(1, 0), 0.2474040F, 0.00001F);
}
#endif
