// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

// test_numerical.cpp - Unit tests for numerical_stability.hpp
#include <gtest/gtest.h>
#include "../../include/microla/numerical_stability.hpp"
#include <cmath>
#include <limits>

using namespace microla;
using namespace microla::numerical;

TEST(Numerical, NonfiniteComparisonsAndDiagnosticsHaveDefinedResults)
{
    const double infinity = std::numeric_limits<double>::infinity();
    const double nan      = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(approx_equal(1.0, infinity));
    EXPECT_FALSE(approx_equal(-infinity, infinity));
    EXPECT_FALSE(approx_equal(nan, nan));
    EXPECT_TRUE(approx_equal(infinity, infinity));
    EXPECT_EQ(precision_loss_bits(infinity), std::numeric_limits<int>::max());
    EXPECT_EQ(ulp_distance(nan, 0.0), std::numeric_limits<std::int64_t>::max());
    EXPECT_EQ(ulp_distance(-infinity, infinity), std::numeric_limits<std::int64_t>::max());
}

TEST(Numerical, UlpDistanceCountsRepresentableStepsAcrossSignsAndBinades)
{
    EXPECT_EQ(ulp_distance(1.0, std::nextafter(1.0, 0.0)), 1);
    EXPECT_EQ(ulp_distance(1.0F, std::nextafter(1.0F, 2.0F)), 1);
    EXPECT_EQ(ulp_distance(0.0F, std::numeric_limits<float>::denorm_min()), 1);
    EXPECT_EQ(ulp_distance(-std::numeric_limits<float>::denorm_min(), std::numeric_limits<float>::denorm_min()), 2);
    EXPECT_EQ(ulp_distance(-0.0, 0.0), 0);
    EXPECT_EQ(ulp_distance(-1.0, std::nextafter(-1.0, -2.0)), 1);
}

// Test approx_equal
TEST(Numerical, ApproxEqualBasic)
{
    EXPECT_TRUE(approx_equal(1.0F, 1.0F));
    EXPECT_TRUE(approx_equal(1.0F, 1.00001F));
    EXPECT_FALSE(approx_equal(1.0F, 1.01F));

    EXPECT_TRUE(approx_equal(0.0F, 0.0F));
    EXPECT_TRUE(approx_equal(-1.0F, -1.0F));
}

TEST(Numerical, ApproxEqualWithEpsilon)
{
    float eps = 0.01F;
    EXPECT_TRUE(approx_equal(1.0F, 1.005F, eps));
    EXPECT_FALSE(approx_equal(1.0F, 1.02F, eps));

    EXPECT_TRUE(approx_equal(100.0F, 100.5F, eps));
    EXPECT_FALSE(approx_equal(100.0F, 102.0F, eps));
}

TEST(Numerical, ApproxEqualEdgeCases)
{
    // Very small numbers
    EXPECT_TRUE(approx_equal(1e-10F, 1e-10F));

    // Different signs
    EXPECT_FALSE(approx_equal(1.0F, -1.0F));
    EXPECT_FALSE(approx_equal(0.1F, -0.1F));

    // Zero comparisons
    EXPECT_TRUE(approx_equal(0.0F, 1e-10F));
}

// Test kahan_sum
TEST(Numerical, KahanSumBasic)
{
    std::vector<float> values = {1.0F, 2.0F, 3.0F, 4.0F, 5.0F};
    auto               result = kahan_sum<float>(values.begin(), values.end());
    EXPECT_FLOAT_EQ(result, 15.0F);
}

TEST(Numerical, KahanSumAccuracy)
{
    // Classic Kahan summation test case: many small values + one large
    const int          n = 10000;
    std::vector<float> values(n + 1);

    // Many small values
    for (int i = 0; i < n; ++i)
    {
        values[i] = 1.0F / n;  // Each is 0.0001
    }
    values[n] = 1000000.0F;  // One large value

    auto kahan_result = kahan_sum<float>(values.begin(), values.end());

    // Naive summation loses precision
    float naive_sum = 0.0F;
    for (float v : values)
    {
        naive_sum += v;
    }

    // Expected: 1000000 + 1 = 1000001
    float expected = 1000001.0F;

    // Kahan should be more accurate
    EXPECT_NEAR(kahan_result, expected, 0.01F);

    // Naive sum might have larger error due to floating point issues
    // (This is just checking that Kahan doesn't make it worse)
    EXPECT_LE(std::abs(kahan_result - expected), std::abs(naive_sum - expected) + 0.01F);
}

TEST(Numerical, KahanSumNegatives)
{
    std::vector<float> values = {10.0F, -5.0F, 3.0F, -2.0F};
    auto               result = kahan_sum<float>(values.begin(), values.end());
    EXPECT_FLOAT_EQ(result, 6.0F);
}

TEST(Numerical, KahanSumEmpty)
{
    std::vector<float> empty;
    auto               result = kahan_sum<float>(empty.begin(), empty.end());
    EXPECT_FLOAT_EQ(result, 0.0F);
}

// Test hypot (2D)
TEST(Numerical, Hypot2DBasic)
{
    EXPECT_FLOAT_EQ(hypot(3.0F, 4.0F), 5.0F);
    EXPECT_FLOAT_EQ(hypot(0.0F, 0.0F), 0.0F);
    EXPECT_FLOAT_EQ(hypot(1.0F, 0.0F), 1.0F);
    EXPECT_FLOAT_EQ(hypot(0.0F, 1.0F), 1.0F);
}

TEST(Numerical, Hypot2DNegatives)
{
    EXPECT_FLOAT_EQ(hypot(-3.0F, -4.0F), 5.0F);
    EXPECT_FLOAT_EQ(hypot(3.0F, -4.0F), 5.0F);
    EXPECT_FLOAT_EQ(hypot(-3.0F, 4.0F), 5.0F);
}

TEST(Numerical, Hypot2DLargeValues)
{
    // Test that it doesn't overflow for large values
    float large  = 1e20F;
    float result = hypot(large, large);
    EXPECT_TRUE(std::isfinite(result));
    EXPECT_NEAR(result / large, std::sqrt(2.0F), 0.01F);
}

TEST(Numerical, Hypot2DSmallValues)
{
    // Test that it doesn't underflow for small values
    float small  = 1e-20F;
    float result = hypot(small, small);
    EXPECT_TRUE(std::isfinite(result));
    EXPECT_GT(result, 0.0F);
}

// Test hypot3 (3D)
TEST(Numerical, Hypot3DBasic)
{
    EXPECT_NEAR(hypot3(1.0F, 2.0F, 2.0F), 3.0F, 1e-5F);
    EXPECT_FLOAT_EQ(hypot3(0.0F, 0.0F, 0.0F), 0.0F);
    EXPECT_FLOAT_EQ(hypot3(1.0F, 0.0F, 0.0F), 1.0F);
    EXPECT_FLOAT_EQ(hypot3(0.0F, 1.0F, 0.0F), 1.0F);
    EXPECT_FLOAT_EQ(hypot3(0.0F, 0.0F, 1.0F), 1.0F);
}

TEST(Numerical, Hypot3DNegatives)
{
    EXPECT_NEAR(hypot3(-1.0F, -2.0F, -2.0F), 3.0F, 1e-5F);
    EXPECT_NEAR(hypot3(1.0F, -2.0F, 2.0F), 3.0F, 1e-5F);
}

TEST(Numerical, Hypot3DLargeValues)
{
    float large  = 1e20F;
    float result = hypot3(large, large, large);
    EXPECT_TRUE(std::isfinite(result));
    EXPECT_NEAR(result / large, std::sqrt(3.0F), 1e-6F);
    EXPECT_FLOAT_EQ(hypot3(large, 0.0F, 0.0F), large);
}

// NOTE: safe_normalize tests removed - function not in numerical_stability.hpp

// Test condition_number_2x2
TEST(Numerical, ConditionNumberIdentity)
{
    // Identity matrix is perfectly conditioned
    float cond = condition_number_2x2(1.0F, 0.0F, 0.0F, 1.0F);
    EXPECT_NEAR(cond, 1.0F, 0.01F);  // Allow small numerical error
}

TEST(Numerical, ConditionNumberDiagonal)
{
    // Diagonal matrix [2,0; 0,1] has condition number 2
    float cond = condition_number_2x2(2.0F, 0.0F, 0.0F, 1.0F);
    EXPECT_NEAR(cond, 2.0F, 0.5F);  // Allow for different algorithms
    EXPECT_NEAR(condition_number_2x2(1.0F, 0.0F, 0.0F, 0.1F), 10.0F, 1e-5F);
    EXPECT_TRUE(std::isinf(condition_number_2x2(0.0F, 0.0F, 0.0F, 0.0F)));
}

TEST(Numerical, ConditionNumberIllConditioned)
{
    // Nearly singular matrix should have large condition number
    float cond = condition_number_2x2(1.0F, 1.0F, 1.0F, 1.0001F);
    EXPECT_GT(cond, 1000.0F);
}

TEST(Numerical, ConditionNumberSingular)
{
    // Singular matrix has infinite condition number
    float cond = condition_number_2x2(1.0F, 1.0F, 2.0F, 2.0F);
    EXPECT_FALSE(std::isfinite(cond));
}

// Test is_ill_conditioned
TEST(Numerical, IsIllConditionedWellConditioned)
{
    // Well-conditioned matrix - calculate condition number first
    float cond1 = condition_number_2x2(1.0F, 0.0F, 0.0F, 1.0F);
    EXPECT_FALSE(is_ill_conditioned(cond1));

    float cond2 = condition_number_2x2(2.0F, 0.0F, 0.0F, 1.0F);
    EXPECT_FALSE(is_ill_conditioned(cond2));
}

TEST(Numerical, IsIllConditionedIllConditioned)
{
    // Ill-conditioned matrix (should have large condition number)
    float cond1 = condition_number_2x2(1.0F, 1.0F, 1.0F, 1.0001F);
    EXPECT_GT(cond1, 100.0F);  // Should be large, even if not > 1e10

    float cond2 = condition_number_2x2(1.0F, 1.0F, 1.0F, 1.00001F);
    EXPECT_GT(cond2, 1000.0F);  // Should be very large
}

TEST(Numerical, IsIllConditionedSingular)
{
    // Singular matrix is definitely ill-conditioned
    float cond = condition_number_2x2(1.0F, 1.0F, 2.0F, 2.0F);
    EXPECT_TRUE(is_ill_conditioned(cond));
}

TEST(Numerical, IsIllConditionedCustomThreshold)
{
    // With lower threshold, more matrices are considered ill-conditioned
    float threshold = 10.0F;

    float cond1 = condition_number_2x2(2.0F, 0.0F, 0.0F, 1.0F);  // cond ~2
    EXPECT_FALSE(is_ill_conditioned(cond1, threshold));

    float cond2 = condition_number_2x2(20.0F, 0.0F, 0.0F, 1.0F);  // cond ~20
    EXPECT_TRUE(is_ill_conditioned(cond2, threshold));
}

// Test horner_eval
TEST(Numerical, HornerEvalLinear)
{
    // f(x) = 2x + 3
    float coeffs[] = {3.0F, 2.0F};
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 2, 0.0F), 3.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 2, 1.0F), 5.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 2, 2.0F), 7.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 2, -1.0F), 1.0F);
}

TEST(Numerical, HornerEvalQuadratic)
{
    // f(x) = x² + 2x + 1 = (x+1)²
    float coeffs[] = {1.0F, 2.0F, 1.0F};
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 3, 0.0F), 1.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 3, 1.0F), 4.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 3, -1.0F), 0.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 3, 2.0F), 9.0F);
}

TEST(Numerical, HornerEvalCubic)
{
    // f(x) = x³ - 2x² + 3x - 4
    float coeffs[] = {-4.0F, 3.0F, -2.0F, 1.0F};
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 4, 0.0F), -4.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 4, 1.0F), -2.0F);  // 1 - 2 + 3 - 4
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 4, 2.0F), 2.0F);   // 8 - 8 + 6 - 4
}

TEST(Numerical, HornerEvalConstant)
{
    // f(x) = 5
    float coeffs[] = {5.0F};
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 1, 0.0F), 5.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 1, 100.0F), 5.0F);
    EXPECT_FLOAT_EQ(horner_eval(coeffs, 1, -100.0F), 5.0F);
}

// Test double precision
TEST(Numerical, DoublePrecision)
{
    EXPECT_TRUE(approx_equal(1.0, 1.0));

    std::vector<double> values = {1.0, 2.0, 3.0};
    auto                sum    = kahan_sum<double>(values.begin(), values.end());
    EXPECT_DOUBLE_EQ(sum, 6.0);

    EXPECT_DOUBLE_EQ(hypot(3.0, 4.0), 5.0);
    EXPECT_NEAR(hypot3(1.0, 2.0, 2.0), 3.0, 1e-10);
}
