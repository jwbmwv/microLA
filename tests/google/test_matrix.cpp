// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file test_matrix.cpp
/// @brief Comprehensive tests for Mat<T,R,C> class

#include <microla/microla.hpp>
#include <gtest/gtest.h>
#include <cmath>

using namespace microla;

TEST(MatrixRegressionTest, CheckedInverseHandlesNormOverflowAndAliasing)
{
    const Mat<double, 2, 2> matrix{1e308, 1e308, 1e308, -1e308};
    Mat<double, 2, 2>       inverse;
    ASSERT_TRUE(matrix.inverse_checked(inverse));
    EXPECT_TRUE(inverse.is_finite());
    EXPECT_NEAR(matrix.condition_number(), 2.0, 1e-12);
    auto aliased = matrix;
    ASSERT_TRUE(aliased.inverse_checked(aliased));
    EXPECT_EQ(aliased, inverse);
    const auto product = matrix * inverse;
    EXPECT_NEAR(product(0, 0), 1.0, 1e-12);
    EXPECT_NEAR(product(0, 1), 0.0, 1e-12);
}

template<typename T>
void expect_checked_inverse_distinguishes_singular_and_noisy_observations()
{
    using Matrix = Mat<T, 3, 3>;
    for (const int z : {5, 7})
    {
        const Mat<T, 3, 1> h(1, 3, z);
        const Matrix       singular = h * h.transpose();
        auto               out      = singular;
        EXPECT_FALSE(out.inverse_checked(out));
        EXPECT_EQ(out, singular);
        EXPECT_FALSE(singular.inverse(out));
#ifndef MICROLA_EMBEDDED
        const auto result = singular.inverse_checked();
        ASSERT_TRUE(std::holds_alternative<typename Matrix::InverseError>(result));
        EXPECT_EQ(std::get<typename Matrix::InverseError>(result), Matrix::InverseError::Singular);
#endif
    }

    const Mat<T, 3, 1> h(1, 1, 1);
    const Matrix       noisy = h * h.transpose() + Matrix::identity() * T(0.0001);
    Matrix             out   = Matrix::identity();
    EXPECT_FALSE(noisy.inverse_checked(out, T(1000)));
    EXPECT_EQ(out, Matrix::identity());
#ifndef MICROLA_EMBEDDED
    const auto rejected = noisy.inverse_checked(T(1000));
    ASSERT_TRUE(std::holds_alternative<typename Matrix::InverseError>(rejected));
    EXPECT_EQ(std::get<typename Matrix::InverseError>(rejected), Matrix::InverseError::IllConditioned);
#endif
    ASSERT_TRUE(noisy.inverse_checked(out));
    EXPECT_LT((noisy * out - Matrix::identity()).norm_inf(), T(20000) * std::numeric_limits<T>::epsilon());
}

TEST(MatrixRegressionTest, CheckedInverseDistinguishesSingularAndNoisyObservations)
{
    expect_checked_inverse_distinguishes_singular_and_noisy_observations<float>();
    expect_checked_inverse_distinguishes_singular_and_noisy_observations<double>();
}

template<typename T>
void expect_scale_safe_frobenius_norm()
{
    for (const T scale : {std::numeric_limits<T>::min(), std::numeric_limits<T>::max() / T(4)})
    {
        const auto matrix = Mat<T, 2, 2>::identity() * scale;
        EXPECT_NEAR(matrix.frobenius_norm() / scale, std::sqrt(T(2)), T(4) * std::numeric_limits<T>::epsilon());
    }
}

TEST(MatrixRegressionTest, FrobeniusNormHandlesExtremeScales)
{
    expect_scale_safe_frobenius_norm<float>();
    expect_scale_safe_frobenius_norm<double>();
}

TEST(MatrixRegressionTest, IntegralDeterminantsUseExactFractionFreeElimination)
{
    auto matrix  = Mat<int, 4, 4>::identity();
    matrix(0, 0) = matrix(1, 1) = 2;
    matrix(0, 1) = matrix(1, 0) = 1;
    EXPECT_EQ(matrix.determinant(), 3);
    for (std::size_t col = 0; col < 4; ++col)
    {
        std::swap(matrix(0, col), matrix(1, col));
    }
    EXPECT_EQ(matrix.determinant(), -3);
    for (std::size_t col = 0; col < 4; ++col)
    {
        matrix(2, col) = matrix(3, col);
    }
    EXPECT_EQ(matrix.determinant(), 0);
}

template<std::size_t Rows, std::size_t Inner, std::size_t Columns>
void expect_row_streaming_product_matches_reference()
{
    Mat<float, Rows, Inner>    left;
    Mat<float, Inner, Columns> right;
    for (std::size_t index = 0; index < Rows * Inner; ++index)
    {
        left.data[index] = std::sin(static_cast<float>(index + 1)) * 0.1F;
    }
    for (std::size_t index = 0; index < Inner * Columns; ++index)
    {
        right.data[index] = std::cos(static_cast<float>(index + 1)) * 0.1F;
    }
    const auto actual = left * right;
    for (std::size_t row = 0; row < Rows; ++row)
    {
        for (std::size_t col = 0; col < Columns; ++col)
        {
            double expected = 0;
            for (std::size_t inner = 0; inner < Inner; ++inner)
            {
                expected += static_cast<double>(left(row, inner)) * right(inner, col);
            }
            EXPECT_NEAR(actual(row, col), expected, 1e-6);
        }
    }
}

TEST(MatrixRegressionTest, RowStreamingMultiplicationHandlesRectangularShapesAndTails)
{
    expect_row_streaming_product_matches_reference<2, 3, 5>();
    expect_row_streaming_product_matches_reference<3, 7, 4>();
    expect_row_streaming_product_matches_reference<6, 6, 6>();
    expect_row_streaming_product_matches_reference<33, 31, 35>();
}

#ifndef MICROLA_EMBEDDED
TEST(MatrixRegressionTest, IntegralRankHandlesFractionalMultipliersRowSwapsAndSkippedColumns)
{
    EXPECT_EQ((Mat<int, 2, 2>(2, 4, 1, 2).rank()), 1U);
    const Mat<int, 3, 4> rectangular{{0, 0, 0, 5}, {0, 6, 12, 2}, {0, -3, -6, 4}};
    EXPECT_EQ(rectangular.rank(), 2U);
    EXPECT_EQ(rectangular.transpose().rank(), 2U);
    EXPECT_EQ((Mat<int, 4, 4>::identity() * 65536).rank(), 4U);
    const auto large = std::numeric_limits<std::uint64_t>::max();
    EXPECT_EQ((Mat<std::uint64_t, 2, 2>(large, 0, 0, 1).rank()), 2U);
}

TEST(MatrixRegressionTest, CholeskyRejectsNonfiniteAndAsymmetricInputs)
{
    auto matrix  = Mat<double, 2, 2>::identity();
    matrix(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(matrix.cholesky());
    matrix       = Mat<double, 2, 2>::identity();
    matrix(0, 1) = 0.25;
    EXPECT_FALSE(matrix.cholesky());
    matrix(1, 0) = 0.25;
    ASSERT_TRUE(matrix.cholesky());
}

TEST(MatrixRegressionTest, RankAndQrAreStableAcrossUniformScaling)
{
    for (const double scale : {1e-200, 1e200})
    {
        const Mat<double, 2, 2> matrix{scale, scale, scale, -scale};
        EXPECT_EQ(matrix.rank(), 2U);
        const auto [orthogonal, upper] = matrix.qr();
        EXPECT_TRUE(orthogonal.is_finite());
        EXPECT_TRUE(upper.is_finite());
        const auto product = orthogonal * upper;
        const auto gram    = orthogonal.transpose() * orthogonal;
        for (std::size_t row = 0; row < 2; ++row)
        {
            for (std::size_t col = 0; col < 2; ++col)
            {
                EXPECT_NEAR((product(row, col) - matrix(row, col)) / scale, 0.0, 1e-12);
                EXPECT_NEAR(gram(row, col), row == col ? 1.0 : 0.0, 1e-12);
            }
        }
    }
}
#endif

class MatrixTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        mat2_identity = Mat<float, 2, 2>::identity();
        mat3_identity = Mat<float, 3, 3>::identity();
        mat4_identity = Mat<float, 4, 4>::identity();

        // clang-format off
        mat2_a = Mat<float, 2, 2>({
            {1.0F, 2.0F},
            {3.0F, 4.0F}
        });
        mat2_b = Mat<float, 2, 2>({
            {5.0F, 6.0F},
            {7.0F, 8.0F}
        });

        mat3_a = Mat<float, 3, 3>({
            {1.0F, 2.0F, 3.0F},
            {4.0F, 5.0F, 6.0F},
            {7.0F, 8.0F, 9.0F}
        });
        // clang-format on
    }

    Mat<float, 2, 2> mat2_identity, mat2_a, mat2_b;
    Mat<float, 3, 3> mat3_identity, mat3_a;
    Mat<float, 4, 4> mat4_identity;
    const float      epsilon = 1e-6F;
};

// ===== Construction Tests =====

TEST_F(MatrixTest, DefaultConstructor)
{
    Mat<float, 2, 2> m;
    EXPECT_FLOAT_EQ(m(0, 0), 0.0F);
    EXPECT_FLOAT_EQ(m(1, 1), 0.0F);
}

TEST_F(MatrixTest, InitializerListConstructor)
{
    // clang-format off
    Mat<float, 2, 2> m({
        {1.0F, 2.0F},
        {3.0F, 4.0F}
    });
    // clang-format on
    EXPECT_FLOAT_EQ(m(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(m(0, 1), 2.0F);
    EXPECT_FLOAT_EQ(m(1, 0), 3.0F);
    EXPECT_FLOAT_EQ(m(1, 1), 4.0F);
}

TEST_F(MatrixTest, CopyConstructor)
{
    // clang-format off
    Mat<float, 2, 2> m1({
        {1.0F, 2.0F},
        {3.0F, 4.0F}
    });
    // clang-format on
    Mat<float, 2, 2> m2(m1);
    EXPECT_EQ(m1, m2);
}

TEST_F(MatrixTest, IdentityMatrix)
{
    EXPECT_FLOAT_EQ(mat2_identity(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(mat2_identity(0, 1), 0.0F);
    EXPECT_FLOAT_EQ(mat2_identity(1, 0), 0.0F);
    EXPECT_FLOAT_EQ(mat2_identity(1, 1), 1.0F);
}

// ===== Accessors =====

TEST_F(MatrixTest, ParenthesisOperator)
{
    EXPECT_FLOAT_EQ(mat2_a(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(mat2_a(0, 1), 2.0F);
    EXPECT_FLOAT_EQ(mat2_a(1, 0), 3.0F);
    EXPECT_FLOAT_EQ(mat2_a(1, 1), 4.0F);
}

TEST_F(MatrixTest, RowAccess)
{
    EXPECT_FLOAT_EQ(mat2_a[0][0], 1.0F);
    EXPECT_FLOAT_EQ(mat2_a[0][1], 2.0F);
}

// ===== Arithmetic Operations =====

TEST_F(MatrixTest, Addition)
{
    Mat<float, 2, 2> result = mat2_a + mat2_b;
    EXPECT_FLOAT_EQ(result(0, 0), 6.0F);
    EXPECT_FLOAT_EQ(result(0, 1), 8.0F);
    EXPECT_FLOAT_EQ(result(1, 0), 10.0F);
    EXPECT_FLOAT_EQ(result(1, 1), 12.0F);
}

TEST_F(MatrixTest, Subtraction)
{
    Mat<float, 2, 2> result = mat2_b - mat2_a;
    EXPECT_FLOAT_EQ(result(0, 0), 4.0F);
    EXPECT_FLOAT_EQ(result(0, 1), 4.0F);
    EXPECT_FLOAT_EQ(result(1, 0), 4.0F);
    EXPECT_FLOAT_EQ(result(1, 1), 4.0F);
}

TEST_F(MatrixTest, ScalarMultiplication)
{
    Mat<float, 2, 2> result = mat2_a * 2.0F;
    EXPECT_FLOAT_EQ(result(0, 0), 2.0F);
    EXPECT_FLOAT_EQ(result(0, 1), 4.0F);
    EXPECT_FLOAT_EQ(result(1, 0), 6.0F);
    EXPECT_FLOAT_EQ(result(1, 1), 8.0F);
}

TEST_F(MatrixTest, ScalarDivision)
{
    Mat<float, 2, 2> result = mat2_a / 2.0F;
    EXPECT_FLOAT_EQ(result(0, 0), 0.5F);
    EXPECT_FLOAT_EQ(result(0, 1), 1.0F);
    EXPECT_FLOAT_EQ(result(1, 0), 1.5F);
    EXPECT_FLOAT_EQ(result(1, 1), 2.0F);
}

TEST_F(MatrixTest, MatrixMultiplication)
{
    Mat<float, 2, 2> result = mat2_a * mat2_identity;
    EXPECT_EQ(result, mat2_a);
}

TEST_F(MatrixTest, MatrixVectorMultiplication)
{
    Vec<float, 2> v(1.0F, 2.0F);
    Vec<float, 2> result = mat2_a * v;
    EXPECT_FLOAT_EQ(result[0], 5.0F);   // 1*1 + 2*2
    EXPECT_FLOAT_EQ(result[1], 11.0F);  // 3*1 + 4*2
}

// ===== Transpose =====

TEST_F(MatrixTest, Transpose)
{
    Mat<float, 2, 2> result = mat2_a.transpose();
    EXPECT_FLOAT_EQ(result(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(result(0, 1), 3.0F);
    EXPECT_FLOAT_EQ(result(1, 0), 2.0F);
    EXPECT_FLOAT_EQ(result(1, 1), 4.0F);
}

// ===== Determinant =====

TEST_F(MatrixTest, Determinant2x2)
{
    float det = mat2_a.determinant();
    EXPECT_FLOAT_EQ(det, -2.0F);  // 1*4 - 2*3 = -2
}

TEST_F(MatrixTest, Determinant3x3)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {1.0F, 0.0F, 0.0F},
        {0.0F, 1.0F, 0.0F},
        {0.0F, 0.0F, 1.0F}
    });
    // clang-format on
    float det = m.determinant();
    EXPECT_FLOAT_EQ(det, 1.0F);
}

// ===== Trace =====

TEST_F(MatrixTest, Trace)
{
    float tr = mat2_a.trace();
    EXPECT_FLOAT_EQ(tr, 5.0F);  // 1 + 4
}

// ===== Inverse =====

TEST_F(MatrixTest, InverseIdentity)
{
    Mat<float, 2, 2> inv = mat2_identity.inverse();
    EXPECT_EQ(inv, mat2_identity);
}

TEST_F(MatrixTest, Inverse2x2)
{
    Mat<float, 2, 2> m({4.0F, 7.0F, 2.0F, 6.0F});
    Mat<float, 2, 2> inv     = m.inverse();
    Mat<float, 2, 2> product = m * inv;

    EXPECT_NEAR(product(0, 0), 1.0F, epsilon);
    EXPECT_NEAR(product(0, 1), 0.0F, epsilon);
    EXPECT_NEAR(product(1, 0), 0.0F, epsilon);
    EXPECT_NEAR(product(1, 1), 1.0F, epsilon);
}

// ===== Rotation Matrices =====

TEST_F(MatrixTest, RotationX)
{
    Mat<float, 3, 3> R = Mat<float, 3, 3>::rotation_x(constants::pi<float>() / 2.0F);
    Vec<float, 3>    v(0.0F, 1.0F, 0.0F);
    Vec<float, 3>    rotated = R * v;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 0.0F, epsilon);
    EXPECT_NEAR(rotated[2], 1.0F, epsilon);
}

TEST_F(MatrixTest, RotationY)
{
    Mat<float, 3, 3> R = Mat<float, 3, 3>::rotation_y(constants::pi<float>() / 2.0F);
    Vec<float, 3>    v(1.0F, 0.0F, 0.0F);
    Vec<float, 3>    rotated = R * v;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 0.0F, epsilon);
    EXPECT_NEAR(rotated[2], -1.0F, epsilon);
}

TEST_F(MatrixTest, RotationZ)
{
    Mat<float, 3, 3> R = Mat<float, 3, 3>::rotation_z(constants::pi<float>() / 2.0F);
    Vec<float, 3>    v(1.0F, 0.0F, 0.0F);
    Vec<float, 3>    rotated = R * v;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 1.0F, epsilon);
    EXPECT_NEAR(rotated[2], 0.0F, epsilon);
}

TEST_F(MatrixTest, Rotation2D)
{
    Mat<float, 2, 2> R = Mat<float, 2, 2>::rotation(constants::pi<float>() / 2.0F);
    Vec<float, 2>    v(1.0F, 0.0F);
    Vec<float, 2>    rotated = R * v;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 1.0F, epsilon);
}

TEST_F(MatrixTest, RotationAxisAngle)
{
    Vec<float, 3>    axis(0.0F, 0.0F, 1.0F);
    Mat<float, 3, 3> R = Mat<float, 3, 3>::rotation_axis_angle(axis, constants::pi<float>() / 2.0F);
    Vec<float, 3>    v(1.0F, 0.0F, 0.0F);
    Vec<float, 3>    rotated = R * v;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 1.0F, epsilon);
    EXPECT_NEAR(rotated[2], 0.0F, epsilon);
}

TEST_F(MatrixTest, RotationFromTo)
{
    Vec<float, 3>    from(1.0F, 0.0F, 0.0F);
    Vec<float, 3>    to(0.0F, 1.0F, 0.0F);
    Mat<float, 3, 3> R       = Mat<float, 3, 3>::rotation_from_to(from, to);
    Vec<float, 3>    rotated = R * from;

    EXPECT_NEAR(rotated[0], 0.0F, epsilon);
    EXPECT_NEAR(rotated[1], 1.0F, epsilon);
    EXPECT_NEAR(rotated[2], 0.0F, epsilon);
}

TEST_F(MatrixTest, LookAt)
{
    const Vec3f forward(0, 0, 1);
    const Vec3f up(0, 1, 0);
    EXPECT_TRUE(Mat3f::look_at(forward, up).is_identity(epsilon));
    const Vec3f target(1, 2, 3);
    const Mat3f basis = Mat3f::look_at(target, up);
    EXPECT_NEAR(basis.determinant(), 1.0F, epsilon);
    EXPECT_TRUE((basis * basis.transpose()).is_identity(epsilon));
    EXPECT_LT((basis * target.normalized() - forward).length(), epsilon);
    EXPECT_GT((basis * up)[1], 0.0F);
}

// ===== Euler Angles =====

TEST_F(MatrixTest, EulerAngles)
{
    Mat<float, 3, 3> R     = Mat<float, 3, 3>::rotation_z(constants::pi<float>() / 4.0F);
    Vec<float, 3>    euler = R.euler_angles();

    EXPECT_NEAR(euler[2], constants::pi<float>() / 4.0F, 0.01F);
}

// ===== Block Operations =====

TEST_F(MatrixTest, BlockExtraction)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {1.0F, 2.0F, 3.0F},
        {4.0F, 5.0F, 6.0F},
        {7.0F, 8.0F, 9.0F}
    });
    // clang-format on
    Mat<float, 2, 2> block = m.block<2, 2>(0, 0);

    EXPECT_FLOAT_EQ(block(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(block(0, 1), 2.0F);
    EXPECT_FLOAT_EQ(block(1, 0), 4.0F);
    EXPECT_FLOAT_EQ(block(1, 1), 5.0F);
}

TEST_F(MatrixTest, SetBlock)
{
    Mat<float, 3, 3> m = Mat<float, 3, 3>::zero();
    // clang-format off
    Mat<float, 2, 2> block({
        {1.0F, 2.0F},
        {3.0F, 4.0F}
    });
    // clang-format on
    m.set_block(0, 0, block);

    EXPECT_FLOAT_EQ(m(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(m(0, 1), 2.0F);
    EXPECT_FLOAT_EQ(m(1, 0), 3.0F);
    EXPECT_FLOAT_EQ(m(1, 1), 4.0F);
}

TEST_F(MatrixTest, RowExtraction)
{
    Mat<float, 1, 3> row = mat3_a.row(0);
    EXPECT_FLOAT_EQ(row(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(row(0, 1), 2.0F);
    EXPECT_FLOAT_EQ(row(0, 2), 3.0F);
}

TEST_F(MatrixTest, ColumnExtraction)
{
    Mat<float, 3, 1> col = mat3_a.col(0);
    EXPECT_FLOAT_EQ(col(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(col(1, 0), 4.0F);
    EXPECT_FLOAT_EQ(col(2, 0), 7.0F);
}

// ===== Decompositions =====

#ifndef MICROLA_EMBEDDED
TEST_F(MatrixTest, LUDecomposition)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {2.0F, -1.0F, 0.0F},
        {-1.0F, 2.0F, -1.0F},
        {0.0F, -1.0F, 2.0F}
    });
    // clang-format on
    auto [L, U, P] = m.lu();

    Mat<float, 3, 3> reconstructed = P * L * U;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), m(i, j), epsilon);
        }
    }
}

TEST_F(MatrixTest, QRDecomposition)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {12.0F, -51.0F, 4.0F},
        {6.0F, 167.0F, -68.0F},
        {-4.0F, 24.0F, -41.0F}
    });
    // clang-format on
    auto [Q, R] = m.qr();

    Mat<float, 3, 3> reconstructed = Q * R;
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), m(i, j), 0.01F);
        }
    }
}

#endif

TEST_F(MatrixTest, LatePivotLUAndScaleIndependentInverse)
{
    Mat3f matrix{{4, 1, 1}, {2, 1, 0}, {1, 9, 1}};
#ifndef MICROLA_EMBEDDED
    auto [lower, upper, permutation] = matrix.lu();
    EXPECT_LT((permutation * matrix - lower * upper).norm_inf(), 1e-5F);
#endif
    for (float scale : {1e-20F, 1e-4F, 1e20F})
    {
        auto  scaled = Mat2f::identity() * scale;
        Mat2f checked;
        ASSERT_TRUE(scaled.inverse_checked(checked));
        EXPECT_TRUE((scaled * checked).is_identity(1e-5F));
#ifndef MICROLA_EMBEDDED
        EXPECT_EQ(std::get<Mat2f>(scaled.inverse_checked()), checked);
#endif
    }
    Mat3f separate;
    ASSERT_TRUE(matrix.inverse(separate));
    ASSERT_TRUE(matrix.inverse(matrix));
    EXPECT_LT((matrix - separate).norm_inf(), 1e-5F);
}

TEST_F(MatrixTest, InvalidInverseAndComparison)
{
    auto invalid  = Mat2f::identity();
    invalid(0, 0) = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(invalid == Mat2f::identity());
    EXPECT_FALSE(invalid == invalid);
    EXPECT_FALSE(invalid.is_identity());
    Mat2f result;
    EXPECT_FALSE(invalid.inverse(result));
    Mat2f overflowing{{1, 0}, {0, 1e-40F}};
    EXPECT_FALSE(overflowing.inverse(result));
}

TEST_F(MatrixTest, EigenvaluesInspectEntireLowerTriangle)
{
    Mat3f matrix{{1, 0, 1}, {0, 2, 0}, {1, 0, 3}};
    float values[3];
    ASSERT_TRUE(matrix.eigenvalues_qr(values, 3));
    std::sort(std::begin(values), std::end(values));
    EXPECT_NEAR(values[0], 2.0F - std::sqrt(2.0F), 1e-5F);
    EXPECT_NEAR(values[1], 2.0F, 1e-5F);
    EXPECT_NEAR(values[2], 2.0F + std::sqrt(2.0F), 1e-5F);
    EXPECT_FALSE(matrix.eigenvalues_qr(values, 3, 0));
}

#ifndef MICROLA_EMBEDDED
TEST_F(MatrixTest, CholeskyDecomposition)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {4.0F, 12.0F, -16.0F},
        {12.0F, 37.0F, -43.0F},
        {-16.0F, -43.0F, 98.0F}
    });
    // clang-format on
    auto l_result = m.cholesky();
    if (!l_result)
    {
        FAIL();
    }
    Mat<float, 3, 3> L             = *l_result;
    Mat<float, 3, 3> reconstructed = L * L.transpose();

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), m(i, j), epsilon);
        }
    }
}

TEST_F(MatrixTest, SVDDecomposition)
{
    // clang-format off
    Mat<float, 3, 3> m({
        {3.0F, 2.0F, 2.0F},
        {2.0F, 3.0F, -2.0F},
        {2.0F, -2.0F, 3.0F}
    });
    // clang-format on
    auto  result = m.svd();
    auto& U      = std::get<0>(result);
    auto& S      = std::get<1>(result);
    auto& V      = std::get<2>(result);

    Mat<float, 3, 3> reconstructed = U * S * V.transpose();
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), m(i, j), 0.01F);
        }
    }
}

// ===== Eigenvalues =====

TEST_F(MatrixTest, RectangularAndRankDeficientSVD)
{
    auto verify = [](const auto& matrix)
    {
        bool converged               = false;
        auto [left, singular, right] = matrix.svd(100, 1e-7F, &converged);
        EXPECT_TRUE(converged);
        EXPECT_LT((left * singular * right.transpose() - matrix).norm_inf(), 1e-4F);
        EXPECT_TRUE((left.transpose() * left).is_identity(1e-4F));
        EXPECT_TRUE((right.transpose() * right).is_identity(1e-4F));
    };
    Mat<float, 3, 2> tall{{1, 2}, {3, 4}, {5, 6}};
    verify(tall);
    verify(tall.transpose());
    verify(Mat3f{{1, 2, 3}, {2, 4, 6}, {0, 0, 0}});
    verify(Mat3f::zero());
    bool converged = true;
    (void)tall.svd(0, 1e-7F, &converged);
    EXPECT_FALSE(converged);
}
#endif

TEST_F(MatrixTest, EigenvaluesBufferOverload)
{
    Mat<float, 3, 3> m              = Mat<float, 3, 3>::identity();
    float            eigenvalues[3] = {};

    ASSERT_TRUE(m.eigenvalues_qr(eigenvalues, 3));
    for (float ev : eigenvalues)
    {
        EXPECT_NEAR(ev, 1.0F, 0.01F);
    }
}

#if MICROLA_HAS_DYNAMIC_ALLOC
TEST_F(MatrixTest, Eigenvalues)
{
    Mat<float, 3, 3> m                  = Mat<float, 3, 3>::identity();
    auto             eigenvalues_result = m.eigenvalues_qr();
    ASSERT_TRUE(std::holds_alternative<std::vector<float>>(eigenvalues_result));
    const auto& eigenvalues = std::get<std::vector<float>>(eigenvalues_result);

    EXPECT_EQ(eigenvalues.size(), 3);
    for (float ev : eigenvalues)
    {
        EXPECT_NEAR(ev, 1.0F, 0.01F);
    }
}
#endif

// ===== Norms =====

TEST_F(MatrixTest, FrobeniusNorm)
{
    // clang-format off
    Mat<float, 2, 2> m({
        {1.0F, 2.0F},
        {3.0F, 4.0F}
    });
    // clang-format on
    float norm = m.frobenius_norm();
    EXPECT_NEAR(norm, std::sqrt(30.0F), epsilon);
    Mat<double, 2, 2> precise{{1, 2}, {3, 4}};
    EXPECT_NEAR(precise.frobenius_norm(), std::sqrt(30.0), 1e-12);
}

TEST_F(MatrixTest, InfinityNorm)
{
    // clang-format off
    Mat<float, 2, 2> m({
        {1.0F, 2.0F},
        {3.0F, 4.0F}
    });
    // clang-format on
    float norm = m.infinity_norm();
    EXPECT_FLOAT_EQ(norm, 7.0F);  // max row sum: |3| + |4| = 7
}

TEST_F(MatrixTest, OneNorm)
{
    Mat<float, 2, 2> m({1.0F, 2.0F, 3.0F, 4.0F});
    float            norm = m.one_norm();
    EXPECT_FLOAT_EQ(norm, 6.0F);  // max col sum: |2| + |4| = 6
}

TEST_F(MatrixTest, ConditionNumber)
{
    // clang-format off
    Mat<float, 2, 2> m({
        {1.0F, 0.0F},
        {0.0F, 1.0F}
    });
    // clang-format on
    float cond = m.condition_number();
    EXPECT_NEAR(cond, 1.0F, epsilon);
}

// ===== Pseudoinverse =====

#ifndef MICROLA_EMBEDDED
TEST_F(MatrixTest, Pseudoinverse)
{
    // clang-format off
    Mat<float, 2, 3> m({
        {1.0F, 0.0F, 0.0F},
        {0.0F, 1.0F, 0.0F}
    });
    // clang-format on
    Mat<float, 3, 2> pinv = m.pseudoinverse();

    Mat<float, 2, 2> product = m * pinv;
    EXPECT_NEAR(product(0, 0), 1.0F, 0.01F);
    EXPECT_NEAR(product(1, 1), 1.0F, 0.01F);
}
TEST_F(MatrixTest, CheckedPseudoinverseReportsFailuresAndPreservesOutput)
{
    Mat<double, 2, 2> matrix({{1.0, 2.0}, {3.0, 4.0}});
    Mat<double, 2, 2> out = Mat<double, 2, 2>::identity();
    EXPECT_FALSE(matrix.pseudoinverse_checked(out, 1e-9, 0));
    EXPECT_TRUE(out.is_identity());
    EXPECT_FALSE(matrix.pseudoinverse_checked(out, -1.0));
    EXPECT_TRUE(out.is_identity());
    const double            max = std::numeric_limits<double>::max();
    const Mat<double, 2, 2> too_large({{max, max}, {max, max}});
    EXPECT_FALSE(too_large.pseudoinverse_checked(out));
    EXPECT_TRUE(out.is_identity());
    matrix(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(matrix.pseudoinverse_checked(out));
    EXPECT_TRUE(out.is_identity());
#if MICROLA_HAS_EXCEPTIONS
    EXPECT_THROW((void)matrix.pseudoinverse(), std::runtime_error);
#endif
}

TEST_F(MatrixTest, CheckedPseudoinverseTallMatrix)
{
    Mat<double, 3, 2> matrix({{1.0, 0.0}, {0.0, 2.0}, {0.0, 0.0}});
    Mat<double, 2, 3> out;
    ASSERT_TRUE(matrix.pseudoinverse_checked(out));
    EXPECT_NEAR(out(0, 0), 1.0, 1e-10);
    EXPECT_NEAR(out(1, 1), 0.5, 1e-10);
    EXPECT_NEAR(out(0, 2), 0.0, 1e-10);
    EXPECT_NEAR(out(1, 2), 0.0, 1e-10);
}

TEST_F(MatrixTest, CheckedPseudoinverseRankDeficientAndAliased)
{
    Mat<double, 2, 2> matrix({{1.0, 2.0}, {2.0, 4.0}});
    const auto        original = matrix;
    ASSERT_TRUE(matrix.pseudoinverse_checked(matrix));
    const auto reconstructed = original * matrix * original;
    for (std::size_t i = 0; i < 2; ++i)
    {
        for (std::size_t j = 0; j < 2; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), original(i, j), 1e-8);
        }
    }
}

#endif

// ===== Static Factory Methods =====

TEST_F(MatrixTest, Zero)
{
    Mat<float, 2, 2> m = Mat<float, 2, 2>::zero();
    for (int i = 0; i < 2; ++i)
    {
        for (int j = 0; j < 2; ++j)
        {
            EXPECT_FLOAT_EQ(m(i, j), 0.0F);
        }
    }
}

TEST_F(MatrixTest, Ones)
{
    Mat<float, 2, 2> m = Mat<float, 2, 2>::ones();
    for (int i = 0; i < 2; ++i)
    {
        for (int j = 0; j < 2; ++j)
        {
            EXPECT_FLOAT_EQ(m(i, j), 1.0F);
        }
    }
}

TEST_F(MatrixTest, Diagonal)
{
    Vec<float, 3>    diag(1.0F, 2.0F, 3.0F);
    Mat<float, 3, 3> m = Mat<float, 3, 3>::diagonal(diag);

    EXPECT_FLOAT_EQ(m(0, 0), 1.0F);
    EXPECT_FLOAT_EQ(m(1, 1), 2.0F);
    EXPECT_FLOAT_EQ(m(2, 2), 3.0F);
    EXPECT_FLOAT_EQ(m(0, 1), 0.0F);
}

// ===== Comparison Tests =====

TEST_F(MatrixTest, Equality)
{
    Mat<float, 2, 2> m1({1.0F, 2.0F, 3.0F, 4.0F});
    Mat<float, 2, 2> m2({1.0F, 2.0F, 3.0F, 4.0F});
    EXPECT_TRUE(m1 == m2);
}

TEST_F(MatrixTest, Inequality)
{
    EXPECT_TRUE(mat2_a != mat2_b);
}

TEST_F(MatrixTest, IsIdentity)
{
    Mat<float, 3, 3> exact_identity  = Mat<float, 3, 3>::identity();
    Mat<float, 3, 3> nearly_identity = Mat<float, 3, 3>::identity();
    Mat<float, 3, 3> not_identity    = Mat<float, 3, 3>::identity();

    nearly_identity(0, 1) = 2e-7F;
    not_identity(1, 2)    = 1e-3F;

    EXPECT_TRUE(exact_identity.is_identity());
    EXPECT_TRUE(nearly_identity.is_identity());
    EXPECT_FALSE(not_identity.is_identity());
}

// ===== Type Tests =====

TEST(MatrixTypeTest, IntegerMatrix)
{
    Mat<int, 2, 2> m({1, 2, 3, 4});
    EXPECT_EQ(m(0, 0), 1);
    EXPECT_EQ(m(1, 1), 4);
}

TEST(MatrixTypeTest, DoubleMatrix)
{
    Mat<double, 2, 2> m({1.0, 2.0, 3.0, 4.0});
    EXPECT_DOUBLE_EQ(m(0, 0), 1.0);
}

// ===== Non-square Matrices =====

TEST(MatrixNonSquareTest, RectangularMatrix)
{
    Mat<float, 2, 3> m({1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F});
    EXPECT_FLOAT_EQ(m(0, 2), 3.0F);
    EXPECT_FLOAT_EQ(m(1, 2), 6.0F);
}

TEST(MatrixNonSquareTest, RectangularMultiplication)
{
    Mat<float, 2, 3> A({1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F});
    Mat<float, 3, 2> B({1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F});
    Mat<float, 2, 2> C = A * B;

    EXPECT_FLOAT_EQ(C(0, 0), 22.0F);
    EXPECT_FLOAT_EQ(C(0, 1), 28.0F);
}

// ===== Edge Cases =====

TEST(MatrixEdgeCaseTest, 1x1Matrix)
{
    Mat<float, 1, 1> m({42.0F});
    EXPECT_FLOAT_EQ(m(0, 0), 42.0F);
    EXPECT_FLOAT_EQ(m.determinant(), 42.0F);
}

TEST(MatrixEdgeCaseTest, LargeMatrix)
{
    Mat<float, 10, 10> m = Mat<float, 10, 10>::identity();
    EXPECT_FLOAT_EQ(m(5, 5), 1.0F);
    EXPECT_FLOAT_EQ(m(5, 6), 0.0F);
}

template<class M>
concept HasLU = requires(M m) { m.lu(); };
static_assert(!HasLU<microla::Mat<int, 2, 2>>);

TEST(LinearSolve, PivotReuseAliasingAndFailure)
{
    using Matrix = microla::Mat<double, 2, 2>;
    using Vector = microla::Vec<double, 2>;
    const Matrix                 a({{0., 2.}, {3., 1.}});
    Vector                       b(4., 5.);
    microla::LUSolver<double, 2> solver;
    EXPECT_FALSE(solver.solve(b, b));
    ASSERT_TRUE(a.solve(b, b));
    EXPECT_DOUBLE_EQ(b[0], 1.);
    EXPECT_DOUBLE_EQ(b[1], 2.);
    ASSERT_TRUE(solver.factor(a));
    Matrix rhs = Matrix::identity();
    ASSERT_TRUE(solver.solve(rhs, rhs));
    EXPECT_TRUE((a * rhs).is_identity());
    ASSERT_TRUE(solver.solve(b, b));
    EXPECT_DOUBLE_EQ(b[0], 0.5);
    EXPECT_DOUBLE_EQ(b[1], 0.5);
    EXPECT_FALSE(solver.factor(Matrix::zero()));
    EXPECT_FALSE(solver.solve(b, b));
    EXPECT_DOUBLE_EQ(b[0], 0.5);
    const auto before = rhs;
    EXPECT_FALSE(Matrix::zero().solve(rhs, rhs));
    EXPECT_EQ(before, rhs);
}

TEST(LinearSolve, CholeskyReuseAndInvalidation)
{
    using Matrix = microla::Mat<double, 2, 2>;
    microla::CholeskySolver<double, 2> solver;
    const Matrix                       a({{4., 2.}, {2., 5.}});
    ASSERT_TRUE(solver.factor(a));
    microla::Vec<double, 2> b(8., 12.);
    ASSERT_TRUE(solver.solve(b, b));
    EXPECT_DOUBLE_EQ(b[0], 1.);
    EXPECT_DOUBLE_EQ(b[1], 2.);
    Matrix rhs = Matrix::identity();
    ASSERT_TRUE(solver.solve(rhs, rhs));
    EXPECT_TRUE((a * rhs).is_identity());
    EXPECT_FALSE(solver.factor(Matrix::zero()));
    EXPECT_FALSE(solver.solve(b, b));
    EXPECT_DOUBLE_EQ(b[0], 1.);
}

TEST(LinearSolve, RectangularRightHandSideIsCommittedOnlyOnSuccess)
{
    const microla::Mat<double, 2, 2> a({{2., 1.}, {1., 3.}});
    using Batch = microla::Mat<double, 2, 3>;
    const Batch expected({{1., 2., 3.}, {4., 5., 6.}});
    Batch       rhs = a * expected;
    ASSERT_TRUE(a.solve(rhs, rhs));
    EXPECT_EQ(rhs, expected);

    rhs(1, 2) = std::numeric_limits<double>::infinity();
    Batch out = expected;
    EXPECT_FALSE(a.solve(rhs, out));
    EXPECT_EQ(out, expected);
    microla::CholeskySolver<double, 2> solver;
    ASSERT_TRUE(solver.factor(a));
    EXPECT_FALSE(solver.solve(rhs, out));
    EXPECT_EQ(out, expected);
}

TEST(MatrixRegressionTest, RectangularTransposeProduct)
{
    const Mat<double, 2, 3> left{{2., 3., 4.}, {5., 6., 7.}};
    const Mat<double, 4, 3> right{{1., -2., 0.}, {3., 2., 1.}, {4., 5., 6.}, {7., 8., -9.}};
    EXPECT_EQ(left.multiply_transpose(right), left * right.transpose());
    EXPECT_EQ(left.multiply_transpose(left), left * left.transpose());
}

TEST(LinearSolve, CheckedCholeskySupportsAliasingAndRejectsInvalidInput)
{
    using Matrix = Mat<float, 2, 2>;
    Matrix       coefficients{{4.F, 2.F}, {2.F, 5.F}};
    const Matrix original = coefficients;
    ASSERT_TRUE(coefficients.cholesky_checked(coefficients));
    EXPECT_EQ(coefficients.multiply_transpose(coefficients), original);
    const Matrix factor = coefficients;
    Matrix       invalid{{1.F, 2.F}, {2.F, 1.F}};
    EXPECT_FALSE(invalid.cholesky_checked(coefficients));
    EXPECT_EQ(coefficients, factor);
    invalid(0, 1) = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(invalid.cholesky_checked(coefficients));
    EXPECT_EQ(coefficients, factor);
}
