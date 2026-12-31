// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <cstdint>
#include <gtest/gtest.h>
#include <limits>
#include <microla/microla.hpp>
#include <random>

namespace
{
using microla::Mat;
using microla::Vec;

TEST(ReusableQR, LeastSquaresAndThinFactors)
{
    const Mat<double, 4, 2>         a{{1., 0.}, {1., 1.}, {1., 2.}, {1., 3.}};
    const Vec<double, 4>            b(1., 2., 2., 4.);
    microla::QRSolver<double, 4, 2> solver;
    Vec<double, 2>                  x(9., 9.);
    EXPECT_FALSE(solver.solve(b, x));
    ASSERT_TRUE(solver.factor(a));
    decltype(solver)::Workspace<> scratch{};
    ASSERT_TRUE(solver.solve(b, x, scratch));
    EXPECT_NEAR(x[0], 0.9, 1e-12);
    EXPECT_NEAR(x[1], 0.9, 1e-12);
    const auto residual = a.transpose() * (a * x - b);
    EXPECT_NEAR(residual.length(), 0., 1e-12);
    Mat<double, 4, 2> q;
    Mat<double, 2, 2> r;
    ASSERT_TRUE(solver.unpack(q, r));
    EXPECT_DOUBLE_EQ(r(1, 0), 0.);
    EXPECT_TRUE((q.transpose() * q).is_identity());
    const auto reconstructed = q * r;
    for (std::size_t i = 0; i < 8; ++i)
    {
        EXPECT_NEAR(a.data[i], reconstructed.data[i], 1e-12);
    }
    const Mat<double, 2, 2>        expected{{2., -1.}, {3., 4.}};
    decltype(solver)::Workspace<2> work{};
    Mat<double, 2, 2>              result;
    ASSERT_TRUE(solver.solve(a * expected, result, work));
    for (std::size_t i = 0; i < 4; ++i)
    {
        EXPECT_NEAR(result.data[i], expected.data[i], 1e-12);
    }
    const Mat<double, 4, 2> deficient{{1., 2.}, {2., 4.}, {3., 6.}, {4., 8.}};
    EXPECT_FALSE(solver.factor(deficient));
    const auto previous = x;
    EXPECT_FALSE(solver.solve(b, x));
    EXPECT_EQ(previous, x);
}

TEST(ReusableLDLT, IndefinitePermutationAndMultipleRightHandSides)
{
    const Mat<double, 4, 4>        a{{0., 1., 2., 0.}, {1., 0., 0., 5.}, {2., 0., 0., 1.}, {0., 5., 1., 0.}};
    microla::LDLTSolver<double, 4> solver;
    ASSERT_TRUE(solver.factor(a));
    auto                           rhs = Mat<double, 4, 4>::identity();
    decltype(solver)::Workspace<4> scratch{};
    ASSERT_TRUE(solver.solve(rhs, rhs, scratch));
    EXPECT_TRUE((a * rhs).is_identity());
    const Vec<double, 4> expected(2., -3., 1., 4.);
    auto                 vector = a * expected;
    ASSERT_TRUE(solver.solve(vector, vector));
    for (std::size_t i = 0; i < 4; ++i)
    {
        EXPECT_NEAR(vector[i], expected[i], 1e-12);
    }
    auto asymmetric  = a;
    asymmetric(0, 1) = 2.;
    EXPECT_FALSE(solver.factor(asymmetric));
    EXPECT_FALSE(solver.solve(vector, vector));
    EXPECT_FALSE(solver.factor(Mat<double, 4, 4>::zero()));
}

template<typename Solver>
void check_failure_contract()
{
    Solver solver;
    using Matrix        = Mat<float, 2, 2>;
    auto       rhs      = Matrix::identity();
    const auto original = rhs;
    EXPECT_FALSE(solver.factor(rhs, -1.F));
    EXPECT_FALSE(solver.factor(rhs, std::numeric_limits<float>::quiet_NaN()));
    ASSERT_TRUE(solver.factor(rhs));
    auto invalid  = rhs;
    invalid(1, 1) = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(solver.solve(invalid, rhs));
    EXPECT_EQ(rhs, original);
    EXPECT_FALSE(solver.factor(invalid));
    EXPECT_FALSE(solver.solve(rhs, rhs));
    ASSERT_TRUE(solver.factor(original * std::numeric_limits<float>::min()));
    rhs(1, 1)         = 10.F;
    const auto before = rhs;
    EXPECT_FALSE(solver.solve(rhs, rhs));
    EXPECT_EQ(rhs, before);
    ASSERT_TRUE(solver.factor(original * 1e-25F));
    Vec<float, 2> b(1e-25F, -2e-25F);
    ASSERT_TRUE(solver.solve(b, b));
    EXPECT_FLOAT_EQ(b[0], 1.F);
    EXPECT_FLOAT_EQ(b[1], -2.F);
}

TEST(ReusableSolvers, ScalingAndFailureContracts)
{
    check_failure_contract<microla::QRSolver<float, 2>>();
    check_failure_contract<microla::LDLTSolver<float, 2>>();
}

TEST(ReusableSolvers, SymmetricSystemsWithMixedPivots)
{
    std::mt19937                           generator(42);
    std::uniform_real_distribution<double> value(-2., 2.);
    for (int trial = 0; trial < 128; ++trial)
    {
        Mat<double, 6, 6> a;
        for (auto& element : a.data)
        {
            element = value(generator);
        }
        a = a + a.transpose();
        if (trial % 2 == 0)
        {
            for (std::size_t i = 0; i < 6; ++i)
            {
                a(i, i) = 0.;
            }
        }
        Mat<double, 6, 3> x;
        for (auto& element : x.data)
        {
            element = value(generator);
        }
        const auto                     b = a * x;
        microla::LDLTSolver<double, 6> ldlt;
        microla::QRSolver<double, 6>   qr;
        ASSERT_TRUE(ldlt.factor(a));
        ASSERT_TRUE(qr.factor(a));
        Mat<double, 6, 3> y;
        Mat<double, 6, 3> z;
        ASSERT_TRUE(ldlt.solve(b, y));
        ASSERT_TRUE(qr.solve(b, z));
        for (std::size_t i = 0; i < 18; ++i)
        {
            EXPECT_NEAR(y.data[i], x.data[i], 1e-8);
            EXPECT_NEAR(z.data[i], x.data[i], 1e-8);
        }
    }
}

TEST(StructuredMatrices, ProductsAgreeWithDenseReference)
{
    const Mat<double, 3, 2> a{{1., 2.}, {3., 4.}, {5., 6.}};
    const Vec<double, 2>    weights(0., -3.);
    const Vec<double, 3>    rows(1., 2., -1.);
    const auto              right = Mat<double, 2, 2>::diagonal(weights);
    const auto              left  = Mat<double, 3, 3>::diagonal(rows);
    EXPECT_EQ(a.multiply_diagonal(weights), a * right);
    EXPECT_EQ(a.left_multiply_diagonal(rows), left * a);
    EXPECT_EQ(a.symmetric_product(), a * a.transpose());
    EXPECT_EQ(a.symmetric_product(weights), a * right * a.transpose());
}

TEST(CheckedIntegers, ProductsAndPartialSums)
{
    using Integer            = std::int32_t;
    constexpr Integer high   = std::numeric_limits<Integer>::max();
    constexpr Integer low    = std::numeric_limits<Integer>::min();
    Integer           result = 17;
    EXPECT_FALSE(microla::checked_dot(Vec<Integer, 3>(high, 1, -1), Vec<Integer, 3>(1, 1, 1), result));
    EXPECT_FALSE(microla::checked_dot(Vec<Integer, 2>(low, 0), Vec<Integer, 2>(-1, 0), result));
    EXPECT_EQ(result, 17);
    EXPECT_TRUE(microla::checked_dot(Vec<Integer, 2>(2, 3), Vec<Integer, 2>(4, -1), result));
    EXPECT_EQ(result, 5);
    const Mat<Integer, 2, 2> a{{1, 2}, {3, 4}};
    auto                     b = a;
    ASSERT_TRUE(microla::checked_multiply(a, b, b));
    EXPECT_EQ(b, a * a);
    auto large          = a;
    large(1, 1)         = high;
    const auto original = b;
    EXPECT_FALSE(microla::checked_multiply(large, b, b));
    EXPECT_EQ(original, b);
    Vec<Integer, 2> v(2, 1);
    EXPECT_FALSE(microla::checked_multiply(large, v, v));
    EXPECT_EQ(v, (Vec<Integer, 2>(2, 1)));
    EXPECT_TRUE(microla::checked_multiply(a, v, v));
    EXPECT_EQ(v, (Vec<Integer, 2>(4, 10)));
}

TEST(CheckedIntegers, ElementwiseOperationsAreTransactional)
{
    Vec<unsigned, 2> v(3U, 0U);
    const auto       before = v;
    EXPECT_FALSE(microla::checked_sub(v, Vec<unsigned, 2>(1U, 1U), v));
    EXPECT_EQ(v, before);
    ASSERT_TRUE(microla::checked_add(v, v, v));
    EXPECT_EQ(v[0], 6U);
    Mat<int, 2, 2> a{{1, 2}, {3, std::numeric_limits<int>::max()}};
    const auto     previous = a;
    EXPECT_FALSE(microla::checked_add(a, a, a));
    EXPECT_EQ(a, previous);
    EXPECT_TRUE(microla::checked_sub(a, a, a));
    EXPECT_EQ(a, (Mat<int, 2, 2>::zero()));
}
}  // namespace

#ifndef MICROLA_EMBEDDED
TEST(DecompositionWorkspace, JacobiScratchCanBeReusedAcrossShapes)
{
    using Tall = microla::Mat<double, 4, 2>;
    const Tall         a{{1., 3.}, {2., 4.}, {3., 5.}, {4., 6.}};
    Tall::SVDWorkspace scratch{};
    bool               converged = false;
    const auto [u, s, v]         = a.svd(scratch, 100, 1e-12, &converged);
    ASSERT_TRUE(converged);
    const auto reconstructed        = (u * s).multiply_transpose(v);
    const auto wide                 = a.transpose();
    const auto [left, sigma, right] = wide.svd(scratch, 100, 1e-12, &converged);
    ASSERT_TRUE(converged);
    const auto transposed = (left * sigma).multiply_transpose(right);
    for (std::size_t i = 0; i < 8; ++i)
    {
        EXPECT_NEAR(reconstructed.data[i], a.data[i], 1e-10);
        EXPECT_NEAR(transposed.data[i], wide.data[i], 1e-10);
    }
}
#endif

TEST(ReusableSolvers, RejectWeakPivotsAndAllowExplicitTolerance)
{
    const microla::Mat<double, 2, 2> a{{1., 0.}, {0., 1e-18}};
    microla::QRSolver<double, 2>     qr;
    microla::LDLTSolver<double, 2>   ldlt;
    EXPECT_FALSE(qr.factor(a));
    EXPECT_FALSE(ldlt.factor(a));
    ASSERT_TRUE(qr.factor(a, 1e-20));
    ASSERT_TRUE(ldlt.factor(a, 1e-20));
    auto both = a;
    EXPECT_FALSE(qr.unpack(both, both));
    EXPECT_EQ(both, a);
    ASSERT_TRUE(qr.solve(both, both));
    EXPECT_TRUE(both.is_identity());
    auto rhs = a;
    ASSERT_TRUE(ldlt.solve(rhs, rhs));
    EXPECT_TRUE(rhs.is_identity());
}

TEST(ReusableSolvers, ScaledSingleElement)
{
    const double                     high = std::numeric_limits<double>::max();
    const microla::Mat<double, 1, 1> a{high};
    microla::QRSolver<double, 1>     qr;
    microla::LDLTSolver<double, 1>   ldlt;
    ASSERT_TRUE(qr.factor(a));
    ASSERT_TRUE(ldlt.factor(a));
    microla::Vec<double, 1> x(high);
    ASSERT_TRUE(qr.solve(x, x));
    EXPECT_DOUBLE_EQ(x[0], 1.);
    x[0] = high;
    ASSERT_TRUE(ldlt.solve(x, x));
    EXPECT_DOUBLE_EQ(x[0], 1.);
}

TEST(ReusableSolvers, DirectLUVectorSolvePreservesOutputOnOverflow)
{
    microla::LUSolver<float, 2> solver;
    ASSERT_TRUE(solver.factor(microla::Mat<float, 2, 2>::identity() * std::numeric_limits<float>::min()));
    microla::Vec<float, 2> rhs(1.F, 10.F);
    const auto             original = rhs;
    EXPECT_FALSE(solver.solve(rhs, rhs));
    EXPECT_EQ(rhs, original);
}
