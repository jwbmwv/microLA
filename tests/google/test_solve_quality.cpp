// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <microla/microla.hpp>
#include <cstdint>
#include <limits>

namespace
{
using microla::Mat;
using microla::Vec;

TEST(PivotedQR, RankPermutationAndLeastSquares)
{
    microla::PivotedQRSolver<double, 4, 3> qr;
    EXPECT_EQ(qr.rank(), 0U);
    const Mat<double, 4, 3> a{{1., 0., 0.}, {0., 4., 0.}, {0., 0., 16.}, {1., 0., 0.}};
    ASSERT_TRUE(qr.factor(a));
    EXPECT_EQ(qr.rank(), 3U);
    const auto order = qr.permutation();
    EXPECT_EQ(order[0], 2U);
    Mat<double, 4, 3> q;
    Mat<double, 3, 3> r;
    ASSERT_TRUE(qr.unpack(q, r));
    const auto reconstructed = q * r;
    for (std::size_t i = 0; i < 4; ++i)
    {
        for (std::size_t j = 0; j < 3; ++j)
        {
            EXPECT_NEAR(reconstructed(i, j), a(i, order[j]), 1e-12);
        }
    }
    Vec<double, 3>       x;
    const Vec<double, 4> rhs(2., 8., 48., 6.);
    ASSERT_TRUE(qr.solve(rhs, x));
    EXPECT_NEAR(x[0], 4., 1e-12);
    EXPECT_NEAR(x[1], 2., 1e-12);
    EXPECT_NEAR(x[2], 3., 1e-12);
    const Mat<double, 4, 3> deficient{{0., 1., 1.}, {0., 2., 0.}, {0., 1., 1.}, {0., 0., 0.}};
    EXPECT_FALSE(qr.factor(deficient));
    EXPECT_EQ(qr.rank(), 2U);
    const auto previous = x;
    EXPECT_FALSE(qr.solve(rhs, x));
    EXPECT_EQ(previous, x);
    EXPECT_FALSE(qr.factor(a, -1.));
    EXPECT_EQ(qr.rank(), 0U);
}

TEST(PivotedQR, MultiplePermutationsAndBatchAliasing)
{
    microla::PivotedQRSolver<double, 3> qr;
    const Mat<double, 3, 3>             a{{1., 0., 0.}, {0., 10., 0.}, {0., 0., 4.}};
    ASSERT_TRUE(qr.factor(a));
    const std::array<std::size_t, 3> expected{1, 2, 0};
    EXPECT_EQ(qr.permutation(), expected);
    auto                       rhs = a;
    decltype(qr)::Workspace<3> work{};
    ASSERT_TRUE(qr.solve(rhs, rhs, work));
    EXPECT_TRUE(rhs.is_identity());
    EXPECT_FALSE(qr.factor(a, 0.15));
    EXPECT_EQ(qr.rank(), 2U);
}

TEST(SolveQuality, ScaledConditionAndError)
{
    using Matrix = Mat<double, 2, 2>;
    microla::LUSolver<double, 2> solver;
    const Vec<double, 2>         x(1., 1.);
    for (const double scale : {1e-300, 1., 1e300})
    {
        const Matrix a{{scale, 0.}, {0., scale * 0.25}};
        ASSERT_TRUE(solver.factor(a));
        EXPECT_NEAR(microla::reciprocal_condition(a, solver), 0.25, 1e-15);
        EXPECT_EQ(microla::backward_error(a, a * x, x), 0.);
        EXPECT_NEAR(microla::backward_error(a, Vec<double, 2>(scale, 0.), x), 0.125, 1e-15);
    }
    const Matrix zero{};
    EXPECT_FALSE(solver.factor(zero));
    EXPECT_EQ(microla::reciprocal_condition(Matrix::identity(), solver), 0.);
    EXPECT_EQ(microla::backward_error(zero, Vec<double, 2>::zero(), x), 0.);
    const auto high = std::numeric_limits<double>::max();
    EXPECT_NEAR(microla::backward_error(Matrix::identity() * high, Vec<double, 2>(high, high), Vec<double, 2>(2., 2.)),
                1. / 3., 1e-15);
    auto invalid = x;
    invalid[0]   = std::numeric_limits<double>::infinity();
    EXPECT_TRUE(std::isinf(microla::backward_error(Matrix::identity(), invalid, x)));
}

TEST(SolveQuality, RefinementCommitsOnlyImprovingSteps)
{
    using Matrix = Mat<float, 3, 3>;
    const Matrix                      a{{98.F, 104.F, 51.F}, {104.F, 195.F, 123.F}, {51.F, 123.F, 275.F}};
    const Vec<float, 3>               b(-15.F, -5.F, 9.F);
    microla::CholeskySolver<float, 3> solver;
    ASSERT_TRUE(solver.factor(a));
    Vec<float, 3> initial;
    ASSERT_TRUE(solver.solve(b, initial));
    auto refined = b;
    ASSERT_TRUE(microla::solve_refined(a, solver, refined, refined, 0));
    EXPECT_EQ(initial, refined);
    ASSERT_TRUE(microla::solve_refined(a, solver, b, refined));
    EXPECT_LT(microla::backward_error(a, b, refined), microla::backward_error(a, b, initial));
    const auto previous = refined;
    EXPECT_FALSE(microla::solve_refined(a, solver, b, refined, 1, -1.F));
    EXPECT_FALSE(solver.factor(Matrix::zero()));
    EXPECT_FALSE(microla::solve_refined(a, solver, b, refined));
    EXPECT_EQ(previous, refined);
}

TEST(WideInteger, WidenBeforeMultiplication)
{
    using Small = std::int16_t;
    using Wide  = std::int64_t;
    const Vec<Small, 3> v(30000, 30000, 30000);
    Wide                sum = 0;
    ASSERT_TRUE(microla::checked_dot<Wide>(v, v, sum));
    EXPECT_EQ(sum, 2700000000LL);
    std::int32_t small = 7;
    EXPECT_FALSE(microla::checked_dot(v, v, small));
    EXPECT_EQ(small, 7);
    const Mat<Small, 2, 3> a{{30000, 30000, 30000}, {-30000, 30000, 0}};
    Vec<Wide, 2>           result;
    ASSERT_TRUE(microla::checked_multiply(a, v, result));
    EXPECT_EQ(result[0], sum);
    EXPECT_EQ(result[1], 0);
    Mat<Wide, 2, 2> gram;
    ASSERT_TRUE(microla::checked_multiply<Wide>(a, a.transpose(), gram));
    EXPECT_EQ(gram(0, 0), sum);
    EXPECT_EQ(gram(1, 1), 1800000000LL);
    const Vec<std::uint16_t, 2> u(65535, 65535);
    ASSERT_TRUE(microla::checked_dot(u, u, sum));
    EXPECT_EQ(sum, 8589672450LL);
}

TEST(SolverWorkspace, SizeAndOverlap)
{
    using QR   = microla::PivotedQRSolver<double, 4, 2>;
    using LDLT = microla::LDLTSolver<double, 3>;
    static_assert(QR::workspace_bytes<2>() == sizeof(QR::Workspace<2>));
    static_assert(LDLT::workspace_bytes() == sizeof(LDLT::Workspace<>));
    std::array<double, 4> scratch{1., 2., 3., 4.};
    const auto            original = scratch;
    double                out      = 12.;
    const auto            ignore   = [](double*) {};
    EXPECT_FALSE((microla::detail::solve_columns<double, 4, 1, 1>(scratch.data(), &out, scratch, ignore)));
    EXPECT_FALSE(
        (microla::detail::solve_columns<double, 4, 1, 1>(original.data(), scratch.data() + 2, scratch, ignore)));
    EXPECT_EQ(original, scratch);
    EXPECT_EQ(out, 12.);
#ifndef MICROLA_EMBEDDED
    using Matrix = Mat<double, 3, 2>;
    static_assert(Matrix::svd_workspace_bytes() == sizeof(Matrix::SVDWorkspace));
    Matrix::SVDWorkspace storage{};
    storage.work(0, 0) = 3.;
    bool converged     = true;
    static_cast<void>(storage.work.svd(storage, 100, 1e-9, &converged));
    EXPECT_FALSE(converged);
    EXPECT_EQ(storage.work(0, 0), 3.);
#endif
}
}  // namespace
