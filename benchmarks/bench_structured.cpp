// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file bench_structured.cpp
/// @brief Weighted Gram products and QR factor reuse.
#include <microla/microla.hpp>
#include <benchmark/benchmark.h>

using namespace microla;

template<bool Structured, typename Matrix = Mat<float, 6, 3>>
static void bm_weighted_gram_6x3(benchmark::State& state)
{
    Matrix a;
    for (std::size_t index = 0; index < 18; ++index)
    {
        a.data[index] = static_cast<float>(index) / 16.F;
    }
    Vec<float, 3> weights(0.5F, 2.F, 3.F);
    for (auto _ : state)
    {
        benchmark::DoNotOptimize(a);
        benchmark::DoNotOptimize(weights);
        if constexpr (Structured)
        {
            auto result = a.symmetric_product(weights);
            benchmark::DoNotOptimize(result);
        }
        else
        {
            auto result = (a * Mat<float, 3, 3>::diagonal(weights)) * a.transpose();
            benchmark::DoNotOptimize(result);
        }
    }
}
BENCHMARK_TEMPLATE(bm_weighted_gram_6x3, false);
#ifndef MICROLA_BENCH_NO_REUSABLE_QR
BENCHMARK_TEMPLATE(bm_weighted_gram_6x3, true);

template<bool Reuse>
static void bm_least_squares_4x3(benchmark::State& state)
{
    Mat<double, 4, 3>             a{{1., 2., 3.}, {4., 5., 6.}, {7., 8., 10.}, {2., -1., 3.}};
    Vec<double, 4>                rhs(1., 2., 3., 4.);
    Vec<double, 3>                result;
    QRSolver<double, 4, 3>        solver;
    decltype(solver)::Workspace<> scratch{};
    if constexpr (Reuse)
    {
        if (!solver.factor(a))
        {
            state.SkipWithError("QR factorization failed");
            return;
        }
    }
    for (auto _ : state)
    {
        benchmark::DoNotOptimize(rhs);
        if constexpr (!Reuse)
        {
            benchmark::DoNotOptimize(a);
            if (!solver.factor(a))
            {
                state.SkipWithError("QR factorization failed");
                break;
            }
        }
        if (!solver.solve(rhs, result, scratch))
        {
            state.SkipWithError("Least squares failed");
            break;
        }
        benchmark::DoNotOptimize(result);
    }
}
BENCHMARK_TEMPLATE(bm_least_squares_4x3, false);
BENCHMARK_TEMPLATE(bm_least_squares_4x3, true);
#endif

BENCHMARK_MAIN();
