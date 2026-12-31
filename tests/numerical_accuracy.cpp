// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <microla/microla.hpp>
#include <iomanip>
#include <iostream>

namespace
{
template<typename T>
auto check(const microla::Mat<double, 5, 4>& input) -> bool
{
    microla::Mat<T, 5, 3> tall;
    microla::Mat<T, 3, 3> a;
    microla::Vec<T, 5>    rhs;
    microla::Vec<T, 3>    b;
    for (std::size_t i = 0; i < 5; ++i)
    {
        rhs[i] = static_cast<T>(input(i, 3));
        if (i < 3)
        {
            b[i] = rhs[i];
        }
        for (std::size_t j = 0; j < 3; ++j)
        {
            tall(i, j) = static_cast<T>(input(i, j));
            if (i < 3)
            {
                a(i, j) = tall(i, j);
            }
        }
    }
    microla::LUSolver<T, 3>           lu;
    microla::LDLTSolver<T, 3>         ldlt;
    microla::PivotedQRSolver<T, 5, 3> qr;
    microla::Vec<T, 3>                x;
    microla::Vec<T, 3>                y;
    microla::Vec<T, 3>                z;
    microla::Vec<T, 3>                fit;
    if (!lu.factor(a) || !lu.solve(b, x) || !ldlt.factor(a) || !ldlt.solve(b, y) ||
        !microla::solve_refined(a, lu, b, z) || !qr.factor(tall) || !qr.solve(rhs, fit))
    {
        return false;
    }
    for (const auto* v : {&x, &y, &z, &fit})
    {
        for (std::size_t i = 0; i < 3; ++i)
        {
            std::cout << (*v)[i] << ' ';
        }
    }
    std::cout << microla::reciprocal_condition(a, lu) << ' ' << microla::backward_error(a, b, z) << '\n';
    return true;
}
}  // namespace
auto main() -> int
{
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    std::cout << std::setprecision(17);
    microla::Mat<double, 5, 4> input;
    while (std::cin >> input(0, 0))
    {
        for (std::size_t i = 1; i < 20; ++i)
        {
            if (!(std::cin >> input(i / 4, i % 4)))
            {
                return 1;
            }
        }
        if (!check<float>(input) || !check<double>(input))
        {
            return 1;
        }
    }
    return std::cin.eof() ? 0 : 1;
}
