// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

#include <microla/microla.hpp>
#include <microla/version.hpp>
#include <microla/safe_math.hpp>
#include <microla/fast_math.hpp>

#include <string_view>

static_assert(microla::safe::saturating_add(2147483647, 1) == 2147483647);
static_assert(microla::fast::sign(-2) == -1);
static_assert(std::string_view(MICROLA_VERSION_STRING) == EXPECT_VERSION);
static_assert(MICROLA_USE_LONG_DOUBLE_INTERMEDIATES == EXPECT_LONG_DOUBLE);

int main()
{
    const microla::Mat2f   matrix(2, 1, 1, 2);
    microla::Vec<float, 2> rhs(4.0F, 5.0F);
    if (!matrix.solve(rhs, rhs) || rhs != microla::Vec<float, 2>(1.0F, 2.0F))
    {
        return 1;
    }
    microla::Mat2f inverse;
    return matrix.inverse_checked(inverse) && (matrix * inverse).is_identity() ? 0 : 1;
}
