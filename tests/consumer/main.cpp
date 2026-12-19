// SPDX-License-Identifier: Apache-2.0
#include <microla/microla.hpp>
#include <microla/version.hpp>

#include <string_view>

static_assert(std::string_view(MICROLA_VERSION_STRING) == EXPECT_VERSION);
static_assert(MICROLA_USE_LONG_DOUBLE_INTERMEDIATES == EXPECT_LONG_DOUBLE);

int main()
{
    const microla::Mat2f matrix(2, 1, 1, 2);
    microla::Mat2f inverse;
    return matrix.inverse_checked(inverse) && (matrix * inverse).is_identity() ? 0 : 1;
}
