// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

// test_resource.cpp - Unit tests for resource_checks.hpp
#include <algorithm>
#include <cstddef>
#include <gtest/gtest.h>
#include <limits>
#include "../../include/microla/resource_checks.hpp"
#include "../../include/microla/vector.hpp"
#include "../../include/microla/matrix.hpp"
#include "../../include/microla/quaternion.hpp"

using namespace microla;
using namespace microla::resource_checks;

namespace
{
template<typename T>
constexpr auto padded_size(std::size_t count) -> std::size_t
{
    constexpr auto alignment = std::max<std::size_t>(alignof(T), MICROLA_DATA_ALIGNMENT);
    return (count * sizeof(T) + alignment - 1) / alignment * alignment;
}
}  // namespace

// Test VecSizeInfo
TEST(ResourceChecks, VecSizeInfoFloat3)
{
    using Info = VecSizeInfo<float, 3>;

    EXPECT_EQ(Info::element_size(), sizeof(float));
    EXPECT_EQ(Info::dimension(), 3U);
    EXPECT_EQ(Info::theoretical_size(), 3 * sizeof(float));
}

TEST(ResourceChecks, VecSizeInfoDouble4)
{
    using Info = VecSizeInfo<double, 4>;

    EXPECT_EQ(Info::element_size(), sizeof(double));
    EXPECT_EQ(Info::dimension(), 4U);
    EXPECT_EQ(Info::actual_size(), sizeof(Vec<double, 4>));
}

TEST(ResourceChecks, VecSizeInfoInt2)
{
    using Info = VecSizeInfo<int, 2>;

    EXPECT_EQ(Info::element_size(), sizeof(int));
    EXPECT_EQ(Info::dimension(), 2U);
    EXPECT_EQ(Info::theoretical_size(), 2 * sizeof(int));
}

TEST(ResourceChecks, VecActualSize)
{
    // Verify that Vec actual_size field matches sizeof
    EXPECT_EQ((VecSizeInfo<float, 3>::actual_size()), (sizeof(Vec<float, 3>)));
    EXPECT_EQ((VecSizeInfo<double, 4>::actual_size()), (sizeof(Vec<double, 4>)));
    EXPECT_EQ((VecSizeInfo<int, 2>::actual_size()), (sizeof(Vec<int, 2>)));
}

// Test MatSizeInfo
TEST(ResourceChecks, MatSizeInfo4x4Float)
{
    using Info = MatSizeInfo<float, 4, 4>;

    EXPECT_EQ(Info::element_size(), sizeof(float));
    EXPECT_EQ(Info::rows(), 4U);
    EXPECT_EQ(Info::cols(), 4U);
    EXPECT_EQ(Info::theoretical_size(), 16 * sizeof(float));
}

TEST(ResourceChecks, MatSizeInfo3x3Double)
{
    using Info = MatSizeInfo<double, 3, 3>;

    EXPECT_EQ(Info::element_size(), sizeof(double));
    EXPECT_EQ(Info::rows(), 3U);
    EXPECT_EQ(Info::cols(), 3U);
    EXPECT_EQ(Info::theoretical_size(), 9 * sizeof(double));
}

TEST(ResourceChecks, MatSizeInfoRectangular)
{
    using Info = MatSizeInfo<float, 3, 4>;

    EXPECT_EQ(Info::rows(), 3U);
    EXPECT_EQ(Info::cols(), 4U);
}

TEST(ResourceChecks, MatActualSize)
{
    // Verify that Mat actual_size field matches sizeof
    EXPECT_EQ((MatSizeInfo<float, 4, 4>::actual_size()), (sizeof(Mat<float, 4, 4>)));
    EXPECT_EQ((MatSizeInfo<double, 3, 3>::actual_size()), (sizeof(Mat<double, 3, 3>)));
    EXPECT_EQ((MatSizeInfo<int, 2, 2>::actual_size()), (sizeof(Mat<int, 2, 2>)));
}

// Test QuaternionSizeInfo
TEST(ResourceChecks, QuaternionSizeInfoFloat)
{
    using Info = QuaternionSizeInfo<float>;

    EXPECT_EQ(Info::element_size(), sizeof(float));
    EXPECT_EQ(Info::theoretical_size(), 4 * sizeof(float));
}

TEST(ResourceChecks, QuaternionSizeInfoDouble)
{
    using Info = QuaternionSizeInfo<double>;

    EXPECT_EQ(Info::element_size(), sizeof(double));
    EXPECT_EQ(Info::theoretical_size(), 4 * sizeof(double));
}

TEST(ResourceChecks, QuaternionActualSize)
{
    // Verify that Quaternion actual_size field matches sizeof
    EXPECT_EQ((QuaternionSizeInfo<float>::actual_size()), (sizeof(Quaternion<float>)));
    EXPECT_EQ((QuaternionSizeInfo<double>::actual_size()), (sizeof(Quaternion<double>)));
}

// Test DMA alignment checks
TEST(ResourceChecks, DMAAlignment)
{
    // Modern compilers may align Vec4/Mat4x4/Quaternion to 16 bytes for SIMD optimization
    // Check that alignment is at least as strict as the element type
    EXPECT_GE(alignof(Vec<float, 4>), alignof(float));

    // Check Mat alignment is reasonable (at least element alignment)
    EXPECT_GE(alignof(Mat<float, 4, 4>), alignof(float));

    // Check Quaternion alignment is reasonable (at least element alignment)
    EXPECT_GE(alignof(Quaternion<float>), alignof(float));

    // Verify alignments are power of 2 for DMA compatibility
    EXPECT_EQ(alignof(Vec<float, 4>) & (alignof(Vec<float, 4>) - 1), 0U);
    EXPECT_EQ(alignof(Mat<float, 4, 4>) & (alignof(Mat<float, 4, 4>) - 1), 0U);
    EXPECT_EQ(alignof(Quaternion<float>) & (alignof(Quaternion<float>) - 1), 0U);
}

// Test contiguity guarantees
TEST(ResourceChecks, ContiguousMemory)
{
    // Test Vec contiguity - Vec has public data[] array
    Vec<float, 4> v(1.0F, 2.0F, 3.0F, 4.0F);
    const float*  ptr = v.data;
    EXPECT_EQ(ptr[0], 1.0F);
    EXPECT_EQ(ptr[1], 2.0F);
    EXPECT_EQ(ptr[2], 3.0F);
    EXPECT_EQ(ptr[3], 4.0F);

    // Test Quaternion contiguity - Quaternion stores {x,y,z,w} internally
    // Constructor Quaternion(w,x,y,z) stores data as {x,y,z,w}
    Quaternion<float> q(1.0F, 2.0F, 3.0F, 4.0F);  // w=1, x=2, y=3, z=4
    const float*      qptr = q.data;
    EXPECT_EQ(qptr[0], 2.0F);  // x component
    EXPECT_EQ(qptr[1], 3.0F);  // y component
    EXPECT_EQ(qptr[2], 4.0F);  // z component
    EXPECT_EQ(qptr[3], 1.0F);  // w component (scalar last convention)
}

// Test size constraints for embedded systems
TEST(ResourceChecks, EmbeddedSizeConstraints)
{
    constexpr auto vector_stack = sizeof(Vec3f[10]);
    constexpr auto matrix_stack = sizeof(Mat3f[2]);
    EXPECT_EQ(vector_stack, 10 * padded_size<float>(3));
    EXPECT_EQ(matrix_stack, 2 * padded_size<float>(9));

    // The embedded budgets cover scalar and 128-bit SIMD layouts, not AVX or AVX-512.
    if constexpr (MICROLA_DATA_ALIGNMENT <= 16)
    {
        EXPECT_LE(sizeof(Vec3f), 16U);
        EXPECT_LE(sizeof(Mat4f), 64U);
        EXPECT_LE(sizeof(Quatf), 16U);
        EXPECT_LE(vector_stack, 256U);
        EXPECT_LE(matrix_stack, 128U);
    }
}

// Test type traits
TEST(ResourceChecks, TypeTraits)
{
    // Standard layout is required for DMA and C compatibility
    // Note: is_trivially_copyable may be false if constructors are present
    EXPECT_TRUE((std::is_standard_layout_v<Vec<float, 3>>));

    // Mat should be standard layout
    EXPECT_TRUE((std::is_standard_layout_v<Mat<float, 4, 4>>));

    // Quaternion should be standard layout
    EXPECT_TRUE((std::is_standard_layout_v<Quaternion<float>>));
}

// Test memory layout for C interop
TEST(ResourceChecks, CInteropLayout)
{
    // A C array can access the payload, but need not have the owner's alignment or padding.
    EXPECT_EQ(offsetof(Vec3f, data), 0U);
    EXPECT_TRUE((std::is_same_v<decltype(Vec3f::data), float[3]>));
    EXPECT_EQ(offsetof(Quatf, data), 0U);
    EXPECT_TRUE((std::is_same_v<decltype(Quatf::data), float[4]>));
}

// Test compile-time size calculations
TEST(ResourceChecks, CompileTimeSizes)
{
    // These should all be compile-time constants
    constexpr std::size_t vec_size  = VecSizeInfo<float, 3>::theoretical_size();
    constexpr std::size_t mat_size  = MatSizeInfo<float, 4, 4>::theoretical_size();
    constexpr std::size_t quat_size = QuaternionSizeInfo<float>::theoretical_size();

    EXPECT_EQ(vec_size, 12U);
    EXPECT_EQ(mat_size, 64U);
    EXPECT_EQ(quat_size, 16U);
}

// Test memory footprint for common scenarios
TEST(ResourceChecks, MemoryFootprint)
{
    constexpr auto sensor_state = sizeof(Vec3f[3]) + sizeof(Quatf);
    EXPECT_EQ(sensor_state, 3 * padded_size<float>(3) + padded_size<float>(4));

    EXPECT_EQ(sizeof(Mat4f[4]), 4 * padded_size<float>(16));

    constexpr auto kalman_2d = sizeof(Vec2f[2]) + sizeof(Mat2f[2]);
    EXPECT_EQ(kalman_2d, 2 * padded_size<float>(2) + 2 * padded_size<float>(4));
}

// Test standard layout guarantees
TEST(ResourceChecks, StandardLayout)
{
    // Standard layout types can be safely passed to C
    EXPECT_TRUE((std::is_standard_layout_v<Vec<float, 3>>));
    EXPECT_TRUE((std::is_standard_layout_v<Mat<float, 4, 4>>));
    EXPECT_TRUE((std::is_standard_layout_v<Quaternion<float>>));
}

// Only the tail padding required by the configured alignment is allowed.
TEST(ResourceChecks, NoPadding)
{
    EXPECT_EQ(sizeof(Vec3f), padded_size<float>(3));
    EXPECT_EQ(sizeof(Vec4f), padded_size<float>(4));
    EXPECT_EQ(sizeof(Quatf), padded_size<float>(4));
    EXPECT_EQ(sizeof(Quaternion<double>), padded_size<double>(4));
    EXPECT_EQ(sizeof(Mat3f), padded_size<float>(9));
    EXPECT_EQ(sizeof(Mat4f), padded_size<float>(16));
}

TEST(ResourceChecks, CheckedLayoutArithmetic)
{
    constexpr auto limit = std::numeric_limits<std::size_t>::max();
    static_assert(!layout_detail::valid_storage<float>(limit, 2, 0));
    static_assert(!layout_detail::valid_storage<float>(1, limit, 0));
    static_assert(layout_detail::valid_storage<float>(1, 3, sizeof(Vec<float, 3>)));
    static_assert(layout_detail::valid_storage<double>(2, 3, sizeof(Mat<double, 2, 3>)));
}
