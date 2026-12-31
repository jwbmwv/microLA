# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

# Test suite for microla

cmake_minimum_required(VERSION 3.14)

option(MICROLA_USE_SYSTEM_GTEST "Use an installed GoogleTest package instead of downloading it" OFF)
if(MICROLA_USE_SYSTEM_GTEST)
    find_package(GTest CONFIG REQUIRED)
else()
    include(FetchContent)

    # When building with MSVC ensure bundled GoogleTest uses the shared CRT.
    if(MSVC)
        set(gtest_force_shared_crt ON CACHE BOOL "Force googletest to use shared CRT (/MD)" FORCE)
        if(NOT DEFINED CMAKE_MSVC_RUNTIME_LIBRARY)
            set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL" CACHE STRING
                "Default CRT for GoogleTest targets" FORCE)
        endif()
    endif()

    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG b78aa5ee64be299ae50932e7b4d7e5d7b89a72f6
    )
    FetchContent_MakeAvailable(googletest)
endif()
include(GoogleTest)

# Collect all test source files
file(GLOB_RECURSE TEST_SOURCES
    "google/test_constants.cpp"
    "google/test_vector.cpp"
    "google/test_matrix.cpp"
    "google/test_solvers.cpp"
    "google/test_solve_quality.cpp"
    "google/test_quaternion.cpp"
    "google/test_geometry.cpp"
    "google/test_integration.cpp"
    "google/test_kalman.cpp"
    "google/test_safe_math.cpp"
    "google/test_fast_math.cpp"
    "google/test_numerical.cpp"
    "google/test_resource.cpp"
    "google/test_matrix_view.cpp"
    "google/test_vector_view.cpp"
    "google/test_compiler_features.cpp"
    "google/test_optional_features.cpp"
    "google/test_simd_helpers.cpp"
    "google/test_vec_quat_factories.cpp"
    "google/test_traits_and_constexpr.cpp"
    "google/test_coverage_gaps.cpp"
    "google/test_sensor_fusion.cpp"
    "google/test_sensor_fusion_trace_replay.cpp"
)

set(EMBEDDED_CONTRACT_TEST_SOURCES
    "google/test_embedded_contract.cpp"
)

# Create test executable
add_executable(microla_gtests ${TEST_SOURCES})

target_link_libraries(microla_gtests
    PRIVATE
    microla::microla
    GTest::gtest
    GTest::gtest_main
)

if(MICROLA_EMBEDDED)
    target_compile_definitions(microla_gtests PRIVATE MICROLA_TEST_EMBEDDED)
endif()

# When the project-level benchmark preset enables -ffast-math, standard
# library predicates like std::isfinite may be incorrectly optimized to
# assumptions that break test assertions. Forcefully disable fast-math for
# the test target so tests observe standard IEEE semantics.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(microla_gtests PRIVATE -fno-fast-math)
endif()

# Discover tests
gtest_discover_tests(microla_gtests)

add_executable(microla_embedded_contract_gtests ${EMBEDDED_CONTRACT_TEST_SOURCES})

target_link_libraries(microla_embedded_contract_gtests
    PRIVATE
    microla::microla
    GTest::gtest
    GTest::gtest_main
)

if(NOT MICROLA_EMBEDDED)
    target_compile_definitions(microla_embedded_contract_gtests PRIVATE MICROLA_EMBEDDED)
endif()

file(GLOB PUBLIC_HEADERS "${CMAKE_CURRENT_SOURCE_DIR}/../include/microla/*.hpp")
# The opt-in fixed-point header is covered by microla_fixed_point_tests.
list(FILTER PUBLIC_HEADERS EXCLUDE REGEX "/fixed_point[.]hpp$")
foreach(PUBLIC_HEADER IN LISTS PUBLIC_HEADERS)
    get_filename_component(HEADER_NAME "${PUBLIC_HEADER}" NAME)
    set(HEADER_CHECK "${CMAKE_CURRENT_BINARY_DIR}/header_checks/${HEADER_NAME}.cpp")
    file(GENERATE OUTPUT "${HEADER_CHECK}" CONTENT "#include <microla/${HEADER_NAME}>\n")
    target_sources(microla_gtests PRIVATE "${HEADER_CHECK}")
    target_sources(microla_embedded_contract_gtests PRIVATE "${HEADER_CHECK}")
endforeach()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(microla_embedded_contract_gtests PRIVATE -fno-fast-math)
endif()

gtest_discover_tests(microla_embedded_contract_gtests)

# Compile optional language-feature tests in newer modes when the compiler and
# standard library advertise the required features.
set(MICROLA_OPTIONAL_FEATURE_TEST_TARGETS "")
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.20" AND NOT CMAKE_CXX_STANDARD GREATER_EQUAL 23)
    include(CheckCXXSourceCompiles)
    set(MICROLA_SAVED_CXX_STANDARD "${CMAKE_CXX_STANDARD}")
    set(CMAKE_CXX_STANDARD 23)
    check_cxx_source_compiles("
        #if !defined(__cpp_if_consteval) || __cpp_if_consteval < 202106L
        #error C++23 if consteval is unavailable
        #endif
        int main() { return 0; }
    " MICROLA_COMPILER_HAS_CXX23_IF_CONSTEVAL)
    set(CMAKE_CXX_STANDARD "${MICROLA_SAVED_CXX_STANDARD}")

    if(MICROLA_COMPILER_HAS_CXX23_IF_CONSTEVAL)
        add_executable(microla_cpp23_feature_gtests google/test_optional_features.cpp)
        list(APPEND MICROLA_OPTIONAL_FEATURE_TEST_TARGETS microla_cpp23_feature_gtests)
        target_link_libraries(microla_cpp23_feature_gtests PRIVATE microla::microla GTest::gtest GTest::gtest_main)
        set_target_properties(microla_cpp23_feature_gtests PROPERTIES
            CXX_STANDARD 23
            CXX_STANDARD_REQUIRED ON
            CXX_EXTENSIONS OFF
        )
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
            target_compile_options(microla_cpp23_feature_gtests PRIVATE -fno-fast-math)
        endif()
        gtest_discover_tests(microla_cpp23_feature_gtests TEST_PREFIX "Cxx23.")
    endif()

endif()

# Add custom test target
add_custom_target(run_tests
    COMMAND ${CMAKE_CTEST_COMMAND} --output-on-failure
    DEPENDS microla_gtests microla_embedded_contract_gtests ${MICROLA_OPTIONAL_FEATURE_TEST_TARGETS}
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
)
