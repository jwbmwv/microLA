# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.25)
project(microla_consumer LANGUAGES CXX)

file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/../../VERSION" expected_version LIMIT_COUNT 1)
if(MICROLA_SOURCE_DIR)
    add_subdirectory("${MICROLA_SOURCE_DIR}" microla)
else()
    find_package(microla CONFIG REQUIRED)
endif()
if(NOT microla_VERSION STREQUAL expected_version)
    message(FATAL_ERROR "Expected MicroLA ${expected_version}, found ${microla_VERSION}")
endif()

add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE microla::microla)
option(EXPECT_LONG_DOUBLE "Expect the default extended-precision policy" ON)
target_compile_definitions(consumer PRIVATE
    EXPECT_LONG_DOUBLE=$<BOOL:${EXPECT_LONG_DOUBLE}>
    EXPECT_VERSION="${expected_version}"
)
enable_testing()
add_test(NAME microla_consumer COMMAND consumer)
