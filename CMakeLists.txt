# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.13.1)

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" MICROLA_VERSION)
string(STRIP "${MICROLA_VERSION}" MICROLA_VERSION)

if(MICROLA_VERSION MATCHES "^([0-9]+\\.[0-9]+\\.[0-9]+)(-rc\\.[1-9][0-9]*)?$")
    set(MICROLA_PROJECT_VERSION "${CMAKE_MATCH_1}")
    set(MICROLA_VERSION_PRERELEASE "${CMAKE_MATCH_2}")
else()
    message(FATAL_ERROR "VERSION must be X.Y.Z or X.Y.Z-rc.N; found '${MICROLA_VERSION}'")
endif()

project(microla VERSION ${MICROLA_PROJECT_VERSION} LANGUAGES CXX)
set(microla_VERSION "${MICROLA_VERSION}")
if(NOT CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    set(microla_VERSION "${MICROLA_VERSION}" PARENT_SCOPE)
endif()
include(GNUInstallDirs)

# Interface library (header-only)
add_library(microla INTERFACE)

# microUtil is a public dependency of the header-only library.
if(NOT TARGET micro::core)
    find_package(microUtil 1.0.0 CONFIG REQUIRED)
endif()
# Keep the installed dependency name intact even when micro::core is an alias
# for a target supplied by a parent build.
target_link_libraries(microla INTERFACE
    "$<BUILD_INTERFACE:micro::core>"
    "$<INSTALL_INTERFACE:$<1:micro::core>>"
)
add_library(microla::microla ALIAS microla)

# Include directories
target_include_directories(microla INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

# Require C++20
target_compile_features(microla INTERFACE cxx_std_20)

# Embedded profile (small footprint defaults)
option(MICROLA_EMBEDDED "Enable embedded-friendly defaults" OFF)

# Option: use long-double intermediates where they provide additional precision
# Default ON for desktop builds; can be disabled for embedded to avoid potential
# software-emulation code bloat.
option(MICROLA_USE_LONG_DOUBLE_INTERMEDIATES "Enable long-double intermediates when beneficial" ON)
target_compile_definitions(microla INTERFACE
    MICROLA_USE_LONG_DOUBLE_INTERMEDIATES=$<BOOL:${MICROLA_USE_LONG_DOUBLE_INTERMEDIATES}>
)

# Autodetect SIMD where available
option(MICROLA_AUTODETECT_SIMD "Autodetect SIMD features (NEON/MVE/AVX)" ON)
if(MICROLA_AUTODETECT_SIMD)
    target_compile_definitions(microla INTERFACE MICROLA_AUTODETECT_SIMD)
endif()

# Exceptions / RTTI controls
option(MICROLA_DISABLE_EXCEPTIONS "Disable C++ exceptions" OFF)
option(MICROLA_DISABLE_RTTI "Disable RTTI" OFF)

if(MICROLA_EMBEDDED)
    target_compile_definitions(microla INTERFACE MICROLA_EMBEDDED)
    set(MICROLA_DISABLE_EXCEPTIONS ON)
    set(MICROLA_DISABLE_RTTI ON)
endif()

if(MICROLA_DISABLE_EXCEPTIONS)
    target_compile_definitions(microla INTERFACE MICROLA_NO_EXCEPTIONS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "IAR")
        target_compile_options(microla INTERFACE --no_exceptions)
    elseif(MSVC)
        target_compile_options(microla INTERFACE /EHs- /EHc-)
    else()
        target_compile_options(microla INTERFACE -fno-exceptions)
    endif()
endif()

if(MICROLA_DISABLE_RTTI)
    target_compile_definitions(microla INTERFACE MICROLA_NO_RTTI)
    if(CMAKE_CXX_COMPILER_ID MATCHES "IAR")
        target_compile_options(microla INTERFACE --no_rtti)
    elseif(MSVC)
        target_compile_options(microla INTERFACE /GR-)
    else()
        target_compile_options(microla INTERFACE -fno-rtti)
    endif()
endif()

# Compiler-specific settings
if(CMAKE_CXX_COMPILER_ID MATCHES "IAR")
    # IAR Embedded Workbench for ARM
    # Enable C++ support
    target_compile_options(microla INTERFACE --c++ --cpp_init_routine=_Z41__static_initialization_and_destruction_0ii)
    # Suppress specific warnings if needed
    # target_compile_options(microla INTERFACE --diag_suppress=Pe111,Pe177)
endif()

# Optional NEON support (ARM Cortex-A, Apple Silicon, ARM64)
option(MICROLA_ENABLE_NEON "Enable ARM NEON optimizations" OFF)
if(MICROLA_ENABLE_NEON)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^[Aa][Aa][Rr][Cc][Hh]64$" OR
       CMAKE_SYSTEM_PROCESSOR MATCHES "^[Aa][Rr][Mm]64$")
        target_compile_definitions(microla INTERFACE CONFIG_MICROLA_NEON)
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^[Aa][Rr][Mm]([Vv][0-9]+)?[A-Za-z0-9_-]*$")
        target_compile_definitions(microla INTERFACE CONFIG_MICROLA_NEON)
        if(CMAKE_CXX_COMPILER_ID MATCHES "IAR")
            # IAR: NEON is typically enabled via project settings or --fpu=VFPv4_sp
            target_compile_options(microla INTERFACE --fpu=VFPv4_sp)
        else()
            target_compile_options(microla INTERFACE -mfpu=neon)
        endif()
    else()
        message(FATAL_ERROR "MICROLA_ENABLE_NEON requires a 32-bit Arm or AArch64 target")
    endif()
endif()

# Optional CMSIS-DSP support (ARM Cortex-M)
option(MICROLA_ENABLE_CMSIS "Enable CMSIS-DSP optimizations" OFF)
if(MICROLA_ENABLE_CMSIS)
    target_compile_definitions(microla INTERFACE CONFIG_MICROLA_CMSIS)
    # User must link CMSIS::DSP in their project
endif()

# Optional: Build examples
if(DEFINED MICROLA_LINEAR_BUILD_EXAMPLES AND NOT DEFINED MICROLA_BUILD_EXAMPLES)
    set(MICROLA_BUILD_EXAMPLES "${MICROLA_LINEAR_BUILD_EXAMPLES}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_EXAMPLES "Build example programs" OFF)
if(MICROLA_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# Optional: Build tests
if(DEFINED MICROLA_LINEAR_BUILD_TESTS AND NOT DEFINED MICROLA_BUILD_TESTS)
    set(MICROLA_BUILD_TESTS "${MICROLA_LINEAR_BUILD_TESTS}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_TESTS "Build test programs" OFF)
if(MICROLA_BUILD_TESTS)
    enable_testing()
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests")
        add_subdirectory(tests)
    endif()
endif()

option(MICROLA_BUILD_FIXED_POINT_TESTS "Build the optional microFPlib adapter tests" OFF)
if(MICROLA_BUILD_FIXED_POINT_TESTS)
    if(NOT TARGET microfplib::microfplib)
        find_package(microfplib 1.0.0 CONFIG REQUIRED)
    endif()
    enable_testing()
    add_executable(microla_fixed_point_tests tests/test_fixed_point.cpp)
    target_link_libraries(microla_fixed_point_tests PRIVATE microla::microla microfplib::microfplib)
    add_test(NAME microla_fixed_point_tests COMMAND microla_fixed_point_tests)
endif()

if(MICROLA_BUILD_EXAMPLES AND MICROLA_BUILD_TESTS)
    add_test(NAME sensor_fusion_example_smoke COMMAND sensor_fusion)
endif()

# Optional: Build benchmarks
if(DEFINED MICROLA_LINEAR_BUILD_BENCHMARKS AND NOT DEFINED MICROLA_BUILD_BENCHMARKS)
    set(MICROLA_BUILD_BENCHMARKS "${MICROLA_LINEAR_BUILD_BENCHMARKS}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_BENCHMARKS "Build benchmark programs" OFF)
if(MICROLA_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

# Optional: compile representative embedded workloads without a board linker script.
if(DEFINED MICROLA_LINEAR_BUILD_TARGET_SMOKE AND NOT DEFINED MICROLA_BUILD_TARGET_SMOKE)
    set(MICROLA_BUILD_TARGET_SMOKE "${MICROLA_LINEAR_BUILD_TARGET_SMOKE}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_TARGET_SMOKE "Build target compile-only resource smoke test" OFF)
if(MICROLA_BUILD_TARGET_SMOKE)
    add_library(microla_target_smoke OBJECT tools/target_smoke.cpp)
    target_link_libraries(microla_target_smoke PRIVATE microla)

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(microla_target_smoke PRIVATE -fstack-usage -ffunction-sections -fdata-sections)
    endif()

    set(MICROLA_SIZE_TOOL "" CACHE FILEPATH "Size-reporting tool for target resource smoke tests")
    if(NOT MICROLA_SIZE_TOOL)
        find_program(MICROLA_SIZE_TOOL_PATH NAMES arm-none-eabi-size size)
        if(NOT MICROLA_SIZE_TOOL_PATH)
            message(FATAL_ERROR "No size-reporting tool found for target resource smoke tests")
        endif()
        set(MICROLA_SIZE_TOOL "${MICROLA_SIZE_TOOL_PATH}" CACHE FILEPATH
            "Size-reporting tool for target resource smoke tests" FORCE)
    endif()

    add_custom_target(microla_target_resource_report
        COMMAND ${CMAKE_COMMAND} -E env "MICROLA_SIZE_TOOL=${MICROLA_SIZE_TOOL}"
            bash ${CMAKE_CURRENT_SOURCE_DIR}/scripts/report_target_resources.sh ${CMAKE_BINARY_DIR}
        DEPENDS microla_target_smoke
        COMMENT "Reporting compile-only target object size and stack usage"
        VERBATIM
    )
endif()

# Optional: print ABI-specific persistent-state sizes for resource planning.
if(DEFINED MICROLA_LINEAR_BUILD_RESOURCE_PLAN AND NOT DEFINED MICROLA_BUILD_RESOURCE_PLAN)
    set(MICROLA_BUILD_RESOURCE_PLAN "${MICROLA_LINEAR_BUILD_RESOURCE_PLAN}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_RESOURCE_PLAN "Build the sensor-fusion resource planning probe" OFF)
if(MICROLA_BUILD_RESOURCE_PLAN)
    add_executable(microla_resource_plan tools/resource_plan.cpp)
    target_link_libraries(microla_resource_plan PRIVATE microla)
    target_compile_features(microla_resource_plan PRIVATE cxx_std_20)
endif()

# Optional: Build documentation
if(DEFINED MICROLA_LINEAR_BUILD_DOCS AND NOT DEFINED MICROLA_BUILD_DOCS)
    set(MICROLA_BUILD_DOCS "${MICROLA_LINEAR_BUILD_DOCS}" CACHE BOOL "Build option")
endif()
option(MICROLA_BUILD_DOCS "Build Doxygen documentation" OFF)
if(MICROLA_BUILD_DOCS)
    find_package(Doxygen)
    if(DOXYGEN_FOUND)
        message(STATUS "Doxygen found, documentation will be built")
        add_custom_target(docs
            COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_SOURCE_DIR}/Doxyfile
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
            COMMENT "Generating API documentation with Doxygen"
            VERBATIM
        )
    else()
        message(WARNING "Doxygen not found, documentation will not be built")
    endif()
endif()

# Installation
install(DIRECTORY include/microla
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(FILES LICENSE NOTICE DESTINATION ${CMAKE_INSTALL_DOCDIR})

install(TARGETS microla
    EXPORT microla-targets
)

install(EXPORT microla-targets
    FILE microla-targets.cmake
    NAMESPACE microla::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microla
)

# Generate config file
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/microla-config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/microla-config.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microla
)

if(MICROLA_VERSION_PRERELEASE)
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/microla-config-version-prerelease.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/microla-config-version.cmake
        @ONLY
    )
else()
    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/microla-config-version.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )
endif()

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/microla-config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/microla-config-version.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/microla
)
