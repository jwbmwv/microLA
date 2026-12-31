# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

# Local overlay: build the checkout containing this manifest, not a published tag.
set(VCPKG_BUILD_TYPE release)
vcpkg_check_features(OUT_FEATURE_OPTIONS feature_options
    FEATURES
        tests      MICROLA_BUILD_TESTS
        benchmarks MICROLA_BUILD_BENCHMARKS
        neon       MICROLA_ENABLE_NEON
        cmsis      MICROLA_ENABLE_CMSIS
)
if("tests" IN_LIST FEATURES)
    list(APPEND feature_options -DMICROLA_USE_SYSTEM_GTEST=ON)
endif()
vcpkg_cmake_configure(
    SOURCE_PATH "${CURRENT_PORT_DIR}"
    OPTIONS
        ${feature_options}
        -DCMAKE_INSTALL_DOCDIR=share/${PORT}
)
vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH lib/cmake/${PORT})
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/lib")
file(RENAME "${CURRENT_PACKAGES_DIR}/share/${PORT}/LICENSE" "${CURRENT_PACKAGES_DIR}/share/${PORT}/copyright")
