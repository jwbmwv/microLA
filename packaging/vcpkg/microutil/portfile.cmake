# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO jwbmwv/microUtil
    REF 87f18c85c121bd422fe64885ce106b8d82ab6b14
    SHA512 9d4ebbfdf83732d5ea954a2118305358b0d89fbb4e7ed0adaa153cdab643eedcc0e6fb5147226047be23190cec27a3c229826e4efc104bfce8aede4d1fa5dcb9
    HEAD_REF main
)
vcpkg_cmake_configure(
    SOURCE_PATH "${SOURCE_PATH}"
    OPTIONS
        -DMICROUTIL_WITH_ETL=OFF
        -DMICROUTIL_WITH_MDSPAN=OFF
        -DMICROUTIL_BUILD_TESTS=OFF
        -DMICROUTIL_INSTALL=ON
)
vcpkg_cmake_install()
vcpkg_cmake_config_fixup(CONFIG_PATH lib/cmake/microUtil)
file(REMOVE_RECURSE "${CURRENT_PACKAGES_DIR}/debug" "${CURRENT_PACKAGES_DIR}/lib" "${CURRENT_PACKAGES_DIR}/share/microUtil")
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE" "${SOURCE_PATH}/NOTICE")
