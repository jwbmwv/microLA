vcpkg_from_github(
    OUT_SOURCE_PATH SOURCE_PATH
    REPO jwbmwv/microUtil
    REF 9885f27782da96ac0e41484c7546da9034278109
    SHA512 dc451c16b6eefb51a7e61a62553390bbb8421e858842873bf4450c2ff1e0a29a2bcabe23bea43cdec76e9361f892b7a4dd9a4a60f6a90d947afc647c7bc38303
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
vcpkg_install_copyright(FILE_LIST "${SOURCE_PATH}/LICENSE.md")
