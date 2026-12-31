# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

from conan import ConanFile
from conan.tools.build import check_min_cppstd
from conan.tools.cmake import CMakeToolchain, CMake, cmake_layout, CMakeDeps

class MicroLAConan(ConanFile):
    name = "microla"
    version = "1.0.0"
    license = "Apache-2.0"
    author = "James Baldwin"
    url = "https://github.com/jwbmwv/microLA"
    description = "High-performance C++20 linear algebra library for embedded systems"
    topics = ("linear-algebra", "matrix", "vector", "embedded", "simd", "quaternion")
    settings = "os", "compiler", "build_type", "arch"
    options = {
        "enable_tests": [True, False],
        "enable_benchmarks": [True, False],
        "enable_examples": [True, False],
        "enable_neon": [True, False],
        "enable_cmsis": [True, False],
    }
    default_options = {
        "enable_tests": False,
        "enable_benchmarks": False,
        "enable_examples": False,
        "enable_neon": False,
        "enable_cmsis": False,
    }
    exports_sources = (
        "CMakeLists.txt", "VERSION", "LICENSE", "NOTICE", "include/*", "cmake/*",
        "tests/*", "benchmarks/*", "examples/*",
    )
    no_copy_source = True

    def requirements(self):
        self.requires("microutil/1.0.0", transitive_headers=True)
        if self.options.enable_tests:
            self.requires("gtest/1.14.0")

    def layout(self):
        cmake_layout(self)

    def validate(self):
        if self.settings.get_safe("compiler.cppstd"):
            check_min_cppstd(self, "20")

    def generate(self):
        deps = CMakeDeps(self)
        deps.generate()
        tc = CMakeToolchain(self)
        tc.variables["CMAKE_CXX_EXTENSIONS"] = False
        tc.variables["CMAKE_CXX_STANDARD"] = "20"
        tc.variables["CMAKE_CXX_STANDARD_REQUIRED"] = True
        tc.variables["CMAKE_INSTALL_DOCDIR"] = "licenses"
        tc.variables["MICROLA_BUILD_TESTS"] = self.options.enable_tests
        tc.variables["MICROLA_BUILD_BENCHMARKS"] = self.options.enable_benchmarks
        tc.variables["MICROLA_BUILD_EXAMPLES"] = self.options.enable_examples
        tc.variables["MICROLA_ENABLE_NEON"] = self.options.enable_neon
        tc.variables["MICROLA_ENABLE_CMSIS"] = self.options.enable_cmsis
        tc.generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()

    def package(self):
        cmake = CMake(self)
        cmake.install()

    def package_info(self):
        self.cpp_info.set_property("cmake_file_name", "microla")
        self.cpp_info.set_property("cmake_target_name", "microla::microla")
        self.cpp_info.requires = ["microutil::microutil"]
        self.cpp_info.bindirs = []
        self.cpp_info.libdirs = []
        self.cpp_info.defines = ["MICROLA_AUTODETECT_SIMD", "MICROLA_USE_LONG_DOUBLE_INTERMEDIATES=1"]

        if self.options.enable_neon:
            self.cpp_info.defines.append("CONFIG_MICROLA_NEON")
        if self.options.enable_cmsis:
            self.cpp_info.defines.append("CONFIG_MICROLA_CMSIS")

    def package_id(self):
        self.info.clear()
