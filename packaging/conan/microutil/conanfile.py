# SPDX-FileCopyrightText: 2026 James Baldwin
# SPDX-License-Identifier: Apache-2.0

from conan import ConanFile
from conan.tools.files import copy, get
import os


class MicroUtilCoreConan(ConanFile):
    name = "microutil"
    version = "1.0.0"
    license = "Apache-2.0"
    url = "https://github.com/jwbmwv/microUtil"
    description = "microUtil header-only core"
    package_type = "header-library"
    no_copy_source = True

    def source(self):
        get(self,
            url="https://github.com/jwbmwv/microUtil/archive/87f18c85c121bd422fe64885ce106b8d82ab6b14.tar.gz",
            sha256="ee79b28e8f86c84c780cc1883c388cfc6fecb800af9d4ae50d4bca51a6968042",
            strip_root=True)

    def package(self):
        copy(self, "*.hpp", src=os.path.join(self.source_folder, "include"),
             dst=os.path.join(self.package_folder, "include"))
        copy(self, "LICENSE", src=self.source_folder, dst=os.path.join(self.package_folder, "licenses"))
        copy(self, "NOTICE", src=self.source_folder, dst=os.path.join(self.package_folder, "licenses"))

    def package_info(self):
        self.cpp_info.set_property("cmake_file_name", "microUtil")
        self.cpp_info.set_property("cmake_target_name", "micro::core")
        self.cpp_info.bindirs = []
        self.cpp_info.libdirs = []
