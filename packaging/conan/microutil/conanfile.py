from conan import ConanFile
from conan.tools.files import copy, get
import os


class MicroUtilCoreConan(ConanFile):
    name = "microutil"
    version = "0.1.0"
    license = "Apache-2.0"
    url = "https://github.com/jwbmwv/microUtil"
    description = "microUtil header-only core"
    package_type = "header-library"
    no_copy_source = True

    def source(self):
        get(self,
            url="https://github.com/jwbmwv/microUtil/archive/9885f27782da96ac0e41484c7546da9034278109.tar.gz",
            sha256="955ea15419a2e79af8d923455c5f15049a27a1eb8b7eb910784ada560631517c",
            strip_root=True)

    def package(self):
        copy(self, "*.hpp", src=os.path.join(self.source_folder, "include"),
             dst=os.path.join(self.package_folder, "include"))
        copy(self, "LICENSE.md", src=self.source_folder, dst=os.path.join(self.package_folder, "licenses"))
        copy(self, "NOTICE", src=self.source_folder, dst=os.path.join(self.package_folder, "licenses"))

    def package_info(self):
        self.cpp_info.set_property("cmake_file_name", "microUtil")
        self.cpp_info.set_property("cmake_target_name", "micro::core")
        self.cpp_info.bindirs = []
        self.cpp_info.libdirs = []
