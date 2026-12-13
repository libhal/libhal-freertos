# Copyright 2026 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from pathlib import Path

from conan import ConanFile
from conan.errors import ConanInvalidConfiguration
from conan.tools.build import check_min_cppstd
from conan.tools.cmake import CMake, CMakeDeps, CMakeToolchain, cmake_layout
from conan.tools.files import copy

required_conan_version = ">=2.18.0"


class FreeRTOSIntegration(ConanFile):
    name = "libhal-freertos"
    license = "Apache-2.0"
    description = "FreeRTOS waiters and C++ task cleanup for libhal v5"
    package_type = "static-library"
    settings = "os", "arch", "compiler", "build_type"
    options = {"freertos_version": ["ANY"]}
    default_options = {"freertos_version": "11.3.3"}
    exports_sources = "CMakeLists.txt", "modules/*", "src/*", "tests/*"

    @property
    def run_qemu(self):
        return self.conf.get("user.libhal-freertos:run_qemu", default=False,
                             check_type=bool)

    def set_version(self):
        if not self.version:
            self.version = "2.0.0-alpha.1"

    def export_sources(self):
        copy(self, "LICENSE", src=str(Path(self.recipe_folder).parent),
             dst=self.export_sources_folder)

    def requirements(self):
        # libhal 5 and libhal-util 6 are only released as pre-releases
        # (alpha.N) so far. Remove include_prerelease once they are published.
        self.requires("libhal/[>=5.0.0-alpha.30 <6, include_prerelease]",
                      transitive_headers=True)
        self.requires("libhal-util/[>=6.0.0-alpha.17 <7, include_prerelease]",
                      transitive_headers=True)
        if self.settings.os == "baremetal":
            self.requires(f"freertos/{self.options.freertos_version}",
                          transitive_headers=True)

    def build_requirements(self):
        self.tool_requires("cmake/[^4.5.0]")
        self.tool_requires("ninja/[^1.13.1]")
        self.tool_requires("libhal-cmake-util/[^5.0.16]")
        if self.settings.os != "baremetal":
            self.test_requires("boost-ext-ut/2.3.1")

    def validate(self):
        if self.settings.compiler != "clang":
            raise ConanInvalidConfiguration(
                "Only LLVM/Clang is supported; GCC support is deferred")
        check_min_cppstd(self, "23")
        if self.run_qemu:
            if self.settings.os != "baremetal" or self.settings.arch != "cortex-m3":
                raise ConanInvalidConfiguration(
                    "The QEMU tests require baremetal Cortex-M3")
            if not self.dependencies["freertos"].options.configUSE_IDLE_HOOK:
                raise ConanInvalidConfiguration(
                    "The QEMU tests require freertos/*:configUSE_IDLE_HOOK=True")
            if int(str(self.dependencies["freertos"].options.FREERTOS_HEAP)) != 4:
                raise ConanInvalidConfiguration(
                    "The QEMU tests require freertos/*:FREERTOS_HEAP=4")
        if self.settings.os == "baremetal":
            kernel = self.dependencies["freertos"].options
            if not kernel.get_safe("configUSE_PICOLIBC_TLS", False):
                raise ConanInvalidConfiguration(
                    "Waiters require a picolibc toolchain and a kernel built with "
                    "configUSE_PICOLIBC_TLS=True")
            if (not kernel.configUSE_TASK_NOTIFICATIONS or
                    int(str(kernel.configTASK_NOTIFICATION_ARRAY_ENTRIES)) < 2):
                raise ConanInvalidConfiguration(
                    "Waiters need task notifications and two notification entries")

    def layout(self):
        folder = "-".join(str(value) for value in (
            self.settings.os, self.settings.arch, self.settings.compiler,
            self.settings.compiler.version))
        cmake_layout(self, build_folder=str(Path("build") / folder))

    def package_id(self):
        if self.info.settings.os == "baremetal":
            # Public inline code and task API types use the kernel's configuration.
            self.info.requires["freertos"].full_package_mode()

    def generate(self):
        tc = CMakeToolchain(self)
        tc.generator = "Ninja"
        tc.variables["LIBHAL_FREERTOS_HOST_TESTS"] = self.settings.os != "baremetal"
        tc.variables["LIBHAL_FREERTOS_QEMU_TESTS"] = self.run_qemu and not self.conf.get(
            "tools.build:skip_test", default=False, check_type=bool)
        tc.generate()
        CMakeDeps(self).generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()
        if self.settings.os != "baremetal" or self.run_qemu:
            cmake.ctest(["--output-on-failure"])

    def package(self):
        if self.settings.os != "baremetal":
            raise ConanInvalidConfiguration(
                "Host builds are simulated tests only and cannot be packaged")
        CMake(self).install()
        copy(self, "LICENSE", src=self.source_folder,
             dst=str(Path(self.package_folder) / "licenses"))

    def package_info(self):
        self.cpp_info.set_property("cmake_find_mode", "none")
        self.cpp_info.builddirs.append("lib/cmake")
