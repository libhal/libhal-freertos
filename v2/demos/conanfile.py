# Generated and written by GPT Sol (OpenAI).
# AI authorship notice added: 2026-12-06.
# The repository maintainer did not write this material and has not
# thoroughly reviewed its analysis.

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

required_conan_version = ">=2.18.0"


class Demos(ConanFile):
    settings = "os", "arch", "compiler", "build_type"
    options = {"platform": ["stm32f103c8"], "freertos_version": ["ANY"]}
    default_options = {"platform": "stm32f103c8", "freertos_version": "11.3.3"}

    def requirements(self):
        # The v5 ecosystem is currently published as alpha releases.
        self.requires("libhal/[>=5.0.0-alpha.30 <6, include_prerelease]")
        self.requires("libhal-util/[>=6.0.0-alpha.17 <7, include_prerelease]")
        # alpha.6 adds hal::cortex_m::interrupt_priority() and the usart
        # constructor that takes the receive buffer.
        self.requires(
            "libhal-arm-mcu/[>=2.0.0-alpha.6 <3, include_prerelease]")
        # The v2 provider is merged but not published; build its source first.
        self.requires(
            "libhal-freertos/latest",
            options={"freertos_version": str(self.options.freertos_version)})
        self.requires(f"freertos/{self.options.freertos_version}")
        self.requires("libexcept/[>=0.1.14 <0.2]")

    def build_requirements(self):
        self.tool_requires("cmake/[^4.5.0]")
        self.tool_requires("ninja/[^1.13.1]")
        self.tool_requires("libhal-cmake-util/[^5.0.16]")

    def validate(self):
        check_min_cppstd(self, "23")
        if (self.settings.os != "baremetal" or
                self.settings.arch != "cortex-m3" or
                self.settings.compiler != "clang"):
            raise ConanInvalidConfiguration(
                "The v5 demo requires LLVM/Clang and hal/mcu/stm32f103c8")

    def layout(self):
        folder = "-".join(str(value) for value in (
            self.options.platform, self.settings.compiler,
            self.settings.compiler.version, self.options.freertos_version))
        cmake_layout(self, build_folder=str(Path("build") / folder))

    def generate(self):
        tc = CMakeToolchain(self)
        tc.generator = "Ninja"
        tc.generate()
        CMakeDeps(self).generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()
