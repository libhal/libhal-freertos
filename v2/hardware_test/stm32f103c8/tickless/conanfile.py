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

from conan import ConanFile
from conan.errors import ConanInvalidConfiguration
from conan.tools.cmake import CMake, CMakeDeps, CMakeToolchain, cmake_layout


class TicklessHardwareTest(ConanFile):
    settings = "os", "arch", "compiler", "build_type"

    options = {"clock_mhz": [8, 72], "tick_bits": [16, 32]}
    default_options = {"clock_mhz": 8, "tick_bits": 32,
                       "freertos/*:configUSE_TICKLESS_IDLE": True}

    def configure(self):
        self.options["freertos/*"].configUSE_16_BIT_TICKS = int(str(self.options.tick_bits)) == 16

    def requirements(self):
        self.requires("libhal-freertos/2.0.0-tickless-hardware",
                      options={"freertos_version": "11.3.3"})
        self.requires("freertos/11.3.3", transitive_headers=True)

    def build_requirements(self):
        self.tool_requires("cmake/[^4.5.0]")
        self.tool_requires("ninja/[^1.13.1]")

    def validate(self):
        if (self.settings.os != "baremetal" or
                self.settings.arch != "cortex-m3" or
                self.settings.compiler != "clang"):
            raise ConanInvalidConfiguration(
                "This hardware test requires LLVM/Clang and STM32F103C8")
        kernel = self.dependencies["freertos"].options
        if not kernel.configUSE_TICKLESS_IDLE:
            raise ConanInvalidConfiguration("The hardware test requires a tickless kernel")
        if bool(kernel.configUSE_16_BIT_TICKS) != (int(str(self.options.tick_bits)) == 16):
            raise ConanInvalidConfiguration("Kernel tick width must match tick_bits")

    def layout(self):
        cmake_layout(self, build_folder=f"build/{self.options.clock_mhz}mhz-{self.options.tick_bits}bit")

    def generate(self):
        tc = CMakeToolchain(self)
        tc.generator = "Ninja"
        tc.variables["TICKLESS_CPU_MHZ"] = int(str(self.options.clock_mhz))
        tc.variables["TICKLESS_TICK_BITS"] = int(str(self.options.tick_bits))
        tc.generate()
        CMakeDeps(self).generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()
