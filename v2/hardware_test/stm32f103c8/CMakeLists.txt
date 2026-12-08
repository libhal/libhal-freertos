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

cmake_minimum_required(VERSION 4.5)
project(freertos_hardware LANGUAGES C CXX)
find_package(libhal-freertos REQUIRED)
find_package(freertos REQUIRED CONFIG)
add_executable(hardware_test main.cpp tls.c)
add_executable(tls_benchmark tls_benchmark/main.cpp tls_benchmark/access.cpp)
add_executable(tls_logic_benchmark tls_benchmark/main.cpp tls_benchmark/access.cpp)
target_compile_definitions(tls_logic_benchmark PRIVATE BENCHMARK_LOGIC_CAPTURE=1)
foreach(app IN ITEMS hardware_test tls_benchmark tls_logic_benchmark)
  target_compile_features(${app} PRIVATE cxx_std_23)
  target_compile_options(${app} PRIVATE -fno-rtti -Qunused-arguments)
  target_link_libraries(${app} PRIVATE libhal::freertos freertos)
  target_link_options(${app} PRIVATE
    -Wl,--defsym=__boot_flash=0x08000000
    -Wl,--defsym=__boot_flash_size=0x1000
    -Wl,--defsym=__flash=0x08001000
    -Wl,--defsym=__flash_size=0xf000
    -Wl,--defsym=__ram=0x20000000
    -Wl,--defsym=__ram_size=0x5000
    -Wl,--defsym=__stack_size=0x800
    "-Wl,-Map,${CMAKE_CURRENT_BINARY_DIR}/${app}.map")
  add_custom_command(TARGET ${app} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${app}>
      "${CMAKE_CURRENT_BINARY_DIR}/${app}.bin"
    VERBATIM)
endforeach()
# Keep the access routines opaque to the caller in both measured build types.
foreach(app IN ITEMS tls_benchmark tls_logic_benchmark)
  target_compile_options(${app} PRIVATE -fno-lto)
  target_link_options(${app} PRIVATE -fno-lto)
  target_compile_definitions(${app} PRIVATE
    BENCHMARK_BUILD_TYPE="${CMAKE_BUILD_TYPE}")
endforeach()
