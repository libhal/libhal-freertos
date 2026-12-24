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
project(freertos_demos LANGUAGES CXX)

find_package(LibhalCMakeUtil REQUIRED)
find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)
find_package(libhal-arm-mcu REQUIRED)
find_package(libhal-freertos REQUIRED)
find_package(freertos CONFIG REQUIRED)
find_package(libexcept REQUIRED)

libhal_project_init()

add_executable(freertos_demo)
target_sources(freertos_demo PRIVATE
    FILE_SET CXX_MODULES FILES resource_list.cppm
)
target_sources(freertos_demo PRIVATE
    main.cpp
    platforms/stm32f103c8.cpp
    applications/freertos.cpp
)
target_compile_features(freertos_demo PRIVATE cxx_std_23)
target_link_libraries(freertos_demo PRIVATE
    libhal::libhal libhal::util libhal::arm-mcu libhal::freertos freertos
)
libhal_apply_compile_options(freertos_demo)
libhal_create_hex_file_from(freertos_demo)
libhal_create_binary_file_from(freertos_demo)
libhal_print_size_of(freertos_demo)

add_executable(stdio)
target_sources(stdio PRIVATE
    FILE_SET CXX_MODULES FILES resource_list.cppm
)
target_sources(stdio PRIVATE
    main.cpp
    platforms/stm32f103c8.cpp
    applications/stdio.cpp
)
target_compile_features(stdio PRIVATE cxx_std_23)
target_link_libraries(stdio PRIVATE
    libhal::libhal libhal::util libhal::arm-mcu libhal::freertos freertos
)
libhal_apply_compile_options(stdio)
libhal_create_hex_file_from(stdio)
libhal_create_binary_file_from(stdio)
libhal_print_size_of(stdio)

add_executable(shared_i2c)
target_sources(shared_i2c PRIVATE
    FILE_SET CXX_MODULES FILES resource_list.cppm
)
target_sources(shared_i2c PRIVATE
    main.cpp
    platforms/stm32f103c8.cpp
    applications/shared_i2c.cpp
)
target_compile_features(shared_i2c PRIVATE cxx_std_23)
target_link_libraries(shared_i2c PRIVATE
    libhal::libhal libhal::util libhal::arm-mcu libhal::freertos freertos
)
libhal_apply_compile_options(shared_i2c)
libhal_create_hex_file_from(shared_i2c)
libhal_create_binary_file_from(shared_i2c)
libhal_print_size_of(shared_i2c)

add_executable(exception_test)
target_sources(exception_test PRIVATE
    FILE_SET CXX_MODULES FILES resource_list.cppm
)
target_sources(exception_test PRIVATE
    main.cpp
    exceptions/allocator.cpp
    platforms/stm32f103c8.cpp
    exceptions/application.cpp
)
target_compile_features(exception_test PRIVATE cxx_std_23)
target_link_libraries(exception_test PRIVATE
    libhal::libhal libhal::util libhal::arm-mcu libhal::freertos freertos
    libexcept::libexcept
)
libhal_apply_compile_options(exception_test)
libhal_create_hex_file_from(exception_test)
libhal_create_binary_file_from(exception_test)
libhal_print_size_of(exception_test)

foreach(demo freertos_demo stdio shared_i2c exception_test)
    # The demos don't print floats, so link picolibc's printf() without them,
    # which saves about 5 KB. It still prints 64-bit integers, and prints
    # "*float*" for a float. To print floats, remove this option.
    target_link_options(${demo} PRIVATE
        LINKER:--defsym=vfprintf=__l_vfprintf
    )
endforeach()
