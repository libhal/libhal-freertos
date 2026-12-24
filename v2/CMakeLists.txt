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
project(libhal-freertos LANGUAGES CXX)
find_package(LibhalCMakeUtil REQUIRED)
find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)
libhal_project_init()

if(LIBHAL_FREERTOS_HOST_TESTS)
  add_library(freertos INTERFACE)
  target_include_directories(freertos INTERFACE tests/fake)
else()
  find_package(freertos REQUIRED)
endif()

libhal_add_library(freertos-adapter 
  MODULES
    modules/hal.freertos.cppm
    modules/mutex.cppm
    modules/stdio.cppm
    modules/ticks.cppm
  SOURCES
    src/mutex.cpp
    src/stdio.cpp
)
target_link_libraries(freertos-adapter PUBLIC libhal::libhal libhal::util freertos)
libhal_apply_compile_options(freertos-adapter)

if(LIBHAL_FREERTOS_HOST_TESTS)
  find_package(ut REQUIRED)
  find_package(Threads REQUIRED)
  enable_testing()
  add_executable(waiter-test tests/waiter.test.cpp)
  target_link_libraries(waiter-test PRIVATE freertos-adapter Boost::ut Threads::Threads)
  libhal_apply_compile_options(waiter-test)
  add_test(NAME waiter COMMAND waiter-test)
  set_tests_properties(waiter PROPERTIES TIMEOUT 300)
  add_executable(mutex-test tests/mutex.test.cpp)
  target_link_libraries(mutex-test PRIVATE freertos-adapter Boost::ut)
  libhal_apply_compile_options(mutex-test)
  add_test(NAME mutex COMMAND mutex-test)
  set_tests_properties(mutex PROPERTIES TIMEOUT 300)
else()
  set_target_properties(freertos-adapter PROPERTIES EXPORT_NAME freertos)
  libhal_install_library(freertos-adapter NAMESPACE libhal
    PACKAGE_NAME libhal-freertos)
endif()
