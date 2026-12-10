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

find_program(QEMU_SYSTEM_ARM qemu-system-arm REQUIRED)
add_executable(task-exit-test task_exit.cpp startup.cpp)
target_link_libraries(task-exit-test PRIVATE freertos-adapter)
libhal_apply_compile_options(task-exit-test)
target_link_options(task-exit-test PRIVATE
  -Wl,--defsym=__flash=0x1000 -Wl,--defsym=__flash_size=0x3ff000
  -Wl,--defsym=__ram=0x20000000 -Wl,--defsym=__ram_size=0x400000)
set_property(TARGET task-exit-test PROPERTY CROSSCOMPILING_EMULATOR
  "${QEMU_SYSTEM_ARM}" -machine mps2-an385 -nographic -monitor none -serial none
  -no-reboot -semihosting-config enable=on,target=native -kernel)
add_test(NAME task-exit COMMAND task-exit-test)
set_tests_properties(task-exit PROPERTIES TIMEOUT 30)
