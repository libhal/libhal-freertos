// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

export module hal.freertos:stdio;

import hal;

namespace hal::freertos::inline v2 {
/**
 * @brief Connect the C library's stdin, stdout and stderr to a serial port that
 * FreeRTOS tasks share
 *
 * Use this instead of `hal::cortex_m::connect_stdio()`, whose streams are for
 * one context at a time. After this call, any task can use `std::printf()` and
 * the rest of stdio. Call it before or after the scheduler starts:
 *
 * ```cpp
 * hal::freertos::connect_stdio(resources::console());
 * std::printf("Starting...\n");  // works before the scheduler starts too
 * vTaskStartScheduler();
 * ```
 *
 * - Each task collects its output in its own 64 byte buffer, and holds a mutex
 *   while the buffer is written to the port. So lines of up to 64 bytes,
 *   counting the `'\n'`, never mix with another task's. Other tasks' output can
 *   land between the 64 byte pieces of a longer line.
 * - `stdout` and `stderr` share the buffer. It is written out at each `'\n'`,
 *   when it's full, on `std::fflush()`, and before `stdin` waits for input.
 *   `std::fflush()` only writes the calling task's output.
 * - Reading `stdin` waits until a byte arrives, sleeping between checks with
 *   `hal::sleep_for()`. Only one task may read `stdin` at a time.
 * - Interrupts can't print: the write fails and its output is lost. So does a
 *   write made while the scheduler is suspended, if another task was in the
 *   middle of writing.
 *
 * The buffer is in C++ thread-local storage, which FreeRTOS keeps in each
 * task's stack. A program that calls this function needs 68 more bytes in every
 * task's stack, including the idle task's.
 *
 * Each call replaces the previous port. Connecting the same port again does
 * nothing. Only call it while no task is using stdio.
 *
 * @param p_serial - the serial port to use for the rest of the program. Writing
 * to it directly as well can mix that output with a task's line.
 */
export void connect_stdio(hal::static_ref<hal::serial> p_serial);
}  // namespace hal::freertos::inline v2
