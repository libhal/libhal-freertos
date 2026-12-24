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

// This is not part of the module's interface, because programs that import
// hal.freertos link every interface file. The linker only takes this file if
// the program calls connect_stdio(). Otherwise, the streams defined below would
// replace the ones that the program does use.

module;

#include <cstdio>

// The streams are picolibc's FILE objects, so they only exist with picolibc.
#if defined(__PICOLIBC__)
#include <FreeRTOS.h>
#include <semphr.h>
#include <task.h>
#endif

module hal.freertos;

import std;

import hal;

namespace hal::freertos::inline v2 {
namespace {
// The serial port stdin, stdout and stderr use. Null until connect_stdio() is
// called. Only read with picolibc, below.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::serial* stdio_serial = nullptr;

// The receive count of the next byte stdin returns. Starting at 0 makes the
// first read begin with the oldest byte still in the receive buffer.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
[[maybe_unused]] hal::usize stdin_position = 0;
}  // namespace

void connect_stdio(hal::static_ref<hal::serial> p_serial)
{
  if (stdio_serial == &p_serial.get()) {
    // Starting over would make stdin repeat bytes it has already returned
    return;
  }
  stdio_serial = &p_serial.get();
  stdin_position = 0;
}
}  // namespace hal::freertos::inline v2

#if defined(__PICOLIBC__)
namespace hal::freertos::inline v2 {
namespace {
static_assert(configUSE_MUTEXES == 1);
static_assert(configSUPPORT_STATIC_ALLOCATION == 1);

// picolibc hands over one character per put() call. Locking there would let
// tasks mix their lines character by character, so each task collects its own
// line here, and only writing it out takes the mutex.
struct output_line
{
  std::array<hal::byte, 64> buffer{};
  // Always less than the buffer's size between calls
  hal::usize length = 0;
};
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
constinit thread_local output_line task_output{};

SemaphoreHandle_t output_mutex()
{
  static StaticSemaphore_t storage;
  static constinit SemaphoreHandle_t mutex = nullptr;

  // Created by the first task that prints rather than by connect_stdio(): a
  // FreeRTOS call with a critical section, made before the scheduler starts,
  // leaves interrupts masked until it does.
  taskENTER_CRITICAL();
  if (mutex == nullptr) {
    mutex = xSemaphoreCreateMutexStatic(&storage);
  }
  taskEXIT_CRITICAL();
  return mutex;
}

/// Write out the calling task's buffer and empty it
///
/// @return false - if the output was lost
bool write_task_output()
{
  auto const pending = std::span<hal::byte const>(task_output.buffer)
                         .first(std::exchange(task_output.length, 0));
  auto const scheduler = xTaskGetSchedulerState();
  if (scheduler == taskSCHEDULER_NOT_STARTED) {
    stdio_serial->write({ pending });
    return true;
  }

  // Waiting isn't allowed while the scheduler is suspended.
  TickType_t const wait =
    (scheduler == taskSCHEDULER_RUNNING) ? portMAX_DELAY : 0;
  auto* const mutex = output_mutex();
  if (xSemaphoreTake(mutex, wait) != pdTRUE) {
    return false;
  }
  stdio_serial->write({ pending });
  xSemaphoreGive(mutex);
  return true;
}

/// An interrupt can't take the mutex, and would use the interrupted task's
/// buffer.
bool can_use_stdio()
{
  return stdio_serial != nullptr and xPortIsInsideInterrupt() == pdFALSE;
}

int flush_output(FILE* /* p_file */) noexcept
{
  if (not can_use_stdio()) {
    return EOF;
  }
  if (task_output.length != 0 and not write_task_output()) {
    return EOF;
  }
  return 0;
}

int put_output(char p_character, FILE* /* p_file */) noexcept
{
  if (not can_use_stdio()) {
    return EOF;
  }
  task_output.buffer[task_output.length] = static_cast<hal::byte>(p_character);
  task_output.length++;
  if (p_character == '\n' or task_output.length == task_output.buffer.size()) {
    if (not write_task_output()) {
      return EOF;
    }
  }
  return static_cast<unsigned char>(p_character);
}

int get_stdin(FILE* /* p_file */) noexcept
{
  if (not can_use_stdio()) {
    return _FDEV_ERR;
  }
  // Show a prompt before waiting for the answer to it.
  flush_output(nullptr);

  while (stdio_serial->receive_count() == stdin_position) {
    using namespace std::chrono_literals;
    hal::sleep_for(1ms);
  }

  auto const buffer = stdio_serial->receive_buffer();
  auto const count = stdio_serial->receive_count();
  // When more bytes arrived than the buffer holds, the newest overwrote the
  // oldest, and only the last buffer.size() bytes are still there. Skip ahead
  // to the oldest of those. Unsigned math keeps this right when the counts
  // wrap.
  auto const unread = count - stdin_position;
  if (unread > buffer.size()) {
    stdin_position = count - buffer.size();
  }
  auto const byte = buffer[stdin_position];
  stdin_position++;
  return byte;
}

// Spelled out, since picolibc's FDEV_SETUP_STREAM leaves out `unget`, and
// Clang's extra warnings reject that in C++.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
FILE stdin_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_READ,
  .put = nullptr,
  .get = get_stdin,
  .flush = nullptr,
};
FILE output_stream = {
  .unget = 0,
  .flags = _FDEV_SETUP_WRITE,
  .put = put_output,
  .get = nullptr,
  .flush = flush_output,
};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)
}  // namespace
}  // namespace hal::freertos::inline v2

extern "C"
{
  // These replace libhal-arm-mcu's streams, which are weak definitions.
  FILE* const stdin = &hal::freertos::stdin_stream;
  FILE* const stdout = &hal::freertos::output_stream;
  FILE* const stderr = &hal::freertos::output_stream;
}
#endif
