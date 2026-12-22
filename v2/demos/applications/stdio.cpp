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

module;

#include <cinttypes>

#include <FreeRTOS.h>
#include <task.h>

module freertos_demos;

import std;
import hal;
import hal.freertos;

namespace {
// Stacks include the executable's entire picolibc TLS image and normal calls.
constexpr std::size_t stack_words = 768;
std::array<std::array<StackType_t, stack_words>, 3> stacks{};
std::array<StaticTask_t, 3> controls{};

/// Prints without waiting in between. Two tasks run this at the same priority,
/// so FreeRTOS switches between them in the middle of their lines.
void printer(void*)
{
  auto const* const name = pcTaskGetName(nullptr);
  for (std::uint32_t count = 0; true; count++) {
    std::printf("[%s] line %" PRIu32 " stays in one piece\n", name, count);
    if ((count % 16) == 15) {
      using namespace std::chrono_literals;
      std::printf("[%s] sleeping for 500 ms\n", name);
      hal::sleep_for(500ms);
    }
  }
}

/// Echoes each line typed at the console
void echo(void*)
{
  std::array<char, 32> line{};
  std::size_t length = 0;
  while (true) {
    int const character = std::getchar();
    bool const end_of_line = (character == '\r' or character == '\n');
    if (end_of_line and length != 0) {
      std::printf("[echo] %.*s\n", static_cast<int>(length), line.data());
      length = 0;
    } else if (not end_of_line and length < line.size()) {
      line[length] = static_cast<char>(character);
      length++;
    }
  }
}
}  // namespace

void application()
{
  hal::freertos::install_waiter_provider();
  std::printf("The scheduler isn't running yet, but printf() works\n");

  auto const red = xTaskCreateStatic(
    printer, "red", stack_words, nullptr, 1, stacks[0].data(), &controls[0]);
  auto const blue = xTaskCreateStatic(
    printer, "blue", stack_words, nullptr, 1, stacks[1].data(), &controls[1]);
  auto const echo_task = xTaskCreateStatic(
    echo, "echo", stack_words, nullptr, 2, stacks[2].data(), &controls[2]);
  if (red == nullptr or blue == nullptr or echo_task == nullptr) {
    std::terminate();
  }

  vTaskStartScheduler();
  std::terminate();
}

extern "C" void vApplicationGetIdleTaskMemory(StaticTask_t** p_control,
                                              StackType_t** p_stack,
                                              configSTACK_DEPTH_TYPE* p_depth)
{
  static StaticTask_t control;
  static std::array<StackType_t, 512> stack{};
  *p_control = &control;
  *p_stack = stack.data();
  *p_depth = stack.size();
}
