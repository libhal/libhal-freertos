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
import hal.util;
import hal.freertos;

namespace {
// Stacks include the executable's entire picolibc TLS image and normal calls.
constexpr std::size_t stack_words = 768;
std::array<std::array<StackType_t, stack_words>, 2> stacks{};
std::array<StaticTask_t, 2> controls{};

/// Lists the devices on the I2C bus, over and over. Two tasks run this at the
/// same priority, so FreeRTOS switches between them in the middle of their
/// scans. Both find the same devices, because the lock in resources::i2c()
/// makes each transaction wait for the other task's to finish.
void scanner(void*)
{
  auto const* const name = pcTaskGetName(nullptr);
  auto i2c = resources::i2c();
  while (true) {
    using namespace std::chrono_literals;
    try {
      std::uint32_t found = 0;
      // 0x00-0x07 and 0x78-0x7F are reserved addresses.
      for (hal::byte address = 0x08; address < 0x78; address++) {
        if (hal::probe(*i2c, address)) {
          std::printf("[%s] found 0x%02" PRIX8 "\n", name, address);
          found++;
        }
      }
      std::printf("[%s] %" PRIu32 " devices\n", name, found);
    } catch (hal::exception const& error) {
      std::printf("[%s] %s\n", name, error.what());
    }
    hal::sleep_for(500ms);
  }
}
}  // namespace

void application()
{
  hal::freertos::install_waiter_provider();
  std::printf("Two tasks are sharing one I2C bus\n");

  auto const red = xTaskCreateStatic(
    scanner, "red", stack_words, nullptr, 1, stacks[0].data(), &controls[0]);
  auto const blue = xTaskCreateStatic(
    scanner, "blue", stack_words, nullptr, 1, stacks[1].data(), &controls[1]);
  if (red == nullptr or blue == nullptr) {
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
