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
#include <FreeRTOS.h>
#include <task.h>

module freertos_demos;

import std;
import hal;
import hal.util;
import hal.freertos;

// Two tasks at the same priority throw and catch hal::io_error in a loop and
// switch in the middle of every throw and every handler. libexcept keeps each
// task's exceptions in its TLS, so each task must only ever catch its own.
namespace {
constexpr std::size_t stack_words = 768;
std::array<std::array<StackType_t, stack_words>, 3> stacks{};
std::array<StaticTask_t, 3> controls{};
StaticTask_t* const thrower_controls = &controls[1];

// Catches by each thrower task of its own exception
std::array<std::atomic<std::uint32_t>, 2> own_catches{};
// Catches of another task's exception, or of an unexpected type
std::atomic<std::uint32_t> wrong_catches = 0;

struct unwind_guard
{
  ~unwind_guard()
  {
    // Yield while the exception is propagating, so the other task throws and
    // unwinds in between.
    taskYIELD();
  }
};

[[gnu::noinline]] void throw_from(void const* p_instance)
{
  unwind_guard guard;
  throw hal::io_error(p_instance);
}

void thrower(void* p_index)
{
  auto const index = reinterpret_cast<std::uintptr_t>(p_index);
  // The task's own control block identifies its exceptions
  auto const* const own = &thrower_controls[index];
  while (true) {
    try {
      throw_from(own);
    } catch (hal::io_error const& p_error) {
      // Block inside the handler, so the other task runs while this one has a
      // caught exception
      vTaskDelay(1);
      if (p_error.instance() == own) {
        own_catches[index].fetch_add(1, std::memory_order_relaxed);
      } else {
        wrong_catches.fetch_add(1, std::memory_order_relaxed);
      }
    } catch (...) {
      wrong_catches.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

// Prints both tasks' catch counts every second and stops on a failure
void reporter(void*)
{
  using namespace std::chrono_literals;
  auto console = resources::console();
  hal::write(*console, "\r\nlibexcept FreeRTOS exception test\r\n");
  std::array<std::uint32_t, 2> previous{};
  while (true) {
    hal::sleep_for(1s);
    if (wrong_catches.load(std::memory_order_relaxed) != 0) {
      hal::write(*console, "FAIL a task caught another task's exception\r\n");
      std::terminate();
    }
    std::array<std::uint32_t, 2> catches{};
    for (std::size_t i = 0; i < catches.size(); i++) {
      catches[i] = own_catches[i].load(std::memory_order_relaxed);
      if (catches[i] == previous[i]) {
        hal::write(*console, "FAIL a thrower task stopped catching\r\n");
        std::terminate();
      }
    }
    previous = catches;
    hal::print<64>(*console,
                   "PASS catches=%lu/%lu\r\n",
                   static_cast<unsigned long>(catches[0]),
                   static_cast<unsigned long>(catches[1]));
  }
}
}  // namespace

void application()
{
  hal::freertos::install_waiter_provider();
  auto const report = xTaskCreateStatic(reporter,
                                        "reporter",
                                        stacks[0].size(),
                                        nullptr,
                                        2,
                                        stacks[0].data(),
                                        &controls[0]);
  auto const thrower0 = xTaskCreateStatic(thrower,
                                          "thrower0",
                                          stacks[1].size(),
                                          reinterpret_cast<void*>(0),
                                          1,
                                          stacks[1].data(),
                                          &thrower_controls[0]);
  auto const thrower1 = xTaskCreateStatic(thrower,
                                          "thrower1",
                                          stacks[2].size(),
                                          reinterpret_cast<void*>(1),
                                          1,
                                          stacks[2].data(),
                                          &thrower_controls[1]);
  if ((report == nullptr) or (thrower0 == nullptr) or (thrower1 == nullptr)) {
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
