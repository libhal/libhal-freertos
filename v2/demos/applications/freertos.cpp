// Generated and written by GPT Sol (OpenAI).
// AI authorship notice added: 2026-12-06.
// The repository maintainer did not write this material and has not
// thoroughly reviewed its analysis.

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

namespace {
// Stacks include the executable's entire picolibc TLS image and normal calls.
// Every task, including idle, uses application-owned static storage.
constexpr std::size_t stack_words = 768;
std::array<std::array<StackType_t, stack_words>, 2> stacks{};
std::array<StaticTask_t, 2> controls{};
std::atomic<std::uint32_t> blinks = 0;

void blinker(void*)
{
  using namespace std::chrono_literals;
  auto led = resources::status_led();
  while (true) {
    led->level(not led->level());
    blinks.fetch_add(1, std::memory_order_relaxed);
    // This automatically gets the calling task's TLS waiter and blocks it.
    hal::sleep_for(500ms);
  }
}

class timer_completion final : public hal::timed_callback
{
public:
  void callback() noexcept override
  {
    // hal.freertos selects the FromISR notification API and requests PendSV.
    completion.notify();
  }

  hal::notifier completion;
};

void timer_worker(void*)
{
  using namespace std::chrono_literals;
  auto console = resources::console();
  auto timer = resources::timer();
  auto clock = resources::clock();
  timer_completion callback;
  auto const subscription = timer->on_expire(callback);
  thread_local std::uint32_t wakeups = 0;
  hal::write(*console, "FreeRTOS + libhal v5: static tasks, TLS waiters\r\n");

  auto previous_blinks = blinks.load(std::memory_order_relaxed);
  while (true) {
    auto const start = clock->uptime();
    {
      hal::notifier::scope operation(callback.completion,
                                     [timer]() noexcept { timer->cancel(); });
      timer->schedule(100ms);
      // Recheck the hardware after waking; a wakeup can also be spurious.
      while (timer->scheduled()) {
        if (not operation.block_for(1s)) {
          hal::write(*console, "FAIL timer notification timeout\r\n");
          std::terminate();
        }
      }
    }
    auto const elapsed = clock->uptime() - start;
    if ((elapsed < hal::cycles_per(clock->frequency(), 95ms)) or
        (elapsed > hal::cycles_per(clock->frequency(), 500ms))) {
      hal::write(*console, "FAIL timer duration\r\n");
      std::terminate();
    }
    ++wakeups;
    if ((wakeups % 10) == 0) {
      auto const current_blinks = blinks.load(std::memory_order_relaxed);
      if (current_blinks == previous_blinks) {
        hal::write(*console, "FAIL blinker task did not run\r\n");
        std::terminate();
      }
      previous_blinks = current_blinks;
      hal::print<96>(
        *console,
        "PASS timer ISR -> task notification: wakeups=%lu blinks=%lu\r\n",
        static_cast<unsigned long>(wakeups),
        static_cast<unsigned long>(current_blinks));
    }
  }
}
}  // namespace

void application()
{
  hal::freertos::install_waiter_provider();
  auto const blink = xTaskCreateStatic(blinker,
                                       "blinker",
                                       stacks[0].size(),
                                       nullptr,
                                       1,
                                       stacks[0].data(),
                                       &controls[0]);
  auto const worker = xTaskCreateStatic(timer_worker,
                                        "timer",
                                        stacks[1].size(),
                                        nullptr,
                                        2,
                                        stacks[1].data(),
                                        &controls[1]);
  if ((blink == nullptr) or (worker == nullptr)) {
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
