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
std::array<std::array<StackType_t, stack_words>, 4> stacks{};
std::array<StaticTask_t, 4> controls{};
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

// Catches by each thrower task of its own exception
std::array<std::atomic<std::uint32_t>, 2> own_catches{};
// Catches of another task's exception, or of an unexpected type
std::atomic<std::uint32_t> wrong_catches = 0;

struct unwind_guard
{
  ~unwind_guard()
  {
    // Yield while the exception is propagating, so the other task throws
    // and unwinds in between.
    taskYIELD();
  }
};

[[gnu::noinline]] void throw_from(void const* p_instance)
{
  unwind_guard guard;
  throw hal::io_error(p_instance);
}

// Two of these run at the same priority and switch in the middle of every
// throw and every handler. Each checks that it catches its own exception,
// which libexcept keeps apart in each task's TLS.
void thrower(void* p_index)
{
  auto const index = reinterpret_cast<std::uintptr_t>(p_index);
  // The task's own control block identifies its exceptions
  auto const* const own = &controls[2 + index];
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
  std::array<std::uint32_t, 2> previous_catches{};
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
      if (wrong_catches.load(std::memory_order_relaxed) != 0) {
        hal::write(*console, "FAIL a task caught another task's exception\r\n");
        std::terminate();
      }
      std::array<std::uint32_t, 2> catches{};
      for (std::size_t i = 0; i < catches.size(); i++) {
        catches[i] = own_catches[i].load(std::memory_order_relaxed);
        if (catches[i] == previous_catches[i]) {
          hal::write(*console, "FAIL thrower task did not run\r\n");
          std::terminate();
        }
      }
      previous_catches = catches;
      hal::print<128>(*console,
                      "PASS timer ISR -> task notification: wakeups=%lu "
                      "blinks=%lu catches=%lu/%lu\r\n",
                      static_cast<unsigned long>(wakeups),
                      static_cast<unsigned long>(current_blinks),
                      static_cast<unsigned long>(catches[0]),
                      static_cast<unsigned long>(catches[1]));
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
  auto const thrower0 = xTaskCreateStatic(thrower,
                                          "thrower0",
                                          stacks[2].size(),
                                          reinterpret_cast<void*>(0),
                                          1,
                                          stacks[2].data(),
                                          &controls[2]);
  auto const thrower1 = xTaskCreateStatic(thrower,
                                          "thrower1",
                                          stacks[3].size(),
                                          reinterpret_cast<void*>(1),
                                          1,
                                          stacks[3].data(),
                                          &controls[3]);
  if ((blink == nullptr) or (worker == nullptr) or (thrower0 == nullptr) or
      (thrower1 == nullptr)) {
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
