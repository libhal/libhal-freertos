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

#include <FreeRTOS.h>
#include <task.h>

import std;
import hal;
import hal.freertos;

#include <boost/ut.hpp>

struct fake_task
{
  std::array<unsigned int, 3> notifications{};
};

namespace {
thread_local fake_task task;
thread_local TickType_t now = 0;
thread_local BaseType_t rollovers = 0;
thread_local bool in_interrupt = false;
thread_local bool abort_once = false;
thread_local unsigned int task_handle_queries = 0;
thread_local unsigned int task_notifications = 0;
thread_local unsigned int isr_notifications = 0;
thread_local unsigned int yields = 0;
thread_local std::vector<TickType_t> waits;
thread_local std::vector<TickType_t> sleeps;
thread_local void (*on_wait)() = nullptr;

void advance(TickType_t p_ticks)
{
  auto const before = now;
  now = static_cast<TickType_t>(now + p_ticks);
  if (now < before) {
    rollovers++;
  }
}

void reset()
{
  now = 0;
  rollovers = 0;
  in_interrupt = false;
  abort_once = false;
  task_notifications = 0;
  isr_notifications = 0;
  yields = 0;
  waits.clear();
  sleeps.clear();
  on_wait = nullptr;
  std::ranges::fill(task.notifications, 0U);
}
}  // namespace

// NOLINTBEGIN(readability-identifier-naming): Implement the FreeRTOS C ABI.
extern "C"
{
  BaseType_t xPortIsInsideInterrupt(void)
  {
    return in_interrupt;
  }
  BaseType_t xTaskGetSchedulerState(void)
  {
    return taskSCHEDULER_RUNNING;
  }
  TaskHandle_t xTaskGetCurrentTaskHandle(void)
  {
    ++task_handle_queries;
    return &task;
  }
  BaseType_t xTaskNotifyIndexed(TaskHandle_t p_task,
                                UBaseType_t p_index,
                                unsigned int p_value,
                                eNotifyAction)
  {
    ++task_notifications;
    p_task->notifications[p_index] |= p_value;
    return pdTRUE;
  }
  BaseType_t xTaskNotifyIndexedFromISR(TaskHandle_t p_task,
                                       UBaseType_t p_index,
                                       unsigned int p_value,
                                       eNotifyAction,
                                       BaseType_t* p_woken)
  {
    ++isr_notifications;
    p_task->notifications[p_index] |= p_value;
    *p_woken = pdTRUE;
    return pdTRUE;
  }
  void fake_yield(BaseType_t p_woken)
  {
    yields += p_woken != pdFALSE;
  }
  // NOLINTNEXTLINE(bugprone-easily-swappable-parameters): Exact FreeRTOS C ABI.
  unsigned int ulTaskNotifyTakeIndexed(UBaseType_t p_index,
                                       BaseType_t p_clear,
                                       TickType_t p_ticks)
  {
    if (p_clear != pdTRUE) {
      std::terminate();
    }
    waits.push_back(p_ticks);
    if ((task.notifications[p_index] == 0U) and (on_wait != nullptr)) {
      std::exchange(on_wait, nullptr)();
    }
    if (task.notifications[p_index] != 0U) {
      return std::exchange(task.notifications[p_index], 0U);
    }
    if (p_ticks != 0U) {
      advance(abort_once ? 1U : p_ticks);
      abort_once = false;
    }
    return 0;
  }
  void vTaskDelay(TickType_t p_ticks)
  {
    sleeps.push_back(p_ticks);
    advance(abort_once ? 1U : p_ticks);
    abort_once = false;
  }
  TickType_t xTaskGetTickCount(void)
  {
    return now;
  }
  void vTaskSetTimeOutState(TimeOut_t* p_time)
  {
    *p_time = { .xOverflowCount = rollovers, .xTimeOnEntering = now };
  }
}  // extern "C"
// NOLINTEND(readability-identifier-naming)

int main()
try {
  using namespace boost::ut;
  using namespace std::chrono_literals;
  hal::freertos::install_waiter_provider();

  "provider constructs a stable waiter once per actual thread"_test = [] {
    reset();
    auto* const first = &hal::current_waiter();
    expect(task_handle_queries == 1U);
    expect(&hal::current_waiter() == first);
    expect(task_handle_queries == 1U);

    std::binary_semaphore ready{ 0 };
    std::binary_semaphore finish{ 0 };
    hal::blocking_waiter* second = nullptr;
    bool stable = false;
    std::jthread other([&] {
      second = &hal::current_waiter();
      stable =
        (&hal::current_waiter() == second) and (task_handle_queries == 1U);
      ready.release();
      finish.acquire();
    });
    ready.acquire();
    expect(second != first);
    expect(stable);
    expect(&hal::current_waiter() == first);
    finish.release();
    other.join();
  };
  "notifications latch and coalesce before blocking"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    first.notify();
    first.notify();
    expect(task.notifications[1] == 1U);
    first.block();
    expect(now == 0U);
    expect(task.notifications[1] == 0U);
    expect(task_notifications == 2U);
  };
  "task and ISR notifications target another thread's captured waiter"_test =
    [] {
      for (auto const from_interrupt : { false, true }) {
        reset();
        auto& first = hal::current_waiter();
        hal::notifier notifier;
        std::binary_semaphore ready{ 0 };
        std::binary_semaphore finish{ 0 };
        bool notified = false;
        std::jthread other([&] {
          hal::notifier::scope operation(notifier, hal::notifier::no_disarm{});
          ready.release();
          finish.acquire();
          notified = operation.block_for(0ns);
        });
        ready.acquire();
        in_interrupt = from_interrupt;
        notifier.notify();
        in_interrupt = false;
        expect(isr_notifications == static_cast<unsigned int>(from_interrupt));
        expect(task_notifications ==
               static_cast<unsigned int>(not from_interrupt));
        expect(yields == static_cast<unsigned int>(from_interrupt));
        expect(not first.block_for(0ns));
        finish.release();
        other.join();
        expect(notified);
      }
    };
  "clear preserves other notification slots"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    task.notifications[0] = 42U;
    first.notify();
    first.clear();
    expect(not first.block_for(0ns));
    expect(task.notifications[0] == 42U);
  };
  "timeouts round upward and include tick phase"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    expect(not first.block_for(1500us));
    expect(waits == std::vector<TickType_t>{ 0, 3 });
    expect(not first.block_for(-1ns));
    expect(waits.back() == 0U);
    expect(not first.block_for(1ns));
    expect(waits.back() == 2U);
    expect(not first.block_for(2ms));
    expect(waits.back() == 3U);
  };
  "timeout handles rollover and aborted delay"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    now = 65535;
    abort_once = true;
    expect(not first.block_for(1ms));
    expect(now == 1U);
    expect(waits == std::vector<TickType_t>{ 0, 2, 1 });
  };
  "long waits stay finite and chunk without early timeout"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    expect(not first.block_for(70s));
    expect(waits == std::vector<TickType_t>{ 0, 65534, 4467 });
  };
  "maximum duration conversion stays finite"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    now = 5;
    on_wait = +[] {
      // The first check doesn't wait, so let the notification come later
      on_wait = +[] { hal::current_waiter().notify(); };
    };
    expect(first.block_for(hal::time_duration::max()));
    expect(waits.back() == portMAX_DELAY - 1U);
  };
  "notifications don't move a deadline"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    auto const deadline = first.now() + 10ms;
    advance(4);
    first.notify();
    expect(first.block_until(deadline));
    expect(not first.block_until(deadline));
    expect(now == 11U);
    expect(waits == std::vector<TickType_t>{ 0, 0, 7 });
  };
  "a latched notification counts after the deadline"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    auto const deadline = first.now() + 1ms;
    advance(5);
    first.notify();
    expect(first.block_until(deadline));
    expect(not first.block_until(deadline));
    expect(now == 5U);
  };
  "waiting for something else counts toward a deadline"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    auto const deadline = first.now() + 10ms;
    hal::sleep_for(3ms);
    expect(not first.block_for(2ms));
    expect(not first.block_until(deadline));
    expect(now == 11U);
  };
  "a deadline lasts through more than one rollover"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    now = 65000;
    auto const deadline = first.now() + 200s;
    expect(not first.block_until(deadline));
    expect(rollovers == 4_i);
    expect(now == static_cast<TickType_t>(65000U + 200'001U));
  };
  "sleep ignores notifications and tolerates early returns"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    first.notify();
    abort_once = true;
    hal::sleep_for(1ms);
    expect(sleeps == std::vector<TickType_t>{ 2, 1 });
    expect(first.block_for(0ns));
    hal::sleep_for(-1ns);
    expect(sleeps.size() == 2U);
  };
  "notifier scope wakes and clears the captured task waiter"_test = [] {
    reset();
    auto& first = hal::current_waiter();
    hal::notifier notifier;
    {
      hal::notifier::scope operation(notifier, hal::notifier::no_disarm{});
      on_wait = +[] { hal::current_waiter().notify(); };
      expect(operation.block_for(1ms));
      first.notify();
    }
    expect(not first.block_for(0ns));
    notifier.notify();
    expect(not first.block_for(0ns));
  };
} catch (...) {
  return 1;
}
