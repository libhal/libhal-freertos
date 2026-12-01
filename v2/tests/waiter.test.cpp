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
  void* tls = nullptr;
  std::array<unsigned int, 3> notifications{};
};

namespace {
std::array<fake_task, 2> tasks;
TaskHandle_t running = &tasks[0];
TickType_t now = 0;
bool in_interrupt = false;
bool abort_once = false;
unsigned int task_notifications = 0;
unsigned int isr_notifications = 0;
unsigned int yields = 0;
std::vector<TickType_t> waits;
std::vector<TickType_t> sleeps;
void (*on_wait)() = nullptr;

// Permanent task/waiter pairs, as required by the provider's lifetime contract.
hal::freertos::task_waiter first(&tasks[0]);
hal::freertos::task_waiter second(&tasks[1]);

void reset()
{
  running = &tasks[0];
  now = 0;
  in_interrupt = false;
  abort_once = false;
  task_notifications = 0;
  isr_notifications = 0;
  yields = 0;
  waits.clear();
  sleeps.clear();
  on_wait = nullptr;
  for (auto& task : tasks) {
    std::ranges::fill(task.notifications, 0U);
  }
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
    return running;
  }
  void* pvTaskGetThreadLocalStoragePointer(TaskHandle_t p_task,
                                           BaseType_t p_index)
  {
    if (p_index != 0) {
      std::terminate();
    }
    return (p_task == nullptr ? running : p_task)->tls;
  }
  void vTaskSetThreadLocalStoragePointer(TaskHandle_t p_task,
                                         BaseType_t p_index,
                                         void* p_pointer)
  {
    if (p_index != 0) {
      std::terminate();
    }
    p_task->tls = p_pointer;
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
    if ((running->notifications[p_index] == 0U) and (on_wait != nullptr)) {
      std::exchange(on_wait, nullptr)();
    }
    if (running->notifications[p_index] != 0U) {
      return std::exchange(running->notifications[p_index], 0U);
    }
    now = static_cast<TickType_t>(now + (abort_once ? 1U : p_ticks));
    abort_once = false;
    return 0;
  }
  void vTaskDelay(TickType_t p_ticks)
  {
    sleeps.push_back(p_ticks);
    now = static_cast<TickType_t>(now + (abort_once ? 1U : p_ticks));
    abort_once = false;
  }
  TickType_t xTaskGetTickCount(void)
  {
    return now;
  }
}  // extern "C"
// NOLINTEND(readability-identifier-naming)

int main()
try {
  using namespace boost::ut;
  using namespace std::chrono_literals;
  hal::freertos::install_waiter_provider();

  "provider follows the running task"_test = [] {
    reset();
    expect(&hal::current_waiter() == &first);
    running = &tasks[1];
    expect(&hal::current_waiter() == &second);
  };
  "notifications latch and coalesce before blocking"_test = [] {
    reset();
    first.notify();
    first.notify();
    expect(tasks[0].notifications[1] == 1U);
    first.block();
    expect(now == 0U);
    expect(tasks[0].notifications[1] == 0U);
    expect(task_notifications == 2U);
  };
  "ISR notification targets another task and yields"_test = [] {
    reset();
    in_interrupt = true;
    second.notify();
    in_interrupt = false;
    expect(isr_notifications == 1U);
    expect(task_notifications == 0U);
    expect(yields == 1U);
    expect(not first.block_for(0ns));
    running = &tasks[1];
    expect(second.block_for(0ns));
  };
  "clear preserves other notification slots"_test = [] {
    reset();
    tasks[0].notifications[0] = 42U;
    first.notify();
    first.clear();
    expect(not first.block_for(0ns));
    expect(tasks[0].notifications[0] == 42U);
  };
  "timeouts round upward and include tick phase"_test = [] {
    reset();
    expect(not first.block_for(1500us));
    expect(waits == std::vector<TickType_t>{ 3 });
    expect(not first.block_for(-1ns));
    expect(waits.back() == 0U);
  };
  "timeout handles rollover and aborted delay"_test = [] {
    reset();
    now = 65535;
    abort_once = true;
    expect(not first.block_for(1ms));
    expect(now == 1U);
    expect(waits == std::vector<TickType_t>{ 2, 1 });
  };
  "long waits stay finite and chunk without early timeout"_test = [] {
    reset();
    expect(not first.block_for(70s));
    expect(waits == std::vector<TickType_t>{ 65534, 4468 });
  };
  "maximum duration conversion stays finite"_test = [] {
    reset();
    first.notify();
    expect(first.block_for(hal::time_duration::max()));
    expect(waits.front() < portMAX_DELAY);
  };
  "sleep ignores notifications and tolerates early returns"_test = [] {
    reset();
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
    hal::notifier notifier;
    {
      hal::notifier::scope operation(notifier, hal::notifier::no_disarm{});
      on_wait = +[] { first.notify(); };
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
