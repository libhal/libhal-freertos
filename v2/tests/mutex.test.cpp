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
#include <semphr.h>
#include <task.h>

import std;
import hal;
import hal.freertos;

#include <boost/ut.hpp>

namespace {
BaseType_t scheduler_state = taskSCHEDULER_RUNNING;
TickType_t now = 0;
// The tick at which another task gives the mutex back, if there is one
std::optional<TickType_t> given_back_at;
bool abort_once = false;
int created = 0;
int given = 0;
std::vector<TickType_t> waits;

void reset()
{
  scheduler_state = taskSCHEDULER_RUNNING;
  now = 0;
  given_back_at.reset();
  abort_once = false;
  created = 0;
  given = 0;
  waits.clear();
}
}  // namespace

// NOLINTBEGIN(readability-identifier-naming): Implement the FreeRTOS C ABI.
extern "C"
{
  BaseType_t xPortIsInsideInterrupt(void)
  {
    return pdFALSE;
  }
  BaseType_t xTaskGetSchedulerState(void)
  {
    return scheduler_state;
  }
  TickType_t xTaskGetTickCount(void)
  {
    return now;
  }
  SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* p_storage)
  {
    created++;
    p_storage->taken = false;
    return p_storage;
  }
  BaseType_t xSemaphoreTake(SemaphoreHandle_t p_mutex, TickType_t p_ticks)
  {
    waits.push_back(p_ticks);
    if (p_mutex->taken and p_ticks != 0) {
      if (std::exchange(abort_once, false)) {
        now++;
      } else if (given_back_at.has_value() and
                 *given_back_at - now <= p_ticks) {
        now = *given_back_at;
        p_mutex->taken = false;
      } else {
        now = static_cast<TickType_t>(now + p_ticks);
      }
    }
    if (p_mutex->taken) {
      return pdFALSE;
    }
    p_mutex->taken = true;
    return pdTRUE;
  }
  BaseType_t xSemaphoreGive(SemaphoreHandle_t p_mutex)
  {
    given++;
    p_mutex->taken = false;
    return pdTRUE;
  }

  // The waiter needs these to link. Nothing here calls them.
  TaskHandle_t xTaskGetCurrentTaskHandle(void)
  {
    std::terminate();
  }
  BaseType_t xTaskNotifyIndexed(TaskHandle_t,
                                UBaseType_t,
                                unsigned int,
                                eNotifyAction)
  {
    std::terminate();
  }
  BaseType_t xTaskNotifyIndexedFromISR(TaskHandle_t,
                                       UBaseType_t,
                                       unsigned int,
                                       eNotifyAction,
                                       BaseType_t*)
  {
    std::terminate();
  }
  void fake_yield(BaseType_t)
  {
    std::terminate();
  }
  unsigned int ulTaskNotifyTakeIndexed(UBaseType_t, BaseType_t, TickType_t)
  {
    std::terminate();
  }
  void vTaskDelay(TickType_t)
  {
    std::terminate();
  }
}  // extern "C"
// NOLINTEND(readability-identifier-naming)

int main()
try {
  using namespace boost::ut;
  using namespace std::chrono_literals;

  static_assert(hal::timed_lockable<hal::freertos::mutex>);

  "lock() and unlock() take and give the FreeRTOS mutex"_test = [] {
    // Setup
    reset();
    hal::freertos::mutex mutex;
    hal::basic_lock& lock = mutex;

    // Exercise
    lock.lock();
    bool const taken_twice = mutex.try_lock();
    lock.unlock();
    bool const taken_again = mutex.try_lock();

    // Verify
    expect(not taken_twice);
    expect(taken_again);
    expect(created == 1_i);
    expect(given == 1_i);
    expect(waits.front() == portMAX_DELAY);
  };

  "lock() keeps waiting after an aborted wait"_test = [] {
    // Setup
    reset();
    hal::freertos::mutex mutex;
    mutex.lock();
    waits.clear();
    abort_once = true;
    given_back_at = 5;

    // Exercise
    mutex.lock();

    // Verify
    expect(waits.size() == 2_u);
    expect(now == 5_u);
  };

  "nothing is locked before the scheduler starts"_test = [] {
    // Setup
    reset();
    scheduler_state = taskSCHEDULER_NOT_STARTED;
    hal::freertos::mutex mutex;

    // Exercise
    mutex.lock();
    bool const tried = mutex.try_lock();
    bool const timed = mutex.try_lock_for(1ms);
    mutex.unlock();

    // Verify
    expect(tried);
    expect(timed);
    expect(created == 0_i);
    expect(waits.empty());
    expect(given == 0_i);
  };

  "try_lock_for() gets a lock that's given back in time"_test = [] {
    // Setup
    reset();
    hal::freertos::mutex mutex;
    mutex.lock();
    given_back_at = 3;

    // Exercise
    bool const locked = mutex.try_lock_for(10ms);

    // Verify
    expect(locked);
    expect(now == 3_u);
  };

  "try_lock_for() never gives up early"_test = [] {
    // Setup
    reset();
    hal::freertos::mutex mutex;
    mutex.lock();
    waits.clear();

    // Exercise
    bool const locked = mutex.try_lock_for(2500us);

    // Verify: 3 ticks, plus 1 for the tick that has already started
    expect(not locked);
    expect(waits == std::vector<TickType_t>{ 0, 4 });
  };

  "try_lock_for() without a positive duration tries once"_test = [] {
    // Setup
    reset();
    hal::freertos::mutex mutex;
    mutex.lock();
    waits.clear();

    // Exercise
    bool const zero = mutex.try_lock_for(0ms);
    bool const negative = mutex.try_lock_for(-1ms);

    // Verify
    expect(not zero);
    expect(not negative);
    expect(waits == std::vector<TickType_t>{ 0, 0 });
  };
} catch (...) {
  return 1;
}
