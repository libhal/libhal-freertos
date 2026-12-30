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

export module hal.freertos;

export import :stdio;

import std;
import hal;
import hal.util;

namespace hal::freertos::inline v2 {
static_assert(configUSE_TASK_NOTIFICATIONS == 1);
static_assert(configTASK_NOTIFICATION_ARRAY_ENTRIES > 1);
static_assert(configTICK_RATE_HZ > 0);
static_assert(configTICK_RATE_HZ <= 1'000'000'000);

/**
 * @brief One task's blocking waiter, backed by a binary task notification.
 *
 * Constructed automatically in C++ thread-local storage on first use by each
 * task. Reserves task notification index 1. The runtime must initialize and
 * switch C++ TLS for every task before the provider is used. Tasks using this
 * provider must remain alive while any notifier could reach their waiter.
 */
class task_waiter final : public hal::blocking_waiter
{
public:
  task_waiter(task_waiter const&) = delete;
  task_waiter& operator=(task_waiter const&) = delete;
  task_waiter(task_waiter&&) = delete;
  task_waiter& operator=(task_waiter&&) = delete;

  /// All notification sources must be detached before the owning task exits.
  ~task_waiter() = default;

  /**
   * @brief Return the running task's automatically constructed waiter.
   * @return blocking_waiter& - the calling task's thread-local waiter
   * @note Calling from an ISR or outside scheduling is a contract violation.
   */
  static hal::blocking_waiter& current()
  {
    require_task_context();
    thread_local task_waiter instance{ xTaskGetCurrentTaskHandle() };
    return instance;
  }

private:
  static constexpr UBaseType_t notification_index = 1;

  explicit task_waiter(TaskHandle_t p_task) noexcept
    : m_task(p_task)
  {
    if (p_task == nullptr) {
      std::terminate();
    }
  }

  static void require_task_context()
  {
    if ((xPortIsInsideInterrupt() != pdFALSE) or
        (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING)) {
      std::terminate();
    }
  }

  void require_owner() const
  {
    require_task_context();
    if (xTaskGetCurrentTaskHandle() != m_task) {
      std::terminate();
    }
  }

  void driver_notify() noexcept override
  {
    // A bit latches without the overflow possible with counting notifications.
    if (xPortIsInsideInterrupt() != pdFALSE) {
      BaseType_t woken = pdFALSE;
      xTaskNotifyIndexedFromISR(
        m_task, notification_index, 1U, eSetBits, &woken);
      portYIELD_FROM_ISR(woken);
    } else {
      xTaskNotifyIndexed(m_task, notification_index, 1U, eSetBits);
    }
  }

  void driver_block() override
  {
    require_owner();
    while (ulTaskNotifyTakeIndexed(notification_index, pdTRUE, portMAX_DELAY) ==
           0U) {
      // Task suspension/aborted delays do not constitute a notification.
    }
  }

  /**
   * @brief The tick count since the scheduler started, in 64 bits.
   *
   * `xTaskGetTickCount()` alone rolls over, after 65 seconds at 1 kHz if ticks
   * are 16 bits wide.
   */
  static u64 uptime_ticks()
  {
    constexpr u32 tick_bits = std::numeric_limits<TickType_t>::digits;
    static_assert(tick_bits <= 32);
    TimeOut_t time{};
    vTaskSetTimeOutState(&time);
    auto const rollovers =
      static_cast<std::make_unsigned_t<BaseType_t>>(time.xOverflowCount);
    return (static_cast<u64>(rollovers) << tick_bits) + time.xTimeOnEntering;
  }

  time_point driver_now() override
  {
    require_owner();
    constexpr u64 nanoseconds_per_second = time_duration::period::den;
    if constexpr ((nanoseconds_per_second % configTICK_RATE_HZ) == 0) {
      // A tick is a whole number of nanoseconds, as it is at 1 kHz, so this
      // doesn't have to divide.
      constexpr u64 tick = nanoseconds_per_second / configTICK_RATE_HZ;
      return time_point(
        time_duration(static_cast<time_duration::rep>(uptime_ticks() * tick)));
    } else {
      return time_point(hal::duration_from_cycles(
        configTICK_RATE_HZ * hal::hertz::unit, uptime_ticks()));
    }
  }

  bool driver_block_until(time_point p_deadline) override
  {
    require_owner();
    // Check before the time is worked out, which takes a while. A notification
    // that arrives after the deadline stays latched. Otherwise frequent ones
    // could keep a loop that calls this going forever.
    if (ulTaskNotifyTakeIndexed(notification_index, pdTRUE, 0) != 0U) {
      return true;
    }
    if (p_deadline <= time_point{}) {
      return false;
    }

    // portMAX_DELAY can mean "wait forever", so wait again for longer times
    constexpr u64 longest_wait = portMAX_DELAY - 1U;
    // The conversion rounds up and saturates very large durations.
    auto const end = hal::cycles_per(configTICK_RATE_HZ * hal::hertz::unit,
                                     p_deadline.time_since_epoch());
    // The deadline may have been made part-way through a tick, so it has only
    // passed once the tick count is beyond its tick.
    for (auto now = uptime_ticks(); now <= end; now = uptime_ticks()) {
      auto const ticks_left = std::min(end - now, longest_wait - 1U) + 1U;
      if (ulTaskNotifyTakeIndexed(notification_index,
                                  pdTRUE,
                                  static_cast<TickType_t>(ticks_left)) != 0U) {
        return true;
      }
    }
    return false;
  }

  void driver_sleep_for(time_duration p_duration) override
  {
    require_owner();
    if (p_duration > time_duration::zero()) {
      wait_for(p_duration, [](TickType_t p_ticks) {
        vTaskDelay(p_ticks);
        return false;
      });
    }
  }

  void driver_clear() noexcept override
  {
    require_owner();
    ulTaskNotifyTakeIndexed(notification_index, pdTRUE, 0);
  }

  template<class Wait>
  static bool wait_for(time_duration p_duration, Wait p_wait)
  {
    // The shared conversion rounds up and saturates very large durations.
    auto ticks =
      hal::cycles_per(configTICK_RATE_HZ * hal::hertz::unit, p_duration);
    constexpr auto capacity = static_cast<TickType_t>(portMAX_DELAY - 2U);
    static_assert(capacity > 0);
    while (ticks != 0U) {
      auto const chunk =
        static_cast<TickType_t>(std::min<std::uint64_t>(ticks, capacity));
      // One extra tick accounts for entering part-way through the current tick.
      // Stay below portMAX_DELAY, which can mean "wait forever".
      auto const budget = static_cast<TickType_t>(chunk + 1U);
      auto const start = xTaskGetTickCount();
      TickType_t elapsed = 0;
      do {
        if (p_wait(static_cast<TickType_t>(budget - elapsed))) {
          return true;
        }
        // Modular subtraction handles rollover. Early/aborted waits retry.
        elapsed = static_cast<TickType_t>(xTaskGetTickCount() - start);
      } while (elapsed < budget);
      ticks -= chunk;
    }
    return false;
  }

  TaskHandle_t const m_task;
};

/**
 * @brief Install the FreeRTOS waiter provider before starting the scheduler.
 * @note Each task's waiter is constructed on its first call to
 * hal::current_waiter(). The runtime must provide working per-task C++ TLS.
 * @return waiter_provider - previous provider, available for startup rollback.
 */
export hal::waiter_provider install_waiter_provider() noexcept
{
  return hal::set_waiter_provider(&task_waiter::current);
}
}  // namespace hal::freertos::inline v2
