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

import std;
import hal;

namespace hal::inline v5::freertos {
static_assert(configUSE_TASK_NOTIFICATIONS == 1);
static_assert(configTASK_NOTIFICATION_ARRAY_ENTRIES > 1);
static_assert(configNUM_THREAD_LOCAL_STORAGE_POINTERS > 0);
static_assert(configTICK_RATE_HZ > 0);
static_assert(configTICK_RATE_HZ <= 1'000'000'000);

/**
 * @brief One task's blocking waiter, backed by a binary task notification.
 *
 * Reserves task notification index 1 and FreeRTOS TLS pointer index 0.
 * Construct before starting the task, or from that task itself. The waiter
 * and task must both outlive every notifier that can reach the waiter.
 * Use permanent storage; deleting tasks and unregistering waiters is not
 * supported by this initial provider.
 */
export class task_waiter final : public hal::blocking_waiter
{
public:
  /**
   * @brief Register a waiter for an existing FreeRTOS task.
   * @param p_task - non-null task handle; it must not already have a waiter.
   * @note Construction is a task-context operation, never an ISR operation.
   */
  explicit task_waiter(TaskHandle_t p_task) noexcept
    : m_task(p_task)
  {
    if ((xPortIsInsideInterrupt() != pdFALSE) or (p_task == nullptr) or
        (pvTaskGetThreadLocalStoragePointer(p_task, tls_index) != nullptr)) {
      std::terminate();
    }
    vTaskSetThreadLocalStoragePointer(p_task, tls_index, this);
  }

  task_waiter(task_waiter const&) = delete;
  task_waiter& operator=(task_waiter const&) = delete;
  task_waiter(task_waiter&&) = delete;
  task_waiter& operator=(task_waiter&&) = delete;

  /// Permanent lifetime is required; no task or notifier may outlive this
  /// object.
  ~task_waiter() = default;

  /**
   * @brief Return the running task's registered waiter.
   * @return blocking_waiter& - waiter stored in the task's reserved TLS slot.
   * @note Calling from an ISR, outside scheduling, or an unregistered task is
   * a contract violation.
   */
  static hal::blocking_waiter& current()
  {
    require_task_context();
    auto* const instance = static_cast<task_waiter*>(
      pvTaskGetThreadLocalStoragePointer(nullptr, tls_index));
    if (instance == nullptr) {
      std::terminate();
    }
    return *instance;
  }

private:
  static constexpr BaseType_t tls_index = 0;
  static constexpr UBaseType_t notification_index = 1;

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

  bool driver_block_for(time_duration p_timeout) override
  {
    require_owner();
    if (p_timeout <= time_duration::zero()) {
      return ulTaskNotifyTakeIndexed(notification_index, pdTRUE, 0) != 0U;
    }
    return wait_for(p_timeout, [](TickType_t p_ticks) {
      return ulTaskNotifyTakeIndexed(notification_index, pdTRUE, p_ticks) != 0U;
    });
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
    constexpr std::uint64_t nanoseconds_per_second = 1'000'000'000;
    auto const ns = static_cast<std::uint64_t>(p_duration.count());
    // Split the multiplication to avoid overflowing even for duration::max().
    auto ticks = ((ns / nanoseconds_per_second) * configTICK_RATE_HZ) +
                 ((((ns % nanoseconds_per_second) * configTICK_RATE_HZ) +
                   (nanoseconds_per_second - 1)) /
                  nanoseconds_per_second);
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

  TaskHandle_t m_task;
};

/**
 * @brief Install the FreeRTOS waiter provider before starting the scheduler.
 * @return waiter_provider - previous provider, available for startup rollback.
 */
export hal::waiter_provider install_waiter_provider() noexcept
{
  return hal::set_waiter_provider(&task_waiter::current);
}
}  // namespace hal::inline v5::freertos
