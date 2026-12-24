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

export import :mutex;
export import :stdio;
export import :ticks;

import std;
import hal;

namespace hal::freertos::inline v2 {
static_assert(configUSE_TASK_NOTIFICATIONS == 1);
static_assert(configTASK_NOTIFICATION_ARRAY_ENTRIES > 1);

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
