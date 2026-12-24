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
#include <semphr.h>
#include <task.h>

module hal.freertos;

import std;

import hal;

namespace hal::freertos::inline v2 {
static_assert(configUSE_MUTEXES == 1);
static_assert(configSUPPORT_STATIC_ALLOCATION == 1);

SemaphoreHandle_t mutex::handle()
{
  if (xPortIsInsideInterrupt() != pdFALSE) {
    std::terminate();
  }
  // Before the scheduler starts, a FreeRTOS call with a critical section, such
  // as creating or taking a mutex, leaves interrupts masked until it does.
  if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
    return nullptr;
  }

  // Two tasks can get here at the same time on first use.
  taskENTER_CRITICAL();
  if (m_handle == nullptr) {
    m_handle = xSemaphoreCreateMutexStatic(&m_storage);
  }
  taskEXIT_CRITICAL();
  return m_handle;
}

void mutex::driver_lock()
{
  auto* const semaphore = handle();
  if (semaphore == nullptr) {
    return;
  }
  while (xSemaphoreTake(semaphore, portMAX_DELAY) != pdTRUE) {
    // Another task ended the wait early with xTaskAbortDelay().
  }
}

void mutex::driver_unlock()
{
  auto* const semaphore = handle();
  if (semaphore != nullptr) {
    xSemaphoreGive(semaphore);
  }
}

bool mutex::driver_try_lock()
{
  auto* const semaphore = handle();
  return semaphore == nullptr or xSemaphoreTake(semaphore, 0) == pdTRUE;
}

bool mutex::driver_try_lock_for(hal::time_duration p_duration)
{
  if (driver_try_lock()) {
    return true;
  }
  return wait_for(p_duration, [this](TickType_t p_ticks) {
    return xSemaphoreTake(m_handle, p_ticks) == pdTRUE;
  });
}
}  // namespace hal::freertos::inline v2
