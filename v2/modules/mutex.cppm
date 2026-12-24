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

export module hal.freertos:mutex;

import hal;

namespace hal::freertos::inline v2 {
/**
 * @brief Lets one task at a time use something that several tasks share
 *
 * Implements every libhal lock interface: `hal::timed_lock`,
 * `hal::pollable_lock` and `hal::basic_lock`. Pass it to any driver that takes
 * a lock. It also works with `std::lock_guard` and `std::unique_lock`.
 *
 * Usage:
 *
 * ```cpp
 * // Two tasks can use drivers on this bus at the same time.
 * static hal::freertos::mutex bus_lock;
 * static hal::thread_safe_i2c i2c(bus, bus_lock);
 * static hal::sensor::tmp102 temperature(i2c);
 * ```
 *
 * A task that waits for the lock sleeps, so other tasks can run. While it
 * waits, the task that has the lock runs at the waiting task's priority if that
 * is higher (priority inheritance). This keeps tasks of a priority in between
 * from delaying them both.
 *
 * It can be created and used before the scheduler starts. Only one context runs
 * then, so locking does nothing and always succeeds. A lock taken before the
 * scheduler starts isn't held afterwards.
 *
 * It uses no heap: the FreeRTOS mutex is stored in the object.
 *
 * @pre No function is called from an interrupt. FreeRTOS mutexes don't support
 * it, so the program ends with `std::terminate()`.
 * @pre `lock()` and `try_lock_for()` aren't called while the scheduler is
 * suspended.
 * @pre A task doesn't lock a mutex that it has already locked. `lock()` would
 * wait forever.
 * @pre The task that locked the mutex is the one that unlocks it.
 */
export class mutex final : public hal::timed_lock
{
public:
  mutex() = default;
  mutex(mutex const&) = delete;
  mutex& operator=(mutex const&) = delete;
  mutex(mutex&&) = delete;
  mutex& operator=(mutex&&) = delete;
  /// No task may hold the lock or wait for it.
  ~mutex() = default;

private:
  void driver_lock() override;
  void driver_unlock() override;
  bool driver_try_lock() override;
  bool driver_try_lock_for(hal::time_duration p_duration) override;

  /// @return SemaphoreHandle_t - the FreeRTOS mutex, created on first use, or
  /// null before the scheduler starts
  SemaphoreHandle_t handle();

  StaticSemaphore_t m_storage{};
  SemaphoreHandle_t m_handle = nullptr;
};
}  // namespace hal::freertos::inline v2
