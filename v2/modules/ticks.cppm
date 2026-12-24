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

// Not part of the public API: this partition exports nothing.
export module hal.freertos:ticks;

import std;
import hal;
import hal.util;

namespace hal::freertos::inline v2 {
static_assert(configTICK_RATE_HZ > 0);
static_assert(configTICK_RATE_HZ <= 1'000'000'000);

/**
 * @brief Repeat a FreeRTOS wait until it succeeds or a duration has passed
 *
 * @param p_duration - how long to wait. The wait is never shorter than this.
 * @param p_wait - called with the number of ticks to wait. It returns true to
 * end the wait early.
 * @return true - `p_wait` returned true
 * @return false - `p_duration` passed first
 */
template<class Wait>
bool wait_for(time_duration p_duration, Wait p_wait)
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
}  // namespace hal::freertos::inline v2
