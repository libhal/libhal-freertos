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
import hal.arm_mcu.cortex_m;
import hal.arm_mcu.stm32f1;
import hal.freertos;

extern "C" void SVC_Handler();
extern "C" void PendSV_Handler();
extern "C" void SysTick_Handler();

namespace {
hal::cortex_m::systick_timer& scheduler_timer()
{
  static hal::cortex_m::systick_timer timer(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  return timer;
}
}  // namespace

namespace resources {
hal::static_ref<hal::output_pin> status_led()
{
  static hal::stm32f1::output_pin led({ .port = 'C', .pin = 13 });
  return led;
}

hal::static_ref<hal::steady_clock> clock()
{
  static hal::cortex_m::dwt_counter counter(
    hal::stm32f1::frequency(hal::stm32f1::peripheral::cpu));
  return counter;
}

hal::static_ref<hal::serial> console()
{
  static std::array<hal::byte, 128> receive_buffer{};
  static hal::stm32f1::usart usart1(hal::stm32f1::peripheral::usart1,
                                    receive_buffer);
  return usart1;
}

hal::static_ref<hal::timed_interrupt> timer()
{
  static hal::stm32f1::timer timer(hal::stm32f1::peripheral::timer2);
  return timer;
}

hal::static_ref<hal::i2c> i2c()
{
  using namespace std::chrono_literals;
  static hal::freertos::mutex bus_lock;
  // The bus is created inside the thread_safe_i2c, so no task can use it
  // without taking the lock.
  static hal::thread_safe_i2c i2c1(
    [] {
      // Another task can run in the middle of a transaction, usually for one
      // 1 ms tick. The slack has to be longer than that.
      return hal::stm32f1::polled_i2c(
        hal::stm32f1::peripheral::i2c1, clock(), { .slack = 10ms });
    },
    bus_lock);
  return i2c1;
}
}  // namespace resources

void initialize_platform()
{
  hal::cortex_m::initialize_interrupts<hal::stm32f1::irq::max>();
  // These drivers can notify a waiting task from an ISR. Their priority must
  // permit FreeRTOS FromISR calls (numerically >= its syscall threshold).
  for (auto const irq : { hal::stm32f1::irq::tim2,
                          hal::stm32f1::irq::usart1,
                          hal::stm32f1::irq::dma1_channel4,
                          hal::stm32f1::irq::dma1_channel5 }) {
    hal::cortex_m::interrupt_priority(
      irq, { .priority = configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY });
  }
  hal::cortex_m::enable_interrupt(hal::cortex_m::irq::software_call,
                                  SVC_Handler);
  hal::cortex_m::enable_interrupt(hal::cortex_m::irq::pend_sv, PendSV_Handler);

  // Use the board's running clock. No CPU frequency is baked into the kernel.
  // Construct all shared drivers before scheduling can preempt initialization.
  std::ignore = scheduler_timer();
  std::ignore = resources::clock();
  std::ignore = resources::status_led();
  // std::printf() and the rest of stdio use the console, from any task.
  hal::freertos::connect_stdio(resources::console());
  std::ignore = resources::timer();
}

extern "C" void vPortSetupTimerInterrupt()
{
  try {
    using tick_period =
      std::chrono::duration<std::uint64_t, std::ratio<1, configTICK_RATE_HZ>>;
    scheduler_timer().schedule(
      std::chrono::ceil<hal::time_duration>(tick_period{ 1 }),
      hal::timer_mode::periodic);
    // Route directly to the port: it owns tick accounting and PendSV requests.
    // The port sets SysTick and PendSV to its lowest interrupt priority.
    hal::cortex_m::enable_interrupt(hal::cortex_m::irq::systick,
                                    SysTick_Handler);
  } catch (...) {
    std::terminate();
  }
}

extern "C" unsigned int _freertos_get_high_resolution_timer_count()
{
  return static_cast<unsigned int>(resources::clock()->uptime());
}

extern "C" void _freertos_configure_high_resolution_timer()
{}
