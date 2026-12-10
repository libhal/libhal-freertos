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
#include <cstdint>
#include <task.h>

extern "C"
{
  extern char __stack[];
  void _start();
  void SVC_Handler();
  void PendSV_Handler();
  void SysTick_Handler();
  void arm_hardfault_isr();
  using vector = void (*)();
  // Override the CRT's weak vector table, retaining its reset/fault handlers.
  [[gnu::used, gnu::section(".data.init.enter")]]
  extern vector const __interrupt_vector[] = {
    reinterpret_cast<vector>(__stack),
    _start,
    arm_hardfault_isr,
    arm_hardfault_isr,
    arm_hardfault_isr,
    arm_hardfault_isr,
    arm_hardfault_isr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    SVC_Handler,
    nullptr,
    nullptr,
    PendSV_Handler,
    SysTick_Handler,
  };

#if configUSE_TICKLESS_IDLE != 0
  void vPortSuppressTicksAndSleep(TickType_t p_expected_idle_time)
  {
    (void)p_expected_idle_time;
  }
#endif

  void vPortSetupTimerInterrupt()
  {
    auto* const systick = reinterpret_cast<std::uint32_t volatile*>(0xE000E010);
    systick[1] = 25000 - 1;
    systick[2] = 0;
    systick[0] = 7;
  }
}

extern "C"
{
  void vApplicationGetIdleTaskMemory(StaticTask_t** task,
                                     StackType_t** stack,
                                     uint32_t* size)
  {
    static StaticTask_t storage;
    static StackType_t buffer[configMINIMAL_STACK_SIZE + 512];
    *task = &storage;
    *stack = buffer;
    *size = sizeof(buffer) / sizeof(buffer[0]);
  }

#if configUSE_TIMERS
  void vApplicationGetTimerTaskMemory(StaticTask_t** task,
                                      StackType_t** stack,
                                      uint32_t* size)
  {
    static StaticTask_t storage;
    static StackType_t buffer[configTIMER_TASK_STACK_DEPTH];
    *task = &storage;
    *stack = buffer;
    *size = configTIMER_TASK_STACK_DEPTH;
  }
#endif

  unsigned int _freertos_get_high_resolution_timer_count(void)
  {
    return 0;
  }

  void _freertos_configure_high_resolution_timer(void)
  {
  }
}
