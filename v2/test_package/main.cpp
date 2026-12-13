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

namespace {
StaticTask_t control;
StackType_t stack[512];
struct cleanup_probe
{
  ~cleanup_probe()
  {
    hal::current_waiter().clear();
  }
};
void entry(void*)
{
  thread_local cleanup_probe cleanup;
  (void)&cleanup;
  hal::sleep_for(std::chrono::milliseconds(1));
}
}  // namespace

int main()
{
  hal::freertos::install_waiter_provider();
  xTaskCreateStatic(hal::freertos::task_entry<entry>,
                    "waiter",
                    512,
                    nullptr,
                    1,
                    stack,
                    &control);
  vTaskStartScheduler();
}

extern "C"
{
  // Link-test stub, not a runnable hardware platform.
  void vPortSetupTimerInterrupt(void)
  {
  }
#if configUSE_TICKLESS_IDLE != 0
  // Link-test stub; the hardware application supplies its own sleep hook.
  void vPortSuppressTicksAndSleep(TickType_t)
  {
  }
#endif
  unsigned int _freertos_get_high_resolution_timer_count(void)
  {
    return 0;
  }
  void _freertos_configure_high_resolution_timer(void)
  {
  }
  void vApplicationGetIdleTaskMemory(StaticTask_t** p_control,
                                     StackType_t** p_stack,
                                     uint32_t* p_size)
  {
    static StaticTask_t idle;
    static StackType_t buffer[configMINIMAL_STACK_SIZE];
    *p_control = &idle;
    *p_stack = buffer;
    *p_size = configMINIMAL_STACK_SIZE;
  }
}
