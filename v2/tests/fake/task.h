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
#pragma once
#include <FreeRTOS.h>
// NOLINTBEGIN(readability-identifier-naming): Match FreeRTOS's C ABI.
#ifdef __cplusplus
extern "C"
{
#endif
  void* pvTaskGetThreadLocalStoragePointer(TaskHandle_t, BaseType_t);
  void vTaskSetThreadLocalStoragePointer(TaskHandle_t, BaseType_t, void*);
  TaskHandle_t xTaskGetCurrentTaskHandle(void);
  BaseType_t xTaskGetSchedulerState(void);
  BaseType_t xTaskNotifyIndexed(TaskHandle_t,
                                UBaseType_t,
                                unsigned int,
                                eNotifyAction);
  BaseType_t xTaskNotifyIndexedFromISR(TaskHandle_t,
                                       UBaseType_t,
                                       unsigned int,
                                       eNotifyAction,
                                       BaseType_t*);
  unsigned int ulTaskNotifyTakeIndexed(UBaseType_t, BaseType_t, TickType_t);
  void vTaskDelay(TickType_t);
  TickType_t xTaskGetTickCount(void);
#ifdef __cplusplus
}
#endif
// NOLINTEND(readability-identifier-naming)
