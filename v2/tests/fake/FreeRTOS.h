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
// NOLINTBEGIN(readability-identifier-naming, modernize-use-using,
// modernize-macro-to-enum, performance-enum-size): Match FreeRTOS's C API
// exactly.
typedef unsigned short TickType_t;
typedef unsigned int UBaseType_t;
typedef int BaseType_t;
typedef struct fake_task* TaskHandle_t;
#define configUSE_TASK_NOTIFICATIONS 1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 3
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configTICK_RATE_HZ 1000
#define configUSE_MUTEXES 1
#define configSUPPORT_STATIC_ALLOCATION 1
#define portMAX_DELAY ((TickType_t)65535)
#define pdFALSE 0
#define pdTRUE 1
#define taskSCHEDULER_NOT_STARTED 1
#define taskSCHEDULER_RUNNING 2
#define taskENTER_CRITICAL()
#define taskEXIT_CRITICAL()
typedef enum
{
  eSetBits
} eNotifyAction;
#ifdef __cplusplus
extern "C"
{
#endif
  void fake_yield(BaseType_t);
  BaseType_t xPortIsInsideInterrupt(void);
#ifdef __cplusplus
}
#endif
#define portYIELD_FROM_ISR(woken) fake_yield(woken)
// NOLINTEND(readability-identifier-naming, modernize-use-using,
// modernize-macro-to-enum, performance-enum-size)
