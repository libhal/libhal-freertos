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
// NOLINTBEGIN(readability-identifier-naming, modernize-use-using): Match
// FreeRTOS's C API.
typedef struct fake_semaphore
{
  bool taken;
} StaticSemaphore_t;
typedef StaticSemaphore_t* SemaphoreHandle_t;
#ifdef __cplusplus
extern "C"
{
#endif
  SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t*);
  BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t);
  BaseType_t xSemaphoreGive(SemaphoreHandle_t);
#ifdef __cplusplus
}
#endif
// NOLINTEND(readability-identifier-naming, modernize-use-using)
