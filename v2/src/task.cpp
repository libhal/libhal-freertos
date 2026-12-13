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

module hal.freertos;

import std;
import hal;

namespace hal::inline v5::freertos::detail {
namespace {
// All registrations have the same alignment. The FreeRTOS heap serializes
// allocation across tasks, including destructors that construct another TLS
// object while another task is running.
class tls_memory_resource final : public std::pmr::memory_resource
{
  void* do_allocate(std::size_t p_bytes, std::size_t p_alignment) override
  {
    if (p_alignment > portBYTE_ALIGNMENT) {
      std::terminate();
    }
    auto* memory = pvPortMalloc(p_bytes);
    if (memory == nullptr) {
      std::terminate();
    }
    return memory;
  }

  void do_deallocate(void* p_memory, std::size_t, std::size_t) override
  {
    vPortFree(p_memory);
  }

  bool do_is_equal(
    std::pmr::memory_resource const& p_other) const noexcept override
  {
    return this == &p_other;
  }
};

tls_memory_resource memory;

struct tls_destructor
{
  void (*destroy)(void*);
  void* object;
  tls_destructor* next;
};

thread_local tls_destructor* destructors = nullptr;
thread_local bool exiting = false;
}  // namespace

void register_destructor(void (*p_destroy)(void*), void* p_object) noexcept
{
  if (xPortIsInsideInterrupt() != pdFALSE) {
    std::terminate();
  }
  destructors = hal::allocator(&memory).new_object<tls_destructor>(
    p_destroy, p_object, destructors);
}

[[noreturn]] void delete_current_task() noexcept
{
  if ((xPortIsInsideInterrupt() != pdFALSE) or
      (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) or exiting or
      (std::uncaught_exceptions() != 0)) {
    std::terminate();
  }
  exiting = true;
  while (destructors != nullptr) {
    auto* const head = destructors;
    auto const entry = *head;
    destructors = entry.next;
    hal::allocator(&memory).delete_object(head);
    // Pop first: a destructor may initialize more TLS or block and resume.
    entry.destroy(entry.object);
  }
  vTaskDelete(nullptr);
  std::terminate();
}
}  // namespace hal::inline v5::freertos::detail

// The baremetal LLVM runtime has no pthread-backed TLS destructor registry.
// Static linking keeps the DSO resident for the executable's entire lifetime.
// NOLINTNEXTLINE(readability-identifier-naming): Compiler-required C ABI.
extern "C" int __cxa_thread_atexit(void (*p_destroy)(void*),
                                   void* p_object,
                                   void*) noexcept
{
  hal::freertos::detail::register_destructor(p_destroy, p_object);
  return 0;
}
