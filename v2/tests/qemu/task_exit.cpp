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

// Generated and written by GPT Sol (OpenAI), 2026-12-10.
// Maintainer authorship or thorough review of this test is not implied.

#include <FreeRTOS.h>
#include <cerrno>
#include <task.h>

import std;
import hal;
import hal.freertos;

namespace {
using namespace std::chrono_literals;
constexpr unsigned workers = 2;
constexpr unsigned destructors_per_task = 9;
constexpr unsigned stack_depth = 2048;
StaticTask_t worker_control[workers];
StackType_t worker_stacks[workers][stack_depth];
StaticTask_t supervisor_control;
StackType_t supervisor_stack[stack_depth];
std::atomic<unsigned> completed{ 0 };
std::atomic<unsigned> idle_passes{ 0 };
unsigned events[workers][destructors_per_task]{};
unsigned counts[workers]{};
thread_local unsigned worker_id = workers;
thread_local bool body_destroyed = false;
thread_local bool disarmed = false;
thread_local hal::blocking_waiter* captured_waiter = nullptr;

void check(bool p_condition,
           std::source_location p_location = std::source_location::current())
{
  if (not p_condition) {
    std::printf("task exit: FAIL at line %u\n", p_location.line());
    std::_Exit(1);
  }
}

void record(unsigned p_event, TaskHandle_t p_owner)
{
  check(worker_id < workers);
  check(xTaskGetCurrentTaskHandle() == p_owner);
  check(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
  check(body_destroyed and disarmed);
  check(&hal::current_waiter() == captured_waiter);
  check(errno == static_cast<int>(worker_id + 40));
  check(counts[worker_id] < destructors_per_task);
  events[worker_id][counts[worker_id]++] = p_event;
  // Destructors may block: another task must retain its own registry and TLS.
  hal::sleep_for(1ms);
  check(xTaskGetCurrentTaskHandle() == p_owner);
  check(errno == static_cast<int>(worker_id + 40));
}

void initialize_late()
{
  struct late_probe
  {
    TaskHandle_t owner = xTaskGetCurrentTaskHandle();
    ~late_probe()
    {
      record(99, owner);
    }
  };
  thread_local late_probe instance;
  (void)&instance;
}

template<unsigned Index>
void initialize_probe()
{
  struct probe
  {
    TaskHandle_t owner = xTaskGetCurrentTaskHandle();
    ~probe()
    {
      record(Index, owner);
      if constexpr (Index == 7) {
        initialize_late();
      }
      if constexpr (Index == 0) {
        completed.fetch_add(1, std::memory_order_release);
      }
    }
  };
  thread_local probe instance;
  (void)&instance;
}

void worker(void* p_argument)
{
  check(worker_id == workers);
  check(not body_destroyed and not disarmed and captured_waiter == nullptr);
  worker_id =
    static_cast<unsigned>(reinterpret_cast<std::uintptr_t>(p_argument));
  errno = static_cast<int>(worker_id + 40);
  captured_waiter = &hal::current_waiter();
  []<std::size_t... Index>(std::index_sequence<Index...>) {
    (initialize_probe<Index>(), ...);
  }(std::make_index_sequence<8>{});

  struct body_guard
  {
    ~body_guard()
    {
      body_destroyed = true;
    }
  } guard;
  hal::notifier completion;
  hal::notifier::scope operation(completion,
                                 []() noexcept { disarmed = true; });
  completion.notify();
  check(operation.block_for(1s));
  // Return unwinds the notifier scope and automatic objects before C++ TLS.
}

void empty_worker(void*)
{
  // Exercises an empty registry on a TLS block used by an earlier task.
  completed.fetch_add(1, std::memory_order_release);
}

void wait_for_cleanup()
{
  auto const started = xTaskGetTickCount();
  while (completed.load(std::memory_order_acquire) != workers) {
    check(static_cast<TickType_t>(xTaskGetTickCount() - started) <
          configTICK_RATE_HZ);
    vTaskDelay(1);
  }
  // The idle hook follows FreeRTOS's deferred TCB/stack reclamation. Workers
  // have higher priority than idle and finish self-deletion before it can run.
  auto const before = idle_passes.load();
  while (idle_passes.load() == before) {
    check(static_cast<TickType_t>(xTaskGetTickCount() - started) <
          configTICK_RATE_HZ);
    vTaskDelay(1);
  }
}

void supervise(void*)
{
  // heap_4 initializes its free-space counter on the first allocation.
  auto* const initial_allocation = pvPortMalloc(1);
  check(initial_allocation != nullptr);
  vPortFree(initial_allocation);
  auto const free_heap = xPortGetFreeHeapSize();
  constexpr unsigned expected[] = { 7, 99, 6, 5, 4, 3, 2, 1, 0 };
  for (unsigned round = 0; round < 4; ++round) {
    completed.store(0);
    for (unsigned id = 0; id < workers; ++id) {
      counts[id] = 0;
      check(xTaskCreateStatic(hal::freertos::task_entry<worker>,
                              "worker",
                              stack_depth,
                              reinterpret_cast<void*>(id),
                              1,
                              worker_stacks[id],
                              &worker_control[id]) != nullptr);
    }
    wait_for_cleanup();
    for (unsigned id = 0; id < workers; ++id) {
      check(counts[id] == destructors_per_task);
      check(std::ranges::equal(events[id], expected));
    }
    check(xPortGetFreeHeapSize() == free_heap);

    completed.store(0);
    for (unsigned id = 0; id < workers; ++id) {
      check(xTaskCreateStatic(hal::freertos::task_entry<empty_worker>,
                              "empty",
                              stack_depth,
                              nullptr,
                              1,
                              worker_stacks[id],
                              &worker_control[id]) != nullptr);
    }
    wait_for_cleanup();
    check(xPortGetFreeHeapSize() == free_heap);
  }
  // A failed registration must terminate: Clang does not check the ABI's
  // integer return value, so returning an error would silently lose cleanup.
  std::set_terminate([] {
    std::puts(
      "task exit: PASS (RAII, TLS order/context, reentrant registration, "
      "blocking destructors, heap recovery, static storage reuse, "
      "registration exhaustion)");
    std::_Exit(0);
  });
  while (pvPortMalloc(1) != nullptr) {
    // Exhaust the test heap to exercise the registration-failure contract.
  }
  initialize_probe<8>();
  check(false);
}
}  // namespace

extern "C" void vApplicationIdleHook()
{
  idle_passes.fetch_add(1, std::memory_order_relaxed);
}

int main()
{
  static_assert(configUSE_IDLE_HOOK == 1);
  hal::freertos::install_waiter_provider();
  check(xTaskCreateStatic(supervise,
                          "supervisor",
                          stack_depth,
                          nullptr,
                          2,
                          supervisor_stack,
                          &supervisor_control) != nullptr);
  vTaskStartScheduler();
  check(false);
}
