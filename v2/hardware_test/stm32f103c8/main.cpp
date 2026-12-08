// Generated and written by GPT Sol (OpenAI).
// AI authorship notice added: 2026-12-06.
// The repository maintainer did not write this material and has not
// thoroughly reviewed its analysis.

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

#include <errno.h>

#include <FreeRTOS.h>
#include <task.h>

import std;
import hal;
import hal.freertos;

extern "C" int* c_tls_initialized();
extern "C" int* c_tls_zero();

namespace {
using namespace std::chrono_literals;
// STM32 RM0008: RCC, GPIO and USART register maps; Armv7-M core registers.
struct rcc_registers
{
  std::uint32_t volatile CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR;
};
struct gpio_registers
{
  std::uint32_t volatile CRL, CRH, IDR, ODR, BSRR, BRR;
};
struct uart_registers
{
  std::uint32_t volatile SR, DR, BRR, CR1;
};
struct systick_registers
{
  std::uint32_t volatile CTRL, LOAD, VAL, CALIB;
};
struct scb_registers
{
  std::uint32_t volatile ICSR, VTOR;
};
struct debug_registers
{
  std::uint32_t volatile DHCSR, DCRSR, DCRDR, DEMCR;
};
struct dwt_registers
{
  std::uint32_t volatile CTRL, CYCCNT;
};
struct nvic_registers
{
  std::uint32_t volatile ISER[8];
  std::uint32_t reserved0[24];
  std::uint32_t volatile ICER[8];
  std::uint32_t reserved1[24];
  std::uint32_t volatile ISPR[8];
  std::uint32_t reserved2[24];
  std::uint32_t volatile ICPR[8];
  std::uint32_t reserved3[24];
  std::uint32_t volatile IABR[8];
  std::uint32_t reserved4[56];
  std::uint8_t volatile IPR[240];
};
static_assert(std::is_standard_layout_v<rcc_registers>);
static_assert(offsetof(rcc_registers, APB2ENR) == 0x18);
static_assert(offsetof(gpio_registers, CRH) == 0x4);
static_assert(offsetof(gpio_registers, BSRR) == 0x10);
static_assert(offsetof(gpio_registers, BRR) == 0x14);
static_assert(offsetof(uart_registers, BRR) == 0x8);
static_assert(offsetof(uart_registers, CR1) == 0xC);
static_assert(offsetof(systick_registers, VAL) == 0x8);
static_assert(offsetof(scb_registers, VTOR) == 0x4);
static_assert(offsetof(debug_registers, DEMCR) == 0xC);
static_assert(offsetof(dwt_registers, CYCCNT) == 0x4);
static_assert(offsetof(nvic_registers, ICER) == 0x80);
static_assert(offsetof(nvic_registers, ISPR) == 0x100);
static_assert(offsetof(nvic_registers, ICPR) == 0x180);
static_assert(offsetof(nvic_registers, IPR) == 0x300);

constexpr std::uintptr_t rcc_base = 0x4002'1000;
auto* const rcc = reinterpret_cast<rcc_registers*>(rcc_base);
constexpr std::uintptr_t gpioa_base = 0x4001'0800;
auto* const gpioa = reinterpret_cast<gpio_registers*>(gpioa_base);
// HALbord routes PA5/PA7 to D10/D11 in the low bank, and PA8/PA1 to
// D0/D1 in the high bank. Duplicate the markers to identify the selected bank.
constexpr std::uint32_t isr_marker = 0x0120;   // PA5 and PA8
constexpr std::uint32_t task_marker = 0x0082;  // PA1 and PA7
constexpr std::uintptr_t uart_base = 0x4001'3800;
auto* const uart = reinterpret_cast<uart_registers*>(uart_base);
constexpr std::uintptr_t scb_base = 0xE000'ED04;
auto* const scb = reinterpret_cast<scb_registers*>(scb_base);
constexpr std::uintptr_t systick_base = 0xE000'E010;
auto* const systick = reinterpret_cast<systick_registers*>(systick_base);
constexpr std::uintptr_t nvic_base = 0xE000'E100;
auto* const nvic = reinterpret_cast<nvic_registers*>(nvic_base);
constexpr std::uintptr_t debug_base = 0xE000'EDF0;
auto* const debug = reinterpret_cast<debug_registers*>(debug_base);
constexpr std::uintptr_t dwt_base = 0xE000'1000;
auto* const dwt = reinterpret_cast<dwt_registers*>(dwt_base);

constexpr std::uint32_t cpu_hz = 8'000'000;
constexpr unsigned stack_words = 1024;
StackType_t task_stacks[2][stack_words];
StaticTask_t task_controls[2];
StackType_t child_stack[512];
StaticTask_t child_control;
TaskHandle_t worker_handle;
hal::blocking_waiter* worker_waiter;
hal::notifier completion;
unsigned volatile checks = 0;
unsigned volatile isr_count = 0;
unsigned volatile isr_yields = 0;
unsigned volatile busy_iterations = 0;
unsigned volatile child_finished = 0;
std::uint32_t volatile stage = 0;
thread_local int initialized_cpp = 23;
alignas(64) thread_local unsigned char zero_cpp[64];

void send(char const* p_text)
{
  while (*p_text != '\0') {
    while ((uart->SR & 0x80U) == 0U) {
    }
    uart->DR = static_cast<unsigned char>(*p_text++);
  }
  while ((uart->SR & 0x40U) == 0U) {
  }
}

void hex(std::uint32_t p_value)
{
  char text[11] = "0x00000000";
  constexpr char digits[] = "0123456789ABCDEF";
  for (unsigned index = 0; index < 8; ++index) {
    text[9 - index] = digits[p_value & 0xFU];
    p_value >>= 4U;
  }
  send(text);
}

[[noreturn]] void fail(unsigned p_line)
{
  send("FAIL line=");
  hex(p_line);
  send(" stage=");
  hex(stage);
  send("\r\n");
  __asm volatile("cpsid i" ::: "memory");
  for (;;) {
    __asm volatile("wfi");
  }
}

void check(bool p_condition, unsigned p_line = __builtin_LINE())
{
  if (not p_condition) {
    fail(p_line);
  }
  checks = checks + 1U;
}

void configure_board()
{
  rcc->CR = rcc->CR | 0x1U;
  for (unsigned count = 0; count < 1000000; ++count) {
    if ((rcc->CR & 0x2U) != 0U) {
      break;
    }
  }
  rcc->CFGR = rcc->CFGR & ~0x3U;
  for (unsigned count = 0; count < 1000000; ++count) {
    if ((rcc->CFGR & 0xCU) == 0U) {
      break;
    }
  }
  rcc->CFGR = rcc->CFGR & ~0x3FF0U;
  rcc->APB2ENR = rcc->APB2ENR | 0x4004U;
  gpioa->BRR = isr_marker | task_marker;
  // Marker outputs: PA1, PA5, PA7 and PA8, push-pull at 2 MHz.
  gpioa->CRL = (gpioa->CRL & ~0xF0F0'00F0U) | 0x2020'0020U;
  gpioa->CRH = (gpioa->CRH & ~0xFU) | 0x2U;
  // USART1 PA9 alternate-function output, PA10 floating input.
  gpioa->CRH = (gpioa->CRH & ~0xFF0U) | 0x4B0U;
  uart->BRR = (cpu_hz + 57600U) / 115200U;
  uart->CR1 = 0x200CU;
  scb->VTOR = 0x08000000;
  debug->DEMCR = debug->DEMCR | 0x01000000U;
  dwt->CYCCNT = 0;
  dwt->CTRL = dwt->CTRL | 0x1U;
}

struct captured_state
{
  TaskHandle_t owner = xTaskGetCurrentTaskHandle();
};
captured_state& state()
{
  thread_local captured_state instance;
  return instance;
}

void initial_tls()
{
  check(initialized_cpp == 23);
  check(*c_tls_initialized() == 17);
  check(*c_tls_zero() == 0);
  check(errno == 0);
  check((reinterpret_cast<std::uintptr_t>(zero_cpp) % 64U) == 0U);
  for (auto value : zero_cpp) {
    check(value == 0);
  }
  check(state().owner == xTaskGetCurrentTaskHandle());
}

void set_tls(int p_id)
{
  initialized_cpp = p_id;
  *c_tls_initialized() = p_id + 10;
  *c_tls_zero() = p_id + 20;
  zero_cpp[0] = static_cast<unsigned char>(p_id);
  errno = p_id + 30;
}

void verify_tls(int p_id)
{
  check(initialized_cpp == p_id);
  check(*c_tls_initialized() == (p_id + 10));
  check(*c_tls_zero() == (p_id + 20));
  check(zero_cpp[0] == p_id);
  check(errno == (p_id + 30));
  check(state().owner == xTaskGetCurrentTaskHandle());
}

void child(void*)
{
  initial_tls();
  set_tls(3);
  verify_tls(3);
  child_finished = 1;
  vTaskDelete(nullptr);
}

void worker(void*)
{
  initial_tls();
  set_tls(2);
  worker_waiter = &hal::current_waiter();
  for (;;) {
    std::uint32_t command = 0;
    xTaskNotifyWaitIndexed(0, 0, 0xFFFFFFFFU, &command, portMAX_DELAY);
    verify_tls(2);
    check(worker_waiter == &hal::current_waiter());
    if (command == 3) {
      auto const start = xTaskGetTickCount();
      while ((xTaskGetTickCount() - start) < 8U) {
        verify_tls(2);
        busy_iterations = busy_iterations + 1U;
      }
    } else {
      vTaskDelay(2);
      if (command == 1) {
        completion.notify();
      }
      if (command == 2) {
        nvic->ISPR[0] = 1U;
      }
    }
  }
}

void command_worker(unsigned p_command)
{
  check(xTaskNotifyIndexed(
          worker_handle, 0, p_command, eSetValueWithOverwrite) == pdPASS);
}

void tester(void*)
{
  initial_tls();
  set_tls(1);
  auto& waiter = hal::current_waiter();
  auto* const saved_waiter = &waiter;
  vTaskDelay(2);
  stage = 1;
  check(worker_waiter != nullptr);
  check(worker_waiter != saved_waiter);
  check(&hal::current_waiter() == saved_waiter);
  send("PASS TLS initialization/alignment and per-task waiter identity\r\n");

  // A long task-marker gate identifies this calibration phase in the capture.
  // Each edge is generated after one vTaskDelay(1), using the real tick path.
  send("CAPTURE 32 tick-boundary marker edges\r\n");
  gpioa->BSRR = task_marker;
  vTaskDelay(1);
  for (unsigned index = 0; index < 32; ++index) {
    if ((index % 2U) == 0U) {
      gpioa->BSRR = isr_marker;
    } else {
      gpioa->BRR = isr_marker;
    }
    vTaskDelay(1);
  }
  gpioa->BRR = isr_marker | task_marker;

  stage = 2;
  xTaskNotifyIndexed(
    xTaskGetCurrentTaskHandle(), 0, 42, eSetValueWithOverwrite);
  xTaskNotifyIndexed(
    xTaskGetCurrentTaskHandle(), 2, 84, eSetValueWithOverwrite);
  waiter.notify();
  waiter.notify();
  check(waiter.block_for(0ns));
  check(not waiter.block_for(0ns));
  check(ulTaskNotifyTakeIndexed(0, pdTRUE, 0) == 42);
  check(ulTaskNotifyTakeIndexed(2, pdTRUE, 0) == 84);
  waiter.notify();
  waiter.clear();
  check(not waiter.block_for(0ns));
  send("PASS notification latch/coalescing/clear and slot isolation\r\n");

  stage = 3;
  for (auto duration :
       std::array<std::chrono::nanoseconds, 3>{ 1ns, 1500us, 2ms }) {
    auto const start = xTaskGetTickCount();
    auto const cycle_start = dwt->CYCCNT;
    check(not waiter.block_for(duration));
    auto const cycles = dwt->CYCCNT - cycle_start;
    check((xTaskGetTickCount() - start) >= 2U);
    auto const minimum = static_cast<std::uint32_t>(
      (static_cast<std::uint64_t>(duration.count()) * cpu_hz) / 1'000'000'000U);
    check(cycles >= minimum);
  }
  waiter.notify();
  auto const sleep_start = dwt->CYCCNT;
  hal::sleep_for(2ms);
  check((dwt->CYCCNT - sleep_start) >= 16000U);
  check(waiter.block_for(0ns));
  check(not waiter.block_for(0ns));
  send("PASS finite timeouts and sleep preserving pending notifications\r\n");

  stage = 4;
  bool disarmed = false;
  {
    hal::notifier::scope operation(completion,
                                   [&]() noexcept { disarmed = true; });
    completion.notify();
  }
  check(disarmed);
  check(not waiter.block_for(0ns));
  completion.notify();
  check(not waiter.block_for(0ns));
  send("PASS notifier scope disarm/detach and stale-latch cleanup\r\n");

  stage = 5;
  nvic->IPR[0] = configMAX_SYSCALL_INTERRUPT_PRIORITY;
  nvic->ICPR[0] = 1U;
  nvic->ISER[0] = 1U;
  for (unsigned index = 0; index < 64; ++index) {
    hal::notifier::scope operation(completion, hal::notifier::no_disarm{});
    command_worker((index % 2U) + 1U);
    auto const notified = operation.block_for(20ms);
    // The task edge includes waiter return overhead, before result checks.
    gpioa->BSRR = task_marker;
    check(notified);
    verify_tls(1);
    check(&hal::current_waiter() == saved_waiter);
    gpioa->BRR = task_marker;
  }
  nvic->ICER[0] = 1U;
  check(isr_count == 32);
  check(isr_yields == 32);
  send("PASS 32 task wakeups and 32 ISR wakeups with PendSV requests\r\n");

  stage = 6;
  vTaskPrioritySet(worker_handle, 2);
  command_worker(3);
  auto const spin_start = xTaskGetTickCount();
  while ((xTaskGetTickCount() - spin_start) < 12U) {
    verify_tls(1);
  }
  check(busy_iterations > 0);
  vTaskPrioritySet(worker_handle, 1);
  send("PASS tick-driven preemption preserving C/C++ TLS and errno\r\n");

  stage = 7;
  check(xTaskCreateStatic(
          child, "tlschild", 512, nullptr, 3, child_stack, &child_control) !=
        nullptr);
  vTaskDelay(3);
  check(child_finished == 1);
  verify_tls(1);
  send("PASS static task TLS initialization and deletion\r\n");

  stage = 8;
  send("RESULT PASS checks=");
  hex(checks);
  send(" ticks=");
  hex(xTaskGetTickCount());
  send(" isr=");
  hex(isr_count);
  send(" isr_pendsv=");
  hex(isr_yields);
  send("\r\n");
  for (;;) {
    vTaskDelay(1000);
  }
}
}  // namespace

extern "C"
{
  extern char __stack[];
  void _start();
  void SVC_Handler();
  void PendSV_Handler();
  void SysTick_Handler();

  void hardware_fault()
  {
    fail(0xFA17);
  }

  void hardware_irq()
  {
    // The entry edge follows the compiler-generated ISR prologue.
    gpioa->BSRR = isr_marker;
    std::uint32_t ipsr;
    __asm volatile("mrs %0, ipsr" : "=r"(ipsr));
    check(ipsr == 16);
    isr_count = isr_count + 1U;
    completion.notify();
    if ((scb->ICSR & 0x10000000U) != 0U) {
      isr_yields = isr_yields + 1U;
    }
    // The exit edge precedes the ISR epilogue and exception return.
    gpioa->BRR = isr_marker;
  }

  using vector = void (*)();
  [[gnu::used, gnu::section(".data.init.enter")]]
  extern vector const __interrupt_vector[] = {
    reinterpret_cast<vector>(__stack),
    _start,
    hardware_fault,
    hardware_fault,
    hardware_fault,
    hardware_fault,
    hardware_fault,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    SVC_Handler,
    nullptr,
    nullptr,
    PendSV_Handler,
    SysTick_Handler,
    hardware_irq,
  };

  // Application-owned tick setup; no CPU frequency is baked into the kernel.
  void vPortSetupTimerInterrupt()
  {
    auto const ahb_prescaler = (rcc->CFGR >> 4U) & 0xFU;
    check(ahb_prescaler == 0U);
    systick->LOAD = (cpu_hz / configTICK_RATE_HZ) - 1U;
    systick->VAL = 0;
    systick->CTRL = 7;
  }
  unsigned int _freertos_get_high_resolution_timer_count()
  {
    return dwt->CYCCNT;
  }
  void _freertos_configure_high_resolution_timer()
  {
  }
  void vApplicationGetIdleTaskMemory(StaticTask_t** p_control,
                                     StackType_t** p_stack,
                                     std::uint32_t* p_size)
  {
    static StaticTask_t control;
    static StackType_t stack[512];
    *p_control = &control;
    *p_stack = stack;
    *p_size = 512;
  }
  [[noreturn]] void _exit(int)
  {
    for (;;) {
      __asm volatile("wfi");
    }
  }
}

int main()
{
  configure_board();
  std::set_terminate([]() noexcept { fail(0xDEAD); });
  send("FreeRTOS TLS/waiter hardware test: STM32F10x 64KiB, HSI 8MHz\r\n");
  hal::freertos::install_waiter_provider();
  worker_handle = xTaskCreateStatic(worker,
                                    "worker",
                                    stack_words,
                                    nullptr,
                                    1,
                                    task_stacks[0],
                                    &task_controls[0]);
  check(worker_handle != nullptr);
  check(xTaskCreateStatic(tester,
                          "tester",
                          stack_words,
                          nullptr,
                          2,
                          task_stacks[1],
                          &task_controls[1]) != nullptr);
  vTaskStartScheduler();
  fail(__LINE__);
}
