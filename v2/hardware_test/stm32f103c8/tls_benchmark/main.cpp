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

#include "access.hpp"

#include <FreeRTOS.h>
#include <task.h>

import std;
import hal.freertos;

namespace {
using benchmark::word;
// STM32 RM0008: RCC/GPIO/USART; Armv7-M: SCB, SysTick, DEMCR and DWT.
struct rcc_registers
{
  word volatile CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR;
};
struct gpio_registers
{
  word volatile CRL, CRH, IDR, ODR, BSRR, BRR;
};
struct uart_registers
{
  word volatile SR, DR, BRR, CR1;
};
struct systick_registers
{
  word volatile CTRL, LOAD, VAL;
};
struct scb_registers
{
  word volatile ICSR, VTOR;
};
struct debug_registers
{
  word volatile DHCSR, DCRSR, DCRDR, DEMCR;
};
struct dwt_registers
{
  word volatile CTRL, CYCCNT;
};
struct flash_registers
{
  word volatile ACR;
};
static_assert(offsetof(rcc_registers, APB2ENR) == 0x18);
static_assert(offsetof(gpio_registers, CRH) == 0x4);
static_assert(offsetof(gpio_registers, BSRR) == 0x10);
static_assert(offsetof(gpio_registers, BRR) == 0x14);
static_assert(offsetof(uart_registers, CR1) == 0xC);
static_assert(offsetof(systick_registers, VAL) == 0x8);
static_assert(offsetof(scb_registers, VTOR) == 0x4);
static_assert(offsetof(debug_registers, DEMCR) == 0xC);
static_assert(offsetof(dwt_registers, CYCCNT) == 0x4);
auto* const rcc = reinterpret_cast<rcc_registers*>(0x4002'1000);
auto* const gpioa = reinterpret_cast<gpio_registers*>(0x4001'0800);
auto* const uart = reinterpret_cast<uart_registers*>(0x4001'3800);
auto* const systick = reinterpret_cast<systick_registers*>(0xE000'E010);
auto* const scb = reinterpret_cast<scb_registers*>(0xE000'ED04);
auto* const debug = reinterpret_cast<debug_registers*>(0xE000'EDF0);
auto* const dwt = reinterpret_cast<dwt_registers*>(0xE000'1000);
auto* const flash = reinterpret_cast<flash_registers*>(0x4002'2000);
constexpr word cpu_hz = 72'000'000;
#ifdef BENCHMARK_LOGIC_CAPTURE
// Duplicate markers across HALbord's mux banks: low D10/D11, high D0/D1.
constexpr word window_marker = 0x0120;  // PA5 and PA8.
constexpr word phase_marker = 0x0082;   // PA1 and PA7.
#endif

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

void hex(word p_value)
{
  char text[11] = "0x00000000";
  constexpr char digits[] = "0123456789ABCDEF";
  for (unsigned index = 0; index < 8; ++index) {
    text[9 - index] = digits[p_value & 0xFU];
    p_value >>= 4U;
  }
  send(text);
}

void field(word p_value)
{
  send(",");
  hex(p_value);
}

void check(bool p_condition, unsigned p_line = __builtin_LINE())
{
  if (not p_condition) {
    send("FAIL line=");
    hex(p_line);
    send("\r\n");
    __asm volatile("cpsid i" ::: "memory");
    for (;;) {
      __asm volatile("wfi");
    }
  }
}

struct timing
{
  word cycles;
  word checksum;
};

template<typename Operation>
timing timed(Operation p_operation)
{
  word mask;
  __asm volatile("mrs %0, primask\n cpsid i\n dsb\n isb"
                 : "=r"(mask)::"memory");
#ifdef BENCHMARK_LOGIC_CAPTURE
  gpioa->BSRR = window_marker;
  __asm volatile("dsb" ::: "memory");
#endif
  auto const start = dwt->CYCCNT;
  __asm volatile("" ::: "memory");
  auto const value = p_operation();
  __asm volatile("dsb\n isb" ::: "memory");
  auto const elapsed = dwt->CYCCNT - start;
#ifdef BENCHMARK_LOGIC_CAPTURE
  gpioa->BRR = window_marker;
  __asm volatile("dsb" ::: "memory");
#endif
  __asm volatile("msr primask, %0" ::"r"(mask) : "memory");
  return { elapsed, value };
}

[[gnu::noinline]] timing measure_calls(benchmark::access p_access,
                                       word p_count,
                                       word volatile* p_pointer,
                                       word p_seed)
{
  return timed([=] {
    word sum = 0;
    for (word index = 0; index < p_count; ++index) {
      sum += p_access(p_pointer, p_seed);
    }
    return sum;
  });
}

[[gnu::noinline]] timing measure_batch(benchmark::batch p_batch,
                                       word p_count,
                                       word volatile* p_pointer,
                                       word p_seed)
{
  return timed([=] { return p_batch(p_count, p_pointer, p_seed); });
}

void record(char const* p_kind,
            word p_task,
            char const* p_name,
            char const* p_mode,
            word p_count,
            word p_sample,
            timing p_timing)
{
  send(p_kind);
  field(p_task);
  send(",");
  send(p_name);
  send(",");
  send(p_mode);
  field(p_count);
  field(p_sample);
  field(p_timing.cycles);
  field(p_timing.checksum);
  send("\r\n");
}

constexpr word stack_words = 1024;
StackType_t stacks[2][stack_words];
StaticTask_t controls[2];
TaskHandle_t handles[2];
word waiter_addresses[2];

#ifdef BENCHMARK_LOGIC_CAPTURE
void suite(word p_task)
{
  auto const identity = 0x110U + (p_task * 0x10U);
  benchmark::prepare(identity);
  benchmark::reset(
    identity);  // Warm runtime-initialized TLS before measurement.
  auto const waiter = benchmark::read_waiter(nullptr, 0);
  waiter_addresses[p_task - 1U] = waiter;
  send("WAITER");
  field(p_task);
  field(waiter);
  send("\r\n");
  word volatile local = identity;
  struct test_case
  {
    char const* name;
    benchmark::access access;
    word volatile* pointer;
    word initial;
    bool increments;
  };
  test_case const cases[] = {
    { "register", benchmark::read_register, nullptr, identity, false },
    { "global", benchmark::read_global, nullptr, 7, false },
    { "stack_pointer", benchmark::read_pointer, &local, identity, false },
    { "tls", benchmark::read_tls, nullptr, identity, false },
    { "cached_tls_pointer",
      benchmark::read_pointer,
      benchmark::tls_address(),
      identity,
      false },
    { "guarded_tls",
      benchmark::read_guarded_tls,
      nullptr,
      identity + 100U,
      false },
    { "current_waiter", benchmark::read_waiter, nullptr, waiter, false },
    { "increment_global", benchmark::increment_global, nullptr, 7, true },
    { "increment_tls", benchmark::increment_tls, nullptr, identity, true },
  };
  for (auto const& entry : cases) {
    for (word sample = 0; sample < 5; ++sample) {
      for (word count : { 64U, 256U }) {
        benchmark::reset(identity);
        local = identity;
        auto const result =
          measure_calls(entry.access, count, entry.pointer, identity);
        auto const expected =
          (count * entry.initial) +
          (entry.increments ? (count * (count - 1U)) / 2U : 0U);
        check(result.checksum == expected);
        record("LOGIC", p_task, entry.name, "calls", count, sample, result);
      }
    }
  }
  benchmark::reset(identity);
  check(benchmark::isolated(identity));
}
#else
void suite(word p_task)
{
  auto const identity = 0x110U + (p_task * 0x10U);
  for (word sample = 0; sample < 5; ++sample) {
    record("TIMER", p_task, "barriers", "empty", 0, sample, timed([] {
             return 0U;
           }));
  }
  benchmark::prepare(identity);
  // No earlier call has touched either dynamically initialized TLS object.
  auto const cold = measure_calls(benchmark::read_guarded_tls, 1, nullptr, 0);
  check(cold.checksum == (identity + 100U));
  record("COLD", p_task, "guarded_tls", "calls", 1, 0, cold);
  auto const waiter = measure_calls(benchmark::read_waiter, 1, nullptr, 0);
  check(waiter.checksum != 0U);
  waiter_addresses[p_task - 1U] = waiter.checksum;
  record("COLD", p_task, "current_waiter", "calls", 1, 0, waiter);

  word volatile local = identity;
  auto* const cached_tls = benchmark::tls_address();
  struct test_case
  {
    char const* name;
    benchmark::access access;
    benchmark::batch batch;
    word volatile* pointer;
    word initial;
    bool increments;
  };
  test_case const cases[] = {
    { "register",
      benchmark::read_register,
      benchmark::batch_register,
      nullptr,
      identity,
      false },
    { "global",
      benchmark::read_global,
      benchmark::batch_global,
      nullptr,
      7,
      false },
    { "function_static",
      benchmark::read_static,
      benchmark::batch_static,
      nullptr,
      7,
      false },
    { "stack_pointer",
      benchmark::read_pointer,
      benchmark::batch_pointer,
      &local,
      identity,
      false },
    { "tls",
      benchmark::read_tls,
      benchmark::batch_tls,
      nullptr,
      identity,
      false },
    { "function_tls",
      benchmark::read_local_tls,
      benchmark::batch_local_tls,
      nullptr,
      identity,
      false },
    { "cached_tls_pointer",
      benchmark::read_pointer,
      benchmark::batch_pointer,
      cached_tls,
      identity,
      false },
    { "guarded_tls",
      benchmark::read_guarded_tls,
      benchmark::batch_guarded_tls,
      nullptr,
      identity + 100U,
      false },
    { "current_waiter",
      benchmark::read_waiter,
      nullptr,
      nullptr,
      waiter.checksum,
      false },
    { "increment_global",
      benchmark::increment_global,
      benchmark::batch_increment_global,
      nullptr,
      7,
      true },
    { "increment_stack",
      benchmark::increment_pointer,
      benchmark::batch_increment_pointer,
      &local,
      identity,
      true },
    { "increment_tls",
      benchmark::increment_tls,
      benchmark::batch_increment_tls,
      nullptr,
      identity,
      true },
    { "increment_guarded_tls",
      benchmark::increment_guarded_tls,
      benchmark::batch_increment_guarded_tls,
      nullptr,
      identity + 100U,
      true },
  };

  for (auto const& entry : cases) {
    for (word mode = 0; mode < 2; ++mode) {
      if ((mode == 1U) and (entry.batch == nullptr)) {
        continue;
      }
      // Two loop lengths expose fixed overhead and per-operation slopes.
      for (word sample = 0; sample < 5; ++sample) {
        for (word count : { 64U, 256U }) {
          benchmark::reset(identity);
          local = identity;
          auto const result =
            (mode == 0U)
              ? measure_calls(entry.access, count, entry.pointer, identity)
              : measure_batch(entry.batch, count, entry.pointer, identity);
          auto const expected =
            (count * entry.initial) +
            (entry.increments ? (count * (count - 1U)) / 2U : 0U);
          check(result.checksum == expected);
          record("BENCH",
                 p_task,
                 entry.name,
                 mode == 0U ? "calls" : "batch",
                 count,
                 sample,
                 result);
        }
      }
    }
  }
  benchmark::reset(identity);
  check(benchmark::isolated(identity));
}
#endif

bool wait_for(word volatile& p_register, word p_mask, word p_value)
{
  for (unsigned count = 0; count < 1'000'000; ++count) {
    if ((p_register & p_mask) == p_value) {
      return true;
    }
  }
  return false;
}

void first(void*)
{
  // Read back the selected source, prescalers, flash settings and tick setup.
  check((rcc->CR & 0x0303'0003U) == 0x0303'0003U);
  check((rcc->CFGR & 0x007F'FFFFU) == 0x001D'840AU);
  check((flash->ACR & 0x17U) == 0x12U);
  check(uart->BRR == 625U);
  check(systick->LOAD == 71'999U);
  send("CLOCK");
  field(rcc->CR);
  field(rcc->CFGR);
  field(flash->ACR);
  field(uart->BRR);
  field(systick->LOAD);
  send("\r\n");
#ifdef BENCHMARK_LOGIC_CAPTURE
  // Identify the mux bank and check 31 tick intervals against the FX2 clock.
  gpioa->BSRR = phase_marker;
  vTaskDelay(1);
  for (word index = 0; index < 32; ++index) {
    if ((index % 2U) == 0U) {
      gpioa->BSRR = window_marker;
    } else {
      gpioa->BRR = window_marker;
    }
    vTaskDelay(1);
  }
  gpioa->BRR = window_marker | phase_marker;
#endif
  suite(1);
  xTaskNotifyGive(handles[1]);
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  check(benchmark::isolated(0x120U));
  check(waiter_addresses[0] != waiter_addresses[1]);
  send(
    "RESULT PASS two static tasks; checksums and TLS isolation verified\r\n");
  vTaskSuspend(nullptr);
}

void second(void*)
{
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  suite(2);
  xTaskNotifyGive(handles[0]);
  vTaskSuspend(nullptr);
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
    check(false);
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
  };
  void vPortSetupTimerInterrupt()
  {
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
                                     word* p_size)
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
  rcc->CR = rcc->CR | 0x1U;
  // UART becomes available below, before external-clock startup checks.
  if (not wait_for(rcc->CR, 0x2U, 0x2U)) {
    _exit(1);
  }
  rcc->CFGR = rcc->CFGR & ~0x3U;
  if (not wait_for(rcc->CFGR, 0xCU, 0U)) {
    _exit(1);
  }
  rcc->CFGR = rcc->CFGR & ~0x3FF0U;
  rcc->APB2ENR = rcc->APB2ENR | 0x4004U;
  gpioa->CRH = (gpioa->CRH & ~0xFF0U) | 0x4B0U;
#ifdef BENCHMARK_LOGIC_CAPTURE
  gpioa->BRR = window_marker | phase_marker;
  gpioa->CRL = (gpioa->CRL & ~0xF0F0'00F0U) | 0x2020'0020U;
  gpioa->CRH = (gpioa->CRH & ~0xFU) | 0x2U;
#endif
  uart->BRR = (8'000'000U + 57600U) / 115200U;
  uart->CR1 = 0x200CU;
  // RM0008 Rev 21, 3.3.3 and 7.3: configure flash before increasing HCLK.
  // HSE is the MicroMod's 8 MHz resonator; PLL x9, AHB/APB2 /1, APB1 /2,
  // ADC /6 (12 MHz) and USB /1.5 (48 MHz, peripheral remains disabled).
  rcc->CR = rcc->CR & ~0x0100'0000U;
  check(wait_for(rcc->CR, 0x0200'0000U, 0U));
  rcc->CR = rcc->CR & ~0x0001'0000U;
  check(wait_for(rcc->CR, 0x0002'0000U, 0U));
  rcc->CR = (rcc->CR & ~0x0004'0000U) | 0x0001'0000U;
  check(wait_for(rcc->CR, 0x0002'0000U, 0x0002'0000U));
  flash->ACR = 0x12U;  // Two wait states, prefetch enabled.
  check((flash->ACR & 0x17U) == 0x12U);
  rcc->CFGR = 0x001D'8400U;
  rcc->CR = rcc->CR | 0x0100'0000U;
  check(wait_for(rcc->CR, 0x0200'0000U, 0x0200'0000U));
  rcc->CFGR = rcc->CFGR | 0x2U;
  check(wait_for(rcc->CFGR, 0xCU, 0x8U));
  uart->BRR = (cpu_hz + 57600U) / 115200U;
  scb->VTOR = 0x08000000;
  debug->DEMCR = debug->DEMCR | 0x01000000U;
  dwt->CYCCNT = 0;
  dwt->CTRL = dwt->CTRL | 0x1U;
  check((dwt->CTRL & 0x1U) != 0U);
  send(
    "TLS benchmark " BENCHMARK_BUILD_TYPE
    " STM32F103C8 HSE 8MHz PLL x9 72MHz; flash 2WS; prefetch on; LTO off\r\n");
  send("kind,task,case,mode,iterations,sample,cycles,checksum\r\n");
  hal::freertos::install_waiter_provider();
  handles[0] = xTaskCreateStatic(
    first, "bench1", stack_words, nullptr, 1, stacks[0], &controls[0]);
  handles[1] = xTaskCreateStatic(
    second, "bench2", stack_words, nullptr, 1, stacks[1], &controls[1]);
  check((handles[0] != nullptr) and (handles[1] != nullptr));
  vTaskStartScheduler();
  check(false);
}
