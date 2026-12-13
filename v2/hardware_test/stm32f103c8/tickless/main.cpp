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
// Maintainer authorship or thorough review of this hardware test is not
// implied.

#include <FreeRTOS.h>
#include <task.h>

import std;
import hal;
import hal.freertos;

static_assert(configUSE_TICKLESS_IDLE == 2);
static_assert(sizeof(TickType_t) * 8 == TICKLESS_TICK_BITS);

namespace {
using word = std::uint32_t;
// STM32 RM0008 Rev 21: RCC, GPIO, USART and TIM2/3/4 register maps.
struct timer_registers
{
  word volatile CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC,
    ARR;
};
struct rcc_registers
{
  word volatile CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR;
};
struct gpio_registers
{
  word volatile CRL, CRH, IDR, ODR, BSRR, BRR;
};
struct uart_registers
{
  word volatile SR, DR, BRR, CR1;
};
static_assert(offsetof(timer_registers, CNT) == 0x24);
static_assert(offsetof(timer_registers, ARR) == 0x2C);
static_assert(offsetof(rcc_registers, APB1ENR) == 0x1C);
auto* const rcc = reinterpret_cast<rcc_registers*>(0x40021000);
auto* const gpio = reinterpret_cast<gpio_registers*>(0x40010800);
auto* const uart = reinterpret_cast<uart_registers*>(0x40013800);
auto* const low = reinterpret_cast<timer_registers*>(0x40000000);
auto* const high = reinterpret_cast<timer_registers*>(0x40000400);
auto* const timer = reinterpret_cast<timer_registers*>(0x40000800);
auto* const systick = reinterpret_cast<word volatile*>(0xE000E010);
auto* const icsr = reinterpret_cast<word volatile*>(0xE000ED04);
auto* const scr = reinterpret_cast<word volatile*>(0xE000ED10);
auto* const pending_clear = reinterpret_cast<word volatile*>(0xE000E280);
auto* const pending_set = reinterpret_cast<word volatile*>(0xE000E200);
constexpr word cpu_hz = TICKLESS_CPU_MHZ * 1'000'000U;
constexpr word counts_per_tick = 1'000'000U / configTICK_RATE_HZ;
static_assert(configTICK_RATE_HZ == 1000);
constexpr word timer_irq_bit = 1U << 30;
// HALbord low bank D10/D11; high bank D0/D1. Duplicate both mux inputs.
constexpr word tick_marker = 0x0120;
constexpr word sleep_marker = 0x0082;
word volatile tick_boundary;
word volatile tick_interrupts;
unsigned sleeps;
unsigned aborted;
unsigned capped;
unsigned zero_tick_wakes;
unsigned indefinite;
unsigned checks;
TickType_t sleep_limit = 16;
word early_wake_us;
hal::notifier* volatile completion_source = nullptr;
bool inject_abort;
bool suppress = false;
char const* scenario = "setup";
TaskHandle_t worker_handle;
thread_local word task_local = 23;

void send(char const* p_text)
{
  for (; *p_text != '\0'; ++p_text) {
    while ((uart->SR & 0x80U) == 0U) {
    }
    uart->DR = static_cast<unsigned char>(*p_text);
  }
  while ((uart->SR & 0x40U) == 0U) {
  }
}
void number(word p_value)
{
  char buffer[12];
  auto const result = std::to_chars(buffer, buffer + 11, p_value);
  *result.ptr = '\0';
  send(buffer);
}
[[noreturn]] void fail(unsigned p_line)
{
  send("FAIL line=");
  number(p_line);
  send(" case=");
  send(scenario);
  send("\r\n");
  asm volatile("cpsid i" ::: "memory");
  while (true) {
    asm volatile("wfi");
  }
}
void check(bool p_value, unsigned p_line = __builtin_LINE())
{
  if (not p_value) {
    fail(p_line);
  }
  ++checks;
}
bool wait_for(word volatile& p_register, word p_mask, word p_value)
{
  for (unsigned attempt = 0; attempt < 1'000'000; ++attempt) {
    if ((p_register & p_mask) == p_value) {
      return true;
    }
  }
  return false;
}
word clock_count()
{
  word before, after, value;
  do {
    before = high->CNT;
    value = low->CNT;
    after = high->CNT;
  } while (before != after);
  return (before << 16U) | value;
}
void arm_counts(word p_counts)
{
  // UG latches PSC/ARR but can also request an update interrupt. Gate UIE
  // and clear pending state before restarting this dedicated tick timer.
  timer->DIER = 0;
  timer->CR1 = 0b100;  // URS: only counter overflow requests an interrupt.
  // RM0008: ARR=0 blocks the counter. The shortest usable period is two
  // counts, including an already-due tick that needs immediate delivery.
  timer->ARR = std::clamp(p_counts, 2U, 65536U) - 1U;
  timer->CNT = 0;
  timer->EGR = 1;
  timer->SR = 0;
  (void)timer->SR;
  asm volatile("dsb" ::: "memory");
  *pending_clear = timer_irq_bit;
  timer->DIER = 1;
  timer->CR1 = 0b1101;
}
void arm_tick()
{
  auto const remaining = static_cast<std::int32_t>(
    (tick_boundary + counts_per_tick) - clock_count());
  arm_counts(remaining > 0 ? static_cast<word>(remaining) : 1U);
}
void report(word p_elapsed, word p_irqs)
{
  send("CASE,");
  send(scenario);
  send(",us=");
  number(p_elapsed);
  send(",tick_irqs=");
  number(p_irqs);
  send("\r\n");
}
void check_delay(TickType_t p_ticks, bool p_tickless)
{
  // Sample after a fresh tick and keep the target absolute while sampling.
  vTaskDelay(1);
  auto const started = xTaskGetTickCount();
  auto deadline = started;
  auto const counts = clock_count();
  auto const irqs = tick_interrupts;
  check(xTaskDelayUntil(&deadline, p_ticks) == pdTRUE);
  auto const elapsed = clock_count() - counts;
  auto const interrupts = tick_interrupts - irqs;
  auto const ended = xTaskGetTickCount();
  check(static_cast<TickType_t>(ended - started) == p_ticks);
  check(elapsed >= ((p_ticks - 1U) * counts_per_tick));
  check(elapsed < ((p_ticks + 2U) * counts_per_tick));
  if (p_tickless) {
    check(interrupts < p_ticks);
  } else {
    check(interrupts == p_ticks);
  }
  check(task_local == 23);
  report(elapsed, interrupts);
}
void run(void*)
{
  // Setup / Exercise / Verify: the same firmware and kernel support A/B checks.
  scenario = "periodic";
  check_delay(32, false);
  suppress = true;
  scenario = "finite";
  check_delay(32, true);
  scenario = "timer_limit";
  sleep_limit = 3;
  check_delay(20, true);
  check(capped != 0);
  sleep_limit = 16;

  scenario = "early_irq_phase";
  auto const phase_start = clock_count();
  auto const phase_tick = xTaskGetTickCount();
  auto const phase_irqs = tick_interrupts;
  for (unsigned iteration = 0; iteration < 8; ++iteration) {
    vTaskDelay(1);
    early_wake_us = 250;
    auto const counts = clock_count();
    check(ulTaskNotifyTakeIndexed(0, pdTRUE, 100) == 1);
    check((clock_count() - counts) < 2U * counts_per_tick);
  }
  auto const phase_elapsed = clock_count() - phase_start;
  auto const phase_ticks =
    static_cast<TickType_t>(xTaskGetTickCount() - phase_tick);
  check(phase_elapsed < ((phase_ticks + 2U) * counts_per_tick));
  check((phase_elapsed + counts_per_tick) > (phase_ticks * counts_per_tick));
  check(zero_tick_wakes != 0);
  report(phase_elapsed, tick_interrupts - phase_irqs);

  scenario = "abort";
  auto const previous = aborted;
  auto counts = clock_count();
  auto irqs = tick_interrupts;
  inject_abort = true;
  check(ulTaskNotifyTakeIndexed(0, pdTRUE, 100) == 1);
  check(aborted > previous);
  report(clock_count() - counts, tick_interrupts - irqs);

  scenario = "indefinite";
  early_wake_us = 2000;
  counts = clock_count();
  irqs = tick_interrupts;
  check(ulTaskNotifyTakeIndexed(0, pdTRUE, portMAX_DELAY) == 1);
  check(indefinite != 0);
  report(clock_count() - counts, tick_interrupts - irqs);

  scenario = "libhal_isr";
  {
    using namespace std::chrono_literals;
    hal::notifier completion;
    hal::notifier::scope operation(completion, []() noexcept {
      systick[0] = 0;
      *icsr = 1U << 25;  // PENDSTCLR.
      completion_source = nullptr;
    });
    completion_source = &completion;
    early_wake_us = 2000;
    counts = clock_count();
    irqs = tick_interrupts;
    check(operation.block_for(100ms));
    check((clock_count() - counts) < 4000);
    report(clock_count() - counts, tick_interrupts - irqs);
  }
  scenario = "libhal_timeout";
  {
    using namespace std::chrono_literals;
    hal::notifier completion;
    hal::notifier::scope operation(completion, hal::notifier::no_disarm{});
    counts = clock_count();
    irqs = tick_interrupts;
    check(not operation.block_for(5ms));
    auto const elapsed = clock_count() - counts;
    check(elapsed >= 5000);
    check(elapsed < 8000);
    report(elapsed, tick_interrupts - irqs);
  }
  scenario = "libhal_sleep";
  {
    using namespace std::chrono_literals;
    counts = clock_count();
    irqs = tick_interrupts;
    hal::sleep_for(20ms);
    check((clock_count() - counts) >= 20000);
    check((clock_count() - counts) < 23000);
    check((tick_interrupts - irqs) < 20);
    report(clock_count() - counts, tick_interrupts - irqs);
  }

  scenario = "counter_rollover";
  vTaskSuspendAll();
  asm volatile("cpsid i" ::: "memory");
  timer->CR1 = 0;
  timer->SR = 0;
  *pending_clear = timer_irq_bit;
  low->CR1 = 0;
  high->CNT = 0xFFFF;
  low->CNT = 0xEC78;  // 5000 counts before uint32 rollover.
  low->CR1 = 1;
  tick_boundary = clock_count();
  arm_tick();
  auto const before_rollover = clock_count();
  asm volatile("cpsie i" ::: "memory");
  xTaskResumeAll();
  check_delay(12, true);
  check(clock_count() < before_rollover);

  scenario = "tick_rollover";
  vTaskSuspendAll();
  asm volatile("cpsid i" ::: "memory");
  vTaskStepTick(
    static_cast<TickType_t>((portMAX_DELAY - 4U) - xTaskGetTickCount()));
  asm volatile("cpsie i" ::: "memory");
  xTaskResumeAll();
  check_delay(12, true);
  check(xTaskGetTickCount() < 12);
  check(sleeps != 0);
  send("RESULT PASS checks=");
  number(checks);
  send(" sleeps=");
  number(sleeps);
  send(" aborts=");
  number(aborted);
  send(" capped=");
  number(capped);
  send(" partial=");
  number(zero_tick_wakes);
  send(" indefinite=");
  number(indefinite);
  send("\r\n");
  auto next = xTaskGetTickCount();
  for (;;) {
    xTaskDelayUntil(&next, configTICK_RATE_HZ);
    check(task_local == 23);
    send("HEARTBEAT ticks=");
    number(xTaskGetTickCount());
    send(" sleeps=");
    number(sleeps);
    send("\r\n");
  }
}
void configure_board()
{
  rcc->CR = rcc->CR | 1U;
  if (not wait_for(rcc->CR, 2U, 2U)) {
    while (true) {
    }
  }
  rcc->CFGR = rcc->CFGR & ~3U;
  if (not wait_for(rcc->CFGR, 0xCU, 0)) {
    while (true) {
    }
  }
  rcc->CFGR = rcc->CFGR & ~0x3FF0U;
  rcc->APB2ENR = rcc->APB2ENR | 0x4004U;
  gpio->BRR = tick_marker | sleep_marker;
  gpio->CRL = (gpio->CRL & ~0xF0F000F0U) | 0x20200020U;
  gpio->CRH = (gpio->CRH & ~0xFFFU) | 0x4B2U;
  uart->BRR = (8'000'000U + 57600U) / 115200U;
  uart->CR1 = 0x200CU;
  if constexpr (TICKLESS_CPU_MHZ == 72) {
    rcc->CR = rcc->CR & ~0x01000000U;
    check(wait_for(rcc->CR, 0x02000000U, 0));
    rcc->CR = rcc->CR & ~0x00010000U;
    check(wait_for(rcc->CR, 0x00020000U, 0));
    rcc->CR = (rcc->CR & ~0x00040000U) | 0x00010000U;
    check(wait_for(rcc->CR, 0x00020000U, 0x00020000U));
    *reinterpret_cast<word volatile*>(0x40022000) = 0x12U;
    rcc->CFGR = 0x001D8400U;
    rcc->CR = rcc->CR | 0x01000000U;
    check(wait_for(rcc->CR, 0x02000000U, 0x02000000U));
    rcc->CFGR = rcc->CFGR | 2U;
    check(wait_for(rcc->CFGR, 0xCU, 8U));
    uart->BRR = (cpu_hz + 57600U) / 115200U;
  }
  *reinterpret_cast<word volatile*>(0xE000ED08) = 0x08000000;
  *scr = *scr & ~6U;  // Ordinary Sleep, SLEEPONEXIT off.
  send("TICKLESS STM32F103C8 cpu_hz=");
  number(cpu_hz);
  send(" tick_bits=");
  number(sizeof(TickType_t) * 8);
  send("\r\n");
  // A bounded startup window lets capture tools and a debug probe connect
  // after reset, before the test starts entering ordinary Sleep.
  systick[1] = cpu_hz / 8U - 1U;
  systick[2] = 0;
  systick[0] = 1;  // CPU/8, no interrupt, one-second polling window.
  bool elapsed = false;
  for (word poll = 0; poll < cpu_hz; ++poll) {
    if ((systick[0] & 0x10000U) != 0) {
      elapsed = true;
      break;
    }
  }
  systick[0] = 0;
  check(elapsed);
}
}  // namespace

extern "C"
{
  // This UART-only firmware runs without a semihosting debugger. The CRT
  // requests its command line before main(), so reject that request safely.
  int sys_semihost(int, void*)
  {
    return -1;
  }
  void SysTick_Handler();
  void tick_interrupt()
  {
    gpio->BSRR = tick_marker;
    timer->CR1 = 0;
    timer->SR = 0;
    tick_boundary = tick_boundary + counts_per_tick;
    tick_interrupts = tick_interrupts + 1;
    SysTick_Handler();
    arm_tick();
    gpio->BRR = tick_marker;
  }
  void wake_interrupt()
  {
    systick[0] = 0;
    if (completion_source != nullptr) {
      completion_source->notify();
      return;
    }
    BaseType_t woken = pdFALSE;
    xTaskNotifyIndexedFromISR(worker_handle, 0, 1, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
  }
  void vPortSetupTimerInterrupt()
  {
    rcc->APB1ENR = rcc->APB1ENR | 7U;
    for (auto* current : { low, high, timer }) {
      current->CR1 = 0;
      current->DIER = 0;
    }
    low->PSC = cpu_hz / 1'000'000U - 1;
    low->ARR = 0xFFFF;
    low->EGR = 1;
    low->SR = 0;
    high->PSC = 0;
    high->ARR = 0xFFFF;
    high->EGR = 1;
    high->SR = 0;
    high->SMCR = 0x17;  // TIM3 ITR1 = TIM2 TRGO, external clock mode 1.
    high->CR1 = 1;
    low->CR2 = 0x20;  // Update event -> TRGO.
    low->CR1 = 1;
    timer->PSC = cpu_hz / 1'000'000U - 1;
    timer->DIER = 1;
    reinterpret_cast<std::uint8_t volatile*>(0xE000E400)[30] =
      configKERNEL_INTERRUPT_PRIORITY;
    *reinterpret_cast<word volatile*>(0xE000E100) = timer_irq_bit;
    tick_boundary = clock_count();
    arm_tick();
  }
  void vPortSuppressTicksAndSleep(TickType_t p_expected_idle_time)
  {
    if (not suppress) {
      return;
    }
    check(xTaskGetSchedulerState() == taskSCHEDULER_SUSPENDED);
    if (inject_abort) {
      inject_abort = false;
      xTaskNotifyIndexed(worker_handle, 0, 1, eSetBits);
    }
    asm volatile("cpsid i\n dsb\n isb" ::: "memory");
    timer->CR1 = 0;
    auto const status = eTaskConfirmSleepModeStatus();
    if ((status == eAbortSleep) or ((timer->SR & 1U) != 0)) {
      ++aborted;
      if ((timer->SR & 1U) == 0) {
        arm_tick();
      }
      asm volatile("cpsie i" ::: "memory");
      return;
    }
    if (status == eNoTasksWaitingTimeout) {
      ++indefinite;
    }
    auto const ticks = std::min(p_expected_idle_time, sleep_limit);
    if (ticks < p_expected_idle_time) {
      ++capped;
    }
    auto const remaining = static_cast<std::int32_t>(
      (tick_boundary + (ticks * counts_per_tick)) - clock_count());
    arm_counts(remaining > 0 ? static_cast<word>(remaining) : 1U);
    if (early_wake_us != 0) {
      systick[1] = (early_wake_us * (cpu_hz / 1'000'000U)) - 1;
      systick[2] = 0;
      systick[0] = 0b111;
      early_wake_us = 0;
    }
    gpio->BSRR = sleep_marker;
    asm volatile("dsb\n wfi\n isb" ::: "memory");
    gpio->BRR = sleep_marker;
    timer->CR1 = 0;
    timer->SR = 0;
    *pending_clear = timer_irq_bit;
    ++sleeps;
    auto const whole_ticks = (clock_count() - tick_boundary) / counts_per_tick;
    check(whole_ticks <= p_expected_idle_time);
    auto const stepped =
      std::min(whole_ticks, static_cast<word>(p_expected_idle_time - 1U));
    if (stepped == 0) {
      ++zero_tick_wakes;
    }
    vTaskStepTick(static_cast<TickType_t>(stepped));
    tick_boundary = tick_boundary + (stepped * counts_per_tick);
    if (whole_ticks > stepped) {
      *pending_set = timer_irq_bit;
    } else {
      arm_tick();
    }
    asm volatile("cpsie i" ::: "memory");
  }
  extern char __stack[];
  void _start();
  void SVC_Handler();
  void PendSV_Handler();
  void hardware_fault()
  {
    fail(__builtin_LINE());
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
    wake_interrupt,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    tick_interrupt,
  };
  void vApplicationGetIdleTaskMemory(StaticTask_t** p_control,
                                     StackType_t** p_stack,
                                     uint32_t* p_size)
  {
    static StaticTask_t control;
    static StackType_t stack[512];
    *p_control = &control;
    *p_stack = stack;
    *p_size = 512;
  }
  unsigned int _freertos_get_high_resolution_timer_count()
  {
    return clock_count();
  }
  void _freertos_configure_high_resolution_timer()
  {
  }
  void* __wrap_pvPortMalloc(std::size_t)
  {
    fail(__builtin_LINE());
  }
  void* __wrap_malloc(std::size_t)
  {
    fail(__builtin_LINE());
  }
  void* __wrap_calloc(std::size_t, std::size_t)
  {
    fail(__builtin_LINE());
  }
  void* __wrap_realloc(void*, std::size_t)
  {
    fail(__builtin_LINE());
  }
}

int main()
{
  configure_board();
  std::set_terminate([] { fail(__builtin_LINE()); });
  hal::freertos::install_waiter_provider();
  static StaticTask_t control;
  static StackType_t stack[1024];
  worker_handle =
    xTaskCreateStatic(run, "tickless", 1024, nullptr, 1, stack, &control);
  check(worker_handle != nullptr);
  vTaskStartScheduler();
  check(false);
}
