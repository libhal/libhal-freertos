# FreeRTOS with libhal v5

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

This standalone application demonstrates the packaged kernel with the libhal v5
module APIs and `hal.freertos` waiter provider on an **STM32F103C8**. It uses the
board's current CPU clock (8 MHz HSI after reset); the kernel contains no CPU
frequency setting.

## Build

Build this repository's v2 waiter provider as a local `latest` package. Every
other dependency, including ARM MCU v2, is a published alpha release. Run these
commands from this repository's root:

```sh
conan config install https://github.com/libhal/conan-config2.git
conan hal setup
conan create v2 --version=latest --build=missing \
  -pr:h hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 \
  -o freertos_version=11.3.3
conan build v2/demos --build=missing \
  -pr:h hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8
```

LLVM/Clang is the supported compiler. To test the retained kernel, create
`freertos/10.6.0` with the same profiles and use
`-o freertos_version=10.6.0` when creating the waiter provider and building the
demo.

The `freertos_demo`, `stdio`, `shared_i2c` and `exception_test` ELF, `.hex`, and
`.bin` files are written under
`v2/demos/build/stm32f103c8-clang-23-11.3.3/MinSizeRel/`.
Use the MCU profile's flash layout when programming the board. Compilation and
linking do not verify peripheral timing or scheduler behavior on hardware.

## Runtime behavior

- One static task toggles PC13 every 500 ms using `hal::sleep_for()`. Its waiter
  blocks that task through a FreeRTOS task notification.
- A second static task schedules TIM2 for 100 ms and blocks with a
  `hal::notifier::scope`. The timer callback notifies it from the ISR; the
  FreeRTOS backend requests PendSV when a task switch is needed.
- USART1 (PA9 TX / PA10 RX, 115200 baud) prints a startup banner and a `PASS`
  progress line every ten timer completions. The `blinks` counter should also
  advance, demonstrating that both tasks continue to run. The demo stops with
  a `FAIL` message if a notification times out, a timer interval falls outside
  95–500 ms, or the blinker stops advancing.
- The platform installs the SVC and PendSV vectors and supplies
  `vPortSetupTimerInterrupt()`. That hook configures the libhal SysTick driver
  at `configTICK_RATE_HZ`, then routes SysTick directly to the FreeRTOS handler.
  SysTick is reserved for the scheduler; TIM2 handles the demo's waits.
- Interrupts used by the timer and serial drivers receive a priority that
  permits FreeRTOS `FromISR` calls. The DWT counter supplies runtime statistics.

All application task control blocks and stacks, plus the idle task's storage,
are static. Stack sizes include room for picolibc TLS; increase them if the
application's TLS image or stack use grows. There are no dynamically created
tasks. The demo uses the default kernel configuration, including its normal
non-tickless idle behavior.

## stdio

`stdio` prints from several tasks at once through `hal::freertos::connect_stdio()`.

- Two tasks at the same priority print numbered lines without waiting in
  between, so FreeRTOS switches between them in the middle of their lines. Each
  line still comes out in one piece.
- A third task echoes each line typed at the console.

## shared_i2c

`shared_i2c` uses one I2C bus from two tasks, through a `hal::thread_safe_i2c`
and a `hal::freertos::mutex`. Each task lists the devices on the bus every
500 ms, and both should always find the same ones.

- The bus is I2C1: SCL is PB6 and SDA is PB7. Both need a pull-up resistor, which
  most sensor boards already have.
- The platform file creates the bus and its lock. The tasks only see a
  `hal::i2c`.
- It raises the bus's `slack` to 10 ms, because the other task can run in the
  middle of a transaction.

## Exception test

`exception_test`, in [`exceptions/`](exceptions), checks that
[libexcept](https://github.com/libhal/libexcept) keeps each task's exceptions
apart. It shares `main.cpp` and the platform file with `freertos_demo`.

- Two tasks at the same priority throw and catch `hal::io_error` in a loop. A
  destructor yields while each exception propagates, and each handler blocks
  for a tick, so the tasks switch in the middle of every throw and every
  catch. Each task checks that it caught its own exception.
- A reporter task prints `PASS catches=<task 0>/<task 1>` every second. It
  prints `FAIL` and stops if a task catches another task's exception or stops
  catching.
- libexcept keeps its exception state in each task's TLS block.
  `exceptions/allocator.cpp` gives each task two 64-byte slots in TLS for
  thrown exceptions, so tasks never share exception memory.

The v1 demos, including LPC4078, remain in [`../../v1/demos`](../../v1/demos).
LPC40 drivers have not yet been ported to ARM MCU v2; STM32F103C8 is the currently
supported v2 example.

## Recorded hardware validation

The [STM32F103C8 validation results](results/2026-12-06/README.md) cover three
startups and a 60-second continuous run of the merged v2 demo with kernel
11.3.3 and ARM MCU 2.0.0-alpha.6. The logs record timer ISR notifications and
continued progress of both static tasks, with no failure reports.
