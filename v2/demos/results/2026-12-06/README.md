# STM32F103C8 v2 demo validation — 2026-12-06

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

The merged demo from commit `71b4023063028ea6d883dfb7dd8b56dbad3367d9` passed on an
STM32F103C8 with 64 KiB flash and 20 KiB RAM, using its nominal 8 MHz HSI clock.
The firmware was programmed and its flash contents verified before recording.
It uses kernel 11.3.3, ARM MCU 2.0.0-alpha.6, LLVM 23, and MinSizeRel.
The [manifest](results.json) records the exact dependency recipe revisions and
firmware SHA-256.

Three reset/startup captures were followed by 60 seconds of continued operation
without resetting. All captures had repeated `PASS` reports, monotonically
increasing timer and blinker counters, and no `FAIL` messages. Each report
followed ten TIM2 completions delivered through the FreeRTOS task notification
waiter. The firmware also checked each timer duration against its DWT clock,
notification timeouts, and continued progress of the blinker task.

| Capture | Progress reports | Final timer completions | Final blinker count |
| --- | ---: | ---: | ---: |
| startup-1 | 12 | 120 | 25 |
| startup-2 | 12 | 120 | 25 |
| startup-3 | 12 | 120 | 25 |
| sustained | 59 | 710 | 143 |

The sustained capture continues startup 3, so there were at least
**950 timer completions across the three boots**. Report-to-report host UART
intervals had a mean of **1007.454 ms** and ranged from
**1005.673–1009.525 ms** across 91 intervals.
The nominal interval is one second for ten 100 ms timer requests, plus loop and
serial-output overhead. The blinker uses a separate 500 ms waiter sleep.

These intervals are timestamps of UART lines received by the host, including
USB/OS buffering and serial output. They are not independent GPIO or
logic-analyzer measurements of the timer period. The firmware's timer-duration
acceptance range is 95–500 ms; this recording does not tighten that per-event
bound or establish worst-case latency. C++ exception isolation, destructor
cleanup, and other chips are outside this demo's checks.

## Reproduce

Build and flash the demo using the [demo instructions](../../README.md) and the
STM32F103C8 UART bootloader. Observe USART1 at 115200 baud, 8-N-1. Reset three
times and verify that the startup banner returns, `wakeups` advances by ten
per report, and `blinks` continues increasing. Then observe at least 60 seconds
without resetting. The [hardware-test instructions](../../../hardware_test/stm32f103c8/README.md#run-over-the-serial-bootloader)
describe the RTS/BOOT0 and DTR/reset wiring used on this board.

The four `.log` files retain the firmware output. [events.csv](events.csv)
contains host monotonic timestamps relative to each capture's start, together
with the two counters. [results.json](results.json) contains the summary and
build identification.
