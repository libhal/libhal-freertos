# STM32F103C8 TLS and waiter validation

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

Standalone LLVM/Clang hardware test for the libhal v5 FreeRTOS waiter provider.
It targets an STM32F103C8 with 64 KiB flash and 20 KiB RAM, configures the
8 MHz HSI clock, and supplies the application-owned 1 kHz SysTick setup.
It uses USART1 on PA9/PA10 at 115200 baud, 8-N-1. RTS selects BOOT0 and DTR
controls reset on the serial-bootloader board used for the recorded run.

The separate [TLS benchmark](tls_benchmark/README.md) compares access costs
for globals, TLS, stack-backed pointers and the waiter lookup on this chip.

The separate [tickless idle test](tickless/README.md) checks whether an
application-owned timer can suppress scheduler ticks while FreeRTOS and
libhal waits still meet their deadlines and respond to early interrupts.
It tests a custom STM32 register implementation together with the kernel
package and waiter adapter; it does not exercise ARM MCU's timer drivers or
provide a reusable tickless driver. The same 32-tick wait produces 32
scheduler tick ISRs periodically and one with suppression, with an
intermediate timer wake to respect the fixture's sleep limit. This is an
interrupt-count check, not a power measurement. See the
[results and annotated waveform](tickless/results/2026-12-10/README.md).

This is a board-specific validation app, not a portable driver demo. Its small
register maps keep the test independent of the platform library. Register
offsets follow [ST RM0008](https://www.st.com/resource/en/reference_manual/rm0008-.pdf)
(RCC, GPIO and USART) and the Armv7-M core register map.

## Build

Run from the repository root. The toolchain must use picolibc native TLS;
GCC is deferred. The required kernel and adapter recipes must include the
merged TLS changes. To use sibling checkouts rather than published recipes:

```sh
conan create ../freertos --version=10.6.0 --build=missing --build="freertos/*" \
  -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8
conan create v2 --version=2.0.0-alpha.1 --build=missing --build="libhal-freertos/*" \
  -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8
```

Then build this application:

```sh
conan build v2/hardware_test/stm32f103c8 --build=missing \
  -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 \
  -s:h build_type=MinSizeRel \
  -o:b "llvm-toolchain/*:use_semihosting=False"
```

Disabling semihosting selects the normal CRT, so startup does not need a
debugger. The build produces `hardware_test` (ELF), `hardware_test.bin` and
a linker map under `build/MinSizeRel` inside this directory. Its linker settings
reserve 2 KiB for the main stack. Every task stack also budgets for TLS.
Worker, tester, child and idle tasks all use statically allocated stacks and
control blocks.

## Run over the serial bootloader

Choose the connected board explicitly. The following assumes the RTS/BOOT0 and
DTR/reset wiring above. Replace `<port>` with that board's serial port.

```sh
set -e
python3 -m pip install stm32loader pyserial
stm32loader -p <port> -B -f F1
stm32loader -p <port> -B -f F1 -e -w -v -n \
  v2/hardware_test/stm32f103c8/build/MinSizeRel/hardware_test.bin
python3 v2/hardware_test/stm32f103c8/run_serial.py \
  --port <port> --output-directory /tmp/freertos-hardware-captures --runs 3
```

The serial bootloader can fail to synchronize on the first attempt; retry once.
The capture script resets an already-flashed board, records each run separately,
and fails on a reported assertion, timeout, or missing `RESULT PASS`. It does
not flash firmware or overwrite existing captures.

## Checks and evidence

- Initialized and zero-initialized C/C++ TLS, 64-byte alignment, lazy
  function-local TLS initialization and task-local `errno`.
- A stable waiter per task and distinct waiters for the worker and tester.
- Notification latching/coalescing, clearing, and preservation of notification
  indexes 0 and 2 around the waiter's reserved index 1.
- Finite timed waits and sleep duration, checked against scheduler ticks and
  DWT cycles; pending notifications survive sleep.
- Scope disarm, detach and stale-notification cleanup.
- 32 task-context wakeups and 32 software-pended NVIC IRQ wakeups per run.
  The IRQ observes Handler mode and the pending PendSV bit before returning.
- Equal-priority tick preemption while both tasks verify their TLS values.
- TLS initialization and deletion of a static child task. The child does
  not construct a waiter; deleting tasks with live waiters remains unsupported.

[Logic-analyzer results](results/2026-12-05-logic-analyzer/results.json) record
three simultaneous UART and digital captures of the static-task version.
The [earlier UART-only results](results/2026-12-05/results.json) retain their
original source hashes and used a dynamic child task. Assertion counts include
spin-loop checks and are diagnostic, not a fixed pass criterion.

## HALbord logic-analyzer captures

Close PulseView before using `sigrok-cli`. HALbord's onboard Cypress FX2 uses
the `fx2lafw` driver. The harness duplicates markers across both mux banks:

| Marker | GPIOs driven together | SW2 select low | SW2 select high |
| --- | --- | --- | --- |
| ISR | PA5 and PA8 | D10 (SCK1) | D0 (PWM0) |
| Task | PA7 and PA1 | D11 (COPI1) | D1 (PWM1) |

The supplied HALbord schematic and the
[MicroMod P7 schematic](https://github.com/libhal/libhal-micromod/blob/main/datasheets/stm32f103-schematics/SCH_STM32F103-Micromod_P7.pdf)
establish this routing. The mux selects B1 when low and B2 when high; see the
[SN74CBTLV3257 datasheet](https://www.ti.com/lit/ds/symlink/sn74cbtlv3257.pdf).
On the tested board, SW2's **primary** position produced the low-bank markers.
These four pins are reserved by this test. USART1's PA9/PA10 console remains
on the serial adapter; HALbord's TX1/RX1 nets are USART2 PA2/PA3.

After the first PASS line, the task marker stays high around 32 ISR-marker
edges separated by `vTaskDelay(1)`. This identifies the bank and measures
31 tick-boundary intervals. Later, the task marker pulses after each of the
64 waiter returns, alternating task-context and ISR notifications. Each ISR
raises its marker after the compiler's entry prologue and lowers it before
the exit epilogue. The receiving task raises its marker immediately after
`block_for()` returns, before checking the result.

```sh
python3 -m pip install pyserial numpy
sigrok-cli --driver fx2lafw --show
python3 v2/hardware_test/stm32f103c8/run_logic.py \
  --port <port> --driver fx2lafw:conn=<connection-from-show> \
  --output-directory /tmp/freertos-logic-captures --runs 3
python3 v2/hardware_test/stm32f103c8/analyze_logic.py \
  /tmp/freertos-logic-captures
```

The acquisition script records all 16 channels at 12 MHz for two seconds,
starts recording before resetting the MCU, and saves UART output separately.
Both scripts refuse to overwrite their outputs. Analysis requires a unique
calibration gate, 32 calibration edges, 32 ISR pulses and 64 task pulses,
then matches every ISR to its corresponding task wakeup. It writes per-event
sample positions to CSV and per-run timing summaries to JSON. Open the `.sr`
files directly in PulseView to inspect the original waveforms.

All three runs passed every UART test group. Across the three digital captures:

| Measurement | Count | Minimum (µs) | Median (µs) | Maximum (µs) |
| --- | ---: | ---: | ---: | ---: |
| Tick-boundary marker interval | 93 | 994.50 | 999.17 | 999.50 |
| ISR marker width | 96 | 20.33 | 20.33 | 20.42 |
| ISR entry marker to resumed task marker | 96 | 48.50 | 48.58 | 48.67 |
| ISR exit marker to resumed task marker | 96 | 28.17 | 28.25 | 28.25 |

Sampling resolution is 83.33 ns. The FX2 clock is independent of the MCU but
uncalibrated, so these measurements do not establish traceable absolute clock
accuracy. Tick markers include task scheduling and GPIO-write latency. ISR
measurements include instrumentation; entry-to-task includes notification,
PendSV and waiter return, while exit-to-task also includes the ISR epilogue.
These are measurements of this 8 MHz HSI test image, not worst-case latency
guarantees or isolated PendSV costs.

The IRQ source is NVIC software-pending. These results do not establish
external-peripheral behavior, exception-runtime isolation, C++ TLS destructor
support, cross-core behavior, or other Cortex-M ports. Exception-runtime work
is tracked in [llvm-toolchain#63](https://github.com/libhal/llvm-toolchain/issues/63)
and [libexcept#63](https://github.com/libhal/libexcept/issues/63).
