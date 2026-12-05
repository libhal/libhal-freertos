# STM32F103C8 TLS and waiter validation

Standalone LLVM/Clang hardware test for the libhal v5 FreeRTOS waiter provider.
It targets an STM32F103C8 with 64 KiB flash and 20 KiB RAM, configures the
8 MHz HSI clock, and supplies the application-owned 1 kHz SysTick setup.
It uses USART1 on PA9/PA10 at 115200 baud, 8-N-1. RTS selects BOOT0 and DTR
controls reset on the serial-bootloader board used for the recorded run.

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

## Run over the serial bootloader

Choose the connected board explicitly. The following assumes the RTS/BOOT0 and
DTR/reset wiring above. Replace `<port>` with that board's serial port.

```sh
set -e
python3 -m pip install stm32loader pyserial
stm32loader -p <port> -B -f F1
stm32loader -p <port> -B -f F1 -r -l 65536 -n /tmp/board-original.bin
stm32loader -p <port> -B -f F1 -e -w -v -n \
  v2/hardware_test/stm32f103c8/build/MinSizeRel/hardware_test.bin
python3 v2/hardware_test/stm32f103c8/run_serial.py \
  --port <port> --output-directory /tmp/freertos-hardware-captures --runs 3
```

The serial bootloader can fail to synchronize on the first attempt; retry once.
The capture script resets an already-flashed board, records each run separately,
and fails on a reported assertion, timeout, or missing `RESULT PASS`. It does
not flash firmware or overwrite existing captures.

Restore the original image afterwards and verify its readback:

```sh
stm32loader -p <port> -B -f F1 -e -w -v -n /tmp/board-original.bin
```

Keep board backups and generated binaries local; they are not test results
to commit.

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
- TLS initialization and deletion of a dynamic child task. The child does
  not construct a waiter; deleting tasks with live waiters remains unsupported.

[Recorded results](results/2026-12-05/results.json) and the three UART captures
describe exactly what ran. Assertion counts include spin-loop checks and are
diagnostic, not a fixed pass criterion.

All three captures were produced by the repository version of the harness.
The results JSON records its source and image hashes, package revisions,
section sizes and original-firmware restoration. UART CRLF line endings in the
committed logs are normalized to LF.

The IRQ source is software-pending, not a peripheral input or external signal.
Timing uses the MCU's clock and DWT; there was no independent clock or scope
measurement. These results do not establish exception-runtime isolation,
C++ TLS destructor support, cross-core behavior, or other Cortex-M ports.
The separate [Clang exception-runtime issue](https://github.com/libhal/llvm-toolchain/issues/63)
remains open.
