# STM32F103C8 tickless idle validation

> [!NOTE]
> Generated and written by **GPT Sol (OpenAI), 2026-12-10**. Maintainer
> authorship or thorough review of this hardware test is not implied.

Exercises FreeRTOS 11.3.3 custom tickless mode with the v2 waiter provider.
TIM2/TIM3 form an independent 1 MHz counter; TIM4 supplies scheduler ticks
and bounded sleep wakeups. SysTick supplies early ISR notifications.
All tasks use static storage. Heap-allocation calls fail the test.

The checks cover periodic/tickless deadlines, timer limits, partial ticks,
aborted sleep, indefinite waits, libhal ISR notifications, timeout/sleep
durations, and seeded hardware-counter/kernel-tick rollover. A one-second
startup window precedes the measurements.

## What this validates

The question is whether suppressing periodic scheduler ticks preserves
deadlines, early wakeups and elapsed-tick accounting. The same 32-tick wait
runs with suppression disabled and enabled. Firmware checks compare kernel
ticks with an independent peripheral counter; the analyzer observes GPIO
markers around scheduler tick ISRs and `WFI`.

This fixture supplies a custom STM32 register implementation. It validates
that implementation together with the kernel package and v2 waiter adapter.
It does not exercise libhal-arm-mcu's timer drivers or install a reusable
tickless driver. There is one worker task plus the idle task.

## Application integration

Enable the kernel package's `configUSE_TICKLESS_IDLE=True` option, which
selects custom mode 2. The application supplies `vPortSetupTimerInterrupt()`
and `vPortSuppressTicksAndSleep()`. Together they must:

1. Configure a scheduler tick source and an elapsed-time clock that keeps
   counting in the chosen sleep mode, using runtime clock frequencies.
2. Protect sleep entry, check `eTaskConfirmSleepModeStatus()`, and abort if
   work or a scheduler tick is already pending.
3. Bound and program the next timer wake, then enter `WFI`. Any eligible
   interrupt can end the wait early.
4. Account elapsed whole ticks with `vTaskStepTick()`, preserve fractional
   tick phase, and arrange normal delivery of the deadline tick without
   losing or duplicating an interrupt. FreeRTOS suspends and resumes the
   scheduler around the hook.

See [FreeRTOS's custom tickless guidance](https://www.freertos.org/Documentation/02-Kernel/02-Kernel-features/07-Lower-power-support).
Reusable ARM MCU timer support and FreeRTOS adapter glue are tracked in
[libhal-arm-mcu#310](https://github.com/libhal/libhal-arm-mcu/issues/310).
Applications would still select timer resources and sleep policy; deeper
sleep modes also need platform-specific clock/peripheral handling.

## Build and capture

From this repository's root, using a kernel recipe supporting custom tickless
mode:

```sh
conan create v2 --version=2.0.0-tickless-hardware --build=missing \
  -pr:h hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 \
  -o 'freertos/*:configUSE_TICKLESS_IDLE=True'
conan build v2/hardware_test/stm32f103c8/tickless --build=missing \
  -pr:h hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8
```

The image is `build/8mhz-32bit/MinSizeRel/tickless_hardware.bin` under this
directory. Use `-o clock_mhz=72` or `-o tick_bits=16` on the fixture build for
the other configurations; missing matching dependencies are built from source.

Flash and verify the image using the [board's serial procedure](../README.md#run-over-the-serial-bootloader).
With PulseView closed, capture using the existing runner:

Analysis requires NumPy; regenerating the plot also requires Matplotlib.

```sh
python3 -B v2/hardware_test/stm32f103c8/run_logic.py \
  --port <port> --runs 3 --duration-ms 3000 --output-directory <captures>
python3 -B v2/hardware_test/stm32f103c8/tickless/analyze.py <captures>/*.sr
```

The HALbord primary mux position routes the tick ISR marker to **D10** and
the `WFI` window marker to **D11**. Both are duplicated onto the alternate
bank's pins; the analyzer identifies the selected bank from the waveform.
The sleep marker includes GPIO/barrier overhead around `WFI`.

## Results

See the [recorded runs](results/2026-12-10/README.md) for measurements, raw
captures, firmware hashes and exact dependency identities.

This validates ordinary Cortex-M Sleep with APB timers running. STOP/Standby,
wake-clock restoration from those modes, and power consumption are untested.
