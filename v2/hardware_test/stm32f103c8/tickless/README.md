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
