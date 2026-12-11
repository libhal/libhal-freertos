# Tickless idle hardware results

> [!NOTE]
> Generated and written by **GPT Sol (OpenAI), 2026-12-10**. Maintainer
> authorship or thorough review of this hardware test is not implied.

**PASS:** three UART checks and three 12 MHz logic-analyzer captures for each
configuration, using FreeRTOS 11.3.3 and LLVM 23 on STM32F103C8. All tasks use
static storage; heap-allocation calls are fatal.

| CPU clock (nominal) | Tick width | Runs | Tick ISRs, periodic / tickless | Median long WFI window | Median sub-tick wake |
| --- | --- | --- | --- | --- | --- |
| 8 MHz | 32 bits | 3 PASS | 32 / 1 | 15.908 ms | 250.17 µs |
| 72 MHz | 32 bits | 3 PASS | 32 / 1 | 15.938 ms | 249.33 µs |
| 8 MHz | 16 bits | 3 PASS | 32 / 1 | 15.911 ms | 250.17 µs |
| 72 MHz | 16 bits | 3 PASS | 32 / 1 | 15.938 ms | 249.25 µs |

The ISR comparison uses the same 32-tick deadline with suppression disabled
and enabled. Peripheral-counter checks cover deadlines, bounded sleep, early
ISR wakeups, aborts, indefinite waits, libhal notification/timeout/sleep, and
seeded counter/tick rollover. Analyzer measurements independently confirm the
periodic tick spacing, long WFI windows and eight sub-tick wakeups per run.

![Periodic tick ISR entries followed by tickless sleep](waveform.png)

Blue shows successive hardware-bounded WFI windows. The short processing gap
between them is small at this plot scale; ISR lines mark entry times.

Both CPU clock settings reuse exactly the same kernel archive for a given
tick width. The 16-bit and 32-bit configurations have distinct adapter package
IDs. Each configuration’s `build.json` records package identities, archive and
firmware hashes, and the exact source hashes.

A 73-second UART observation of the 72 MHz / 16-bit build recorded 72
heartbeats, each advancing 1000 ticks, including a natural rollover from
`65019` to `483`. See [the log](72mhz-16bit/sustained.log).

Raw `.sr` captures, UART logs, decoded event CSVs and per-capture measurements
are under each configuration’s `logic/` directory. The [machine-readable
summary](results.json) collects all checks. Instructions are in the
[test README](../../README.md).

This validates ordinary Sleep with APB timers running. STOP/Standby, wake-clock
restoration from those modes, and power consumption were not measured.
