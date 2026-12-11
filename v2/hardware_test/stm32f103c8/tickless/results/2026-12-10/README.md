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

## Reading the waveform

This is the **72 MHz / 32-bit tick, run 1** capture. It compares regular
ticking with the first finite tickless wait, using separate time origins
so the behavior is easy to compare. The firmware's UART checks establish
the complete wait durations; the plotted periodic section is an excerpt.

![Periodic scheduler tick entries, two bounded tickless WFI windows, and a zoom of their processing gap](waveform.png)

- **A — Periodic:** 32 consecutive red lines show scheduler tick ISR
  entries, spaced about 1 ms apart. Line height has no timing meaning;
  these are entry events, not ISR duration bars.
- **B — Tickless:** time zero is the first sleep-marker rising edge.
  Blue means D11 is high around `DSB; WFI; ISB`; red marks the D10 rising
  edge at entry to the scheduler tick ISR. The worker's 32-tick wait uses
  two roughly 16 ms sleep windows because the fixture caps each sleep at
  16 ticks. The intermediate timer wake is accounted with `vTaskStepTick()`;
  it does not execute a scheduler tick ISR. The red line at the end is the
  deadline tick ISR.
- **C — Zoom:** the roughly 10 µs low interval between those windows is
  awake processing: account elapsed time and rearm the timer before
  sleeping again. Its horizontal scale is microseconds, while A/B use
  milliseconds. This gap was too small to distinguish in the overview.

The result is **one scheduler tick ISR, with two timer wakeups**, for this
tickless wait. GPIO/barrier overhead is included in the blue windows, so
they approximate time around WFI rather than measure exact CPU sleep time.
They do not measure power, task wake latency, or ISR duration. The sub-tick
wakeups in the results table belong to a later test and are not plotted here.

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
