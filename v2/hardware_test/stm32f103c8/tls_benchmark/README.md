# STM32F103C8 native TLS benchmark

At the STM32F103C8's maximum 72 MHz, the measured isolated TLS accessor costs
52 cycles, including the benchmark loop and call overhead. Its premium over
globals is 26–27 cycles, or about 361–375 ns. The initialized waiter lookup
costs 105–128 cycles, or about 1.46–1.78 µs. Optimized batches resolve the TLS
address once before their load/store loops. A cached TLS pointer performs like
the stack-backed pointer.

These are measurements with LLVM 23.1.0 and picolibc on the STM32F103C8,
using FreeRTOS 10.6.0 and the libhal v5 waiter provider. They describe these
specific binaries and compiler settings.

## Method

The separate `tls_benchmark` executable uses two static benchmark tasks and a
static idle task. Each task runs the suite with different TLS values. It checks
every checksum, verifies distinct task waiters and checks the first task's TLS
again after the second task finishes.

The executable uses the MicroMod's 8 MHz external resonator and PLL x9 for
72 MHz SYSCLK/HCLK. Flash uses two wait states and prefetch, APB1 runs at
36 MHz, APB2 at 72 MHz, and the ADC divider selects 12 MHz. These settings
follow [RM0008 Rev 21, 3.3.3 and 7.3](https://www.st.com/resource/en/reference_manual/rm0008-.pdf).
Oscillator/PLL waits have bounded timeouts. UART starts on HSI for clock-startup
failure reporting, then switches to the 72 MHz baud divider. SysTick uses
71,999 as its reload for 1 kHz. Each run checks and records RCC, flash, UART and
SysTick registers, and analysis validates that snapshot before accepting data.

DWT `CYCCNT` measures cycles. PRIMASK is saved, interrupts are masked around
each timed window, and PRIMASK is restored before checks or UART output.
The earlier 8 MHz HSI runs used zero flash wait states and disabled prefetch;
their longer timing windows can exceed a tick, so scheduler ticks can coalesce.
This measures uninterrupted access, not scheduling latency or context switches.

Two access patterns distinguish lookup cost from reuse:

- **Calls:** one indirect call per operation to a `noinline` accessor in a
  separate translation unit. TLS accessors resolve the thread pointer on each
  call. The same loop calls the register, global and pointer controls.
- **Batch:** one call runs a loop over the storage directly. The compiler can
  resolve TLS before the loop and unroll the loop. Resolving a cached TLS pointer
  happens outside the timed window; its rows measure using that pointer.

Memory accesses use volatile 32-bit integers so reads and stores actually
happen. Ordinary nonvolatile locals can stay in registers or disappear
entirely. The register control uses a compiler-only assembly barrier to retain
its loop; that barrier also inhibits optimizations such as unrolling, so its
batch cost is not a baseline to subtract from other batch costs.

`function_tls` has constant initialization. `guarded_tls` has a runtime
initializer and a per-task first-use guard. First-use guarded TLS and
`current_waiter()` calls are recorded separately before the steady-state tests.
The first-use measurements occur in already-created tasks: they do not include
task creation or initialization of the task's TLS block.

Three resets per build each produce five samples at both 64 and 256 operations
in each of two tasks. Each reported slope therefore has 30 paired observations:

```text
cycles per operation = (cycles for 256 operations - cycles for 64 operations)
                      / 192
```

This removes fixed measurement overhead while retaining loop overhead and,
for calls, the indirect call/return cost. It is not an isolated load/store
instruction timing. At 72 MHz, the empty timer window measures 6 cycles in
MinSizeRel and 6–9 cycles (median 7) in Release. It is reported separately rather
than blindly subtracted from every sample.
Benchmark translation units disable LTO to keep accessors opaque to the
caller; dependencies retain their packaged compilation settings.

## Measured 72 MHz results

Three resets per build passed every checksum and TLS isolation check. All 30
paired observations per row have the same slope; the summaries retain the
raw totals and min/median/max. Values below include loop overhead.

| Storage / operation | MinSizeRel calls (`-Os`) | MinSizeRel batch | Release calls (`-O3`) | Release batch |
| --- | ---: | ---: | ---: | ---: |
| Register control | 22 | 6 | 22 | 7 |
| Global read | 25 | 9 | 26 | 4.25 |
| Function-local static read | 26 | 9 | 25 | 4 |
| Stack-backed pointer read | 22 | 9 | 22 | 4 |
| TLS read | 52 | 8 | 52 | 4 |
| Function-local constant-initialized TLS read | 52 | 8 | 52 | 4.25 |
| Cached TLS pointer read | 22 | 9 | 22 | 4 |
| Function-local guarded TLS read, initialized | 81 | 11 | 81 | 4 |
| `hal::current_waiter()`, initialized | 128 | — | 105 | — |
| Global increment | 27 | 12 | 27 | 8 |
| Stack-backed pointer increment | 25 | 12 | 25 | 7.25 |
| TLS increment | 56 | 12 | 56 | 7.5 |
| Guarded TLS increment, initialized | 87 | 14 | 87 | 7 |

First-use raw windows, including timer, loop and call overhead:

| First call | MinSizeRel cycles | Release cycles | Observations per build |
| --- | ---: | ---: | ---: |
| Guarded TLS with runtime seed initializer | 132 | 122 | 6 |
| `hal::current_waiter()` | 214 | 191 | 6 |

The [72 MHz MinSizeRel](results/2026-12-05-72MHz/MinSizeRel/summary.json) and
[72 MHz Release](results/2026-12-05-72MHz/Release/summary.json) results include
clock register snapshots. Their adjacent files contain UART captures, decoded
CSVs, disassembly, source/image hashes, package references and code sizes.
Both use exactly the same dependency package binaries as their 8 MHz baselines;
the FreeRTOS package does not need a CPU-clock rebuild.

Measured elapsed-time comparison, using the configured nominal CPU clocks:

| Operation | 8 MHz MinSizeRel / Release | 72 MHz MinSizeRel / Release |
| --- | ---: | ---: |
| Extra isolated TLS read cost over global | 1.875 / 1.875 µs | 0.375 / 0.361 µs |
| Isolated TLS read, including loop/call | 3.875 / 3.875 µs | 0.722 / 0.722 µs |
| Initialized waiter lookup, including loop/call | 9.000 / 8.250 µs | 1.778 / 1.458 µs |

The 8 MHz cycle counts do not scale unchanged to 72 MHz: flash latency,
prefetch and code placement affect timing. Identical batch loop instructions
occur at different flash addresses and measure differently, consistent with
instruction-fetch alignment effects. The small TLS/global batch differences
are not evidence that a TLS memory load is intrinsically faster than a global
load. Code layout is part of each recorded binary.

### Other-clock estimates

Only the STM32F103C8 rows were measured. The other rows below hold the measured
**72 MHz Release** cycle counts constant and change only the clock frequency.
They are estimates, not measurements or guaranteed performance on those cores.

| Example processor / CPU clock | Extra TLS read (26 cycles) | TLS read (52 cycles) | Waiter lookup (105 cycles) |
| --- | ---: | ---: | ---: |
| STM32F103C8, 72 MHz — measured cycles | 361 ns | 722 ns | 1,458 ns |
| [STM32F407, 168 MHz](https://www.st.com/en/microcontrollers-microprocessors/stm32f407vg.html) — scaled | 155 ns | 310 ns | 625 ns |
| [STM32F746, 216 MHz](https://www.st.com/en/microcontrollers-microprocessors/stm32f746ng.html) — scaled | 120 ns | 241 ns | 486 ns |
| [STM32H743, 480 MHz](https://www.st.com/en/microcontrollers-microprocessors/stm32h743zi.html) — scaled | 54 ns | 108 ns | 219 ns |

Conversions use `nanoseconds = cycles × 1000 / MHz`. Different cores, memory
systems, compiler output and TLS models can change the cycle counts.

## Earlier 8 MHz baseline

Median cycle slopes below include the loop. For each row, all 30 paired
observations were identical; raw totals and min/median/max remain in the
recorded summaries.

| Storage / operation | MinSizeRel calls (`-Os`) | MinSizeRel batch | Release calls (`-O3`) | Release batch |
| --- | ---: | ---: | ---: | ---: |
| Register control | 12 | 4 | 12 | 4 |
| Global read | 16 | 6 | 16 | 3.5 |
| Function-local static read | 16 | 6 | 16 | 3.5 |
| Stack-backed pointer read | 13 | 6 | 13 | 3.5 |
| TLS read | 31 | 6 | 31 | 3.5 |
| Function-local constant-initialized TLS read | 31 | 6 | 31 | 3.5 |
| Cached TLS pointer read | 13 | 6 | 13 | 3.5 |
| Function-local guarded TLS read, initialized | 48 | 9 | 48 | 3.5 |
| `hal::current_waiter()`, initialized | 72 | — | 66 | — |
| Global increment | 18 | 8 | 18 | 6.5 |
| Stack-backed pointer increment | 16 | 8 | 16 | 6.5 |
| TLS increment | 35 | 8 | 35 | 6.5 |
| Guarded TLS increment, initialized | 51 | 11 | 51 | 6.5 |

The TLS batch setup still costs something: raw read batches cost 14 additional
cycles versus globals with `-Os`, or 11 with `-O3`, at either loop length.
That fixed cost disappears from the slope because it is paid once per batch.
At nominal 8 MHz, the 3.5-cycle Release read slope corresponds to 437.5 ns per
operation including loop overhead; this is an amortized average, not the
latency of a single instruction.

First-use raw windows, including timer, loop and call overhead:

| First call | MinSizeRel cycles | Release cycles | Observations per build |
| --- | ---: | ---: | ---: |
| Guarded TLS with runtime seed initializer | 85 | 79 | 6 |
| `hal::current_waiter()` | 131 | 123 | 6 |

The [MinSizeRel](results/2026-12-05/MinSizeRel/summary.json) and
[Release](results/2026-12-05/Release/summary.json) summaries link to evidence
through their adjacent files: UART logs, decoded `raw.csv`, `build.json` with
source/image hashes, dependency package revisions, section and function sizes,
and `access-disassembly.txt` extracted from the measured ELF.
These files retain the original 8 MHz measurements from commit `9c27e967`.
Pass `--cpu-mhz 8` to analyze those historical UART captures; rebuilding that
image requires its recorded source commit. The current executable runs at 72 MHz.

## What the assembly shows

`__aeabi_read_tp` performs two loads and a return, obtaining picolibc's current
thread pointer from `__tls`. A plain TLS scalar accessor calls it and loads at
a fixed offset. The global scalar accessor is 12 bytes; the TLS scalar accessor
is 16 bytes, plus the shared runtime resolver. These accessor sizes are the
same in both builds. The resolver's assembly symbol does not declare a size.

For batch reads, both builds move the TLS lookup before the loop. Global and
TLS loops perform ordinary loads from an already-computed address. Release
unrolls these loops and hoists the guarded TLS initialization check out of the
steady-state loop as well. MinSizeRel retains a per-iteration guard check for
guarded TLS. The global/TLS batch functions are 30/40 bytes with `-Os` and
108/116 bytes with `-O3`.

`current_waiter()` includes the installed provider and initialized waiter
lookup, so its cost describes that public API rather than a plain TLS load.
The measurements do not establish performance for other cores, compilers,
clock/flash settings, interrupt workloads, atomic accesses or other TLS models.
No logic-analyzer capture is used in this cycle-counter benchmark; nanosecond
conversions use the nominal MCU clock.

## Reproduce

From the repository root, use the LLVM/picolibc setup described in the
[hardware-test instructions](../README.md). Build and repeat for `Release`:

```sh
conan build v2/hardware_test/stm32f103c8 --build=missing \
  -pr:a hal/tc/llvm-23 -pr:h hal/mcu/stm32f103c8 \
  -s:h build_type=MinSizeRel \
  -o:b "llvm-toolchain/*:use_semihosting=False"
```

Select the intended STM32F103C8 serial adapter explicitly. This assumes the
same RTS/BOOT0 and DTR/reset wiring as the hardware test:

```sh
set -e
stm32loader -p <port> -B -f F1
stm32loader -p <port> -B -f F1 -e -w -v -n \
  v2/hardware_test/stm32f103c8/build/MinSizeRel/tls_benchmark.bin
python3 -B v2/hardware_test/stm32f103c8/run_serial.py \
  --port <port> --output-directory /tmp/tls-MinSizeRel --runs 3 --timeout 30
python3 -B v2/hardware_test/stm32f103c8/tls_benchmark/analyze.py \
  /tmp/tls-MinSizeRel --build-type MinSizeRel
```

The bootloader can require one synchronization retry. Analysis defaults to the
72 MHz clock profile and rejects wrong clock snapshots or build headers,
missing/duplicate samples, incorrect checksums, non-distinct
waiters and incomplete runs; it writes `raw.csv` and `summary.json` only after
validating all three captures. Both capture and analysis refuse to overwrite
existing outputs. Use a fresh output directory when repeating a run.

With the build's Conan environment active, inspect the corresponding ELF with:

```sh
llvm-objdump --disassemble --demangle <build-directory>/tls_benchmark
llvm-nm --print-size --defined-only --demangle <build-directory>/tls_benchmark
llvm-size -A <build-directory>/tls_benchmark
```
