# STM32F103C8 native TLS benchmark

Native TLS is inexpensive to reuse on this Cortex-M3. In both measured builds,
TLS and global variables have the same per-operation cost inside optimized
batches. An isolated accessor that resolves TLS on every call costs 15 cycles
more than the equivalent global accessor. At nominal 8 MHz that difference is
1.875 µs. A cached TLS pointer performs like the stack-backed pointer.

These are measurements with LLVM 23.1.0 and picolibc on the STM32F103C8,
using FreeRTOS 10.6.0 and the libhal v5 waiter provider. They describe these
specific binaries and compiler settings.

## Method

The separate `tls_benchmark` executable uses two static benchmark tasks and a
static idle task. Each task runs the suite with different TLS values. It checks
every checksum, verifies distinct task waiters and checks the first task's TLS
again after the second task finishes.

The CPU runs from nominal 8 MHz HSI, with zero flash wait states and prefetch
disabled. DWT `CYCCNT` measures cycles. PRIMASK is saved, interrupts are masked
around each timed window, and PRIMASK is restored before checks or UART output.
Timing windows can exceed a tick, so scheduler ticks can coalesce. This measures
uninterrupted access, not scheduling latency or context-switch overhead.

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
instruction timing. An empty timer window measures 6 cycles in both builds;
it is reported separately rather than blindly subtracted from every sample.
Benchmark translation units disable LTO to keep accessors opaque to the
caller; dependencies retain their packaged compilation settings.

## Recorded results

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

The bootloader can require one synchronization retry. Analysis rejects wrong
build headers, missing/duplicate samples, incorrect checksums, non-distinct
waiters and incomplete runs; it writes `raw.csv` and `summary.json` only after
validating all three captures. Both capture and analysis refuse to overwrite
existing outputs. Use a fresh output directory when repeating a run.

With the build's Conan environment active, inspect the corresponding ELF with:

```sh
llvm-objdump --disassemble --demangle <build-directory>/tls_benchmark
llvm-nm --print-size --defined-only --demangle <build-directory>/tls_benchmark
llvm-size -A <build-directory>/tls_benchmark
```
