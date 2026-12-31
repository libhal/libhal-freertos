# libhal-freertos v2

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

The libhal v5 waiter provider, currently supported with LLVM/Clang. GCC support
is deferred. The [legacy v1 integration](../v1/README.md) is kept separately;
this version does not build its unfinished task/TLS wrapper.

Call `hal::freertos::install_waiter_provider()` before starting the scheduler.
Each task's first call to `hal::current_waiter()` constructs its waiter in
function-local C++ `thread_local` storage, capturing that task's handle once.
Later calls return the same waiter. No task handles, manual waiter construction,
or FreeRTOS TLS pointer slots are required from application code.

Task notification index **1** is reserved for the coalescing wakeup latch.
External code must not consume or overwrite it. Driver notifiers retain a
pointer to the initiating task's waiter, so completion wakes that task even
when another task is running. Tasks using this provider must remain alive
while any notifier could reach their waiter; task deletion remains unsupported.

The Conan option `freertos_version` selects the kernel dependency and defaults
to `11.3.3`. Other versions require an available, compatible FreeRTOS package.

## Printing from tasks

Call `hal::freertos::connect_stdio()` to let every task use `std::printf()` and
the rest of stdio on one serial port:

```cpp
hal::freertos::connect_stdio(resources::console());
```

Use it instead of `hal::cortex_m::connect_stdio()`, whose streams are for one
context at a time. Each task collects its line in its own 64-byte buffer, and a
mutex is held while a line is written out, so lines of up to 64 bytes never mix.
The buffer is thread-local, so it takes 68 bytes of every task's stack. A program
that doesn't call it doesn't link any of this. The
[`stdio` demo](demos/README.md#stdio) shows it.

## Sharing something between tasks

`hal::freertos::mutex` lets one task at a time use something. It implements
`hal::timed_lock`, `hal::pollable_lock` and `hal::basic_lock`, so it works with
every libhal driver that takes a lock. This makes an I2C bus safe to use from
several tasks:

```cpp
static hal::freertos::mutex bus_lock;
static hal::thread_safe_i2c i2c(bus, bus_lock);
```

- A task that waits for the lock sleeps. The task that has the lock runs at the
  waiting task's priority until it unlocks, if that is higher.
- It can be created and used before the scheduler starts, when there is nothing
  to lock out yet. A plain FreeRTOS mutex would leave interrupts masked until the
  scheduler starts.
- Interrupts can't use it. Trying to ends the program with `std::terminate()`.

The [`shared_i2c` demo](demos/README.md#shared_i2c) shows it.

## Alpha packages

Use the v2 alpha line with libhal v5:

```python
self.requires("libhal-freertos/[>=2.0.0-alpha.1 <3, include_prerelease]")
```

Link the CMake target `libhal::freertos` and import the `hal.freertos` module.
Prebuilt packages use LLVM 23 and FreeRTOS 11.3.3, targeting Cortex-M3,
Cortex-M4 and Cortex-M4F in Debug, MinSizeRel and Release configurations.
Other kernel versions or configurations require a source build. Hardware
validation so far covers STM32F103C8 (Cortex-M3).

## C++ TLS prerequisite

The runtime must allocate and initialize a separate C++ TLS block for each task
and switch it with the task context. This provider uses the compiler's native
`thread_local` implementation; it does not install a TLS runtime or use the
legacy emutls shim. FreeRTOS TLS pointer slots alone do not provide C++ TLS.

The kernel must be built with `configUSE_PICOLIBC_TLS=True`; the recipe rejects
baremetal builds without it. The `freertos/11.3.3` package enables this
by default. Clang 23 includes picolibc in its toolchain; no separate runtime
package is required. FreeRTOS initializes each task's
TLS and switches it with the task context; no application TLS shim is required.

Picolibc stores TLS inside each task's stack allocation. Size every stack,
including the idle and timer tasks, for the complete application's TLS image,
alignment padding, and ordinary stack use. Task deletion does not invoke C++
TLS destructors; the waiter provider's task-lifetime restriction still applies.

The [STM32F103C8 hardware test](hardware_test/stm32f103c8/README.md) includes
the recorded on-board TLS and waiter validation results.
Native tests use the host's working TLS runtime, and the cross-built consumer
verifies compilation and linking. The kernel's QEMU test exercises actual
task switches with native C/C++ TLS; it does not validate a particular board.

The shipped Clang 23 libc++abi still stores C++ exception state globally
([tracking issue](https://github.com/libhal/llvm-toolchain/issues/63)).
Picolibc TLS alone does not make exceptions safe across tasks with that runtime;
the kernel's optional exception-isolation test exposes this separate limitation.

Blocking operations require the owning task, a running (not suspended)
scheduler, and task context. Notifications support both task and ISR context;
ISRs must obey FreeRTOS's interrupt-priority rules. Cross-core notification is
not supported by the current single-core Cortex-M package.

Positive timed waits round up and include an extra tick for tick phase, so
they do not finish early. Long waits split into finite chunks; zero/negative
timeouts poll without waiting. Sleep does not consume pending notifications.
Conversion uses `hal::cycles_per()`, including its saturation for extremely
large durations.

## Performance

See the [performance snapshot](../README.md#performance-snapshot) for a short
table of measured TLS, global-variable and waiter-lookup costs on a 72 MHz
STM32F103C8. The [full benchmarks](hardware_test/stm32f103c8/tls_benchmark/README.md)
include build settings, first-use costs, raw captures and reproduction steps.

## Demo

The [v2 STM32F103C8 demo](demos/README.md) uses static FreeRTOS tasks, the
thread-local waiter provider, and libhal timer interrupts. One task sleeps and
blinks while another wakes through an ISR notification. Its platform owns the
scheduler tick setup and uses the ARM MCU interrupt-priority API.
The [v1 demos](../v1/demos) remain with the legacy integration.

## Verification

Native builds use a fake FreeRTOS API and execute behavioral tests against the
real v5 `hal` module. They cannot be packaged or used as a host runtime.

```sh
conan build v2 -pr:h hal/tc/llvm-23 -pr:h hal/os/mac_arm --build=missing
```

The baremetal build uses the real kernel headers and archives:

```sh
conan build v2 -pr:h hal/tc/llvm-23 -pr:h hal/bare/cortex-m3 \
  -s:h build_type=MinSizeRel --build=missing
```

See the hardware test for its application-owned tick source, reproduction
commands, captured results, and limits. Other boards still need validation.
