# libhal-freertos v2

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

The libhal v5 waiter provider and cooperative task-exit adapter, supported with
LLVM/Clang. GCC support is deferred. The
[legacy v1 integration](../v1/README.md) is kept separately.

Call `hal::freertos::install_waiter_provider()` before starting the scheduler.
Each task's first call to `hal::current_waiter()` constructs its waiter in
function-local C++ `thread_local` storage, capturing that task's handle once.
Later calls return the same waiter. No task handles, manual waiter construction,
or FreeRTOS TLS pointer slots are required from application code.

Task notification index **1** is reserved for the coalescing wakeup latch.
External code must not consume or overwrite it. Driver notifiers retain a
pointer to the initiating task's waiter, so completion wakes that task even
when another task is running. Tasks using this provider must remain alive
while any notifier could reach their waiter. Use cooperative task exit as
described below when a task needs to finish.

The Conan option `freertos_version` selects the kernel dependency and defaults
to `11.3.3`. Other versions require an available, compatible FreeRTOS package.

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
alignment padding, and ordinary stack use.

## Task exit

Use `hal::freertos::task_entry<worker>` as the FreeRTOS entry point and let
`worker(void*)` return when it finishes:

```cpp
xTaskCreateStatic(hal::freertos::task_entry<worker>, "worker", stack_size,
                  argument, 1, stack, &control);
```

Returning destroys the worker's local objects, then its C++ TLS objects in
reverse construction order, then calls `vTaskDelete(nullptr)`. TLS destructors
run in the exiting task with its TLS selected and scheduling enabled. They may
block or initialize more TLS, but must not throw or delete tasks. Destroy or
detach every notifier source before the task's waiter can disappear; local
`hal::notifier::scope` objects clean up as usual.

Direct `vTaskDelete()` calls bypass C++ cleanup. Ask another task to stop
cooperatively and return from its worker. The wrapper does not provide a join:
keep its stack and control block alive until the idle task has reclaimed them.

The baremetal adapter supplies `__cxa_thread_atexit` for the LLVM runtime.
Linking `libhal::freertos` enables Clang's
`-fc++-static-destructors=thread-local` for consumers. Dependencies containing
nontrivial TLS must also be compiled with destructor registration enabled.
Each nontrivial TLS object allocates one destructor record from the FreeRTOS
heap when constructed; cleanup releases those records. Registration failure
terminates rather than silently omitting a destructor. Native builds use the
host runtime for TLS and test the waiter only.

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

For the Cortex-M3 QEMU task-exit test, install `qemu-system-arm` and add
`-c user.libhal-freertos:run_qemu=True`, `-o 'freertos/*:FREERTOS_HEAP=4'`
and `-o 'freertos/*:configUSE_IDLE_HOOK=True'` to that command. CTest uses
`CROSSCOMPILING_EMULATOR` to run the firmware. It checks local/TLS destruction
order, task isolation, blocking destructors, new TLS constructed during cleanup,
heap recovery, static task-storage reuse after idle reclamation and termination
when destructor registration exhausts the heap.

See the hardware test for its application-owned tick source, reproduction
commands, captured results, and limits. Other boards still need validation.
