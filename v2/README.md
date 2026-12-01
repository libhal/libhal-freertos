# libhal-freertos v2

The libhal v5 waiter provider. The repository root remains the legacy v1
implementation; this version does not build its unfinished task/TLS wrapper.

Construct one `hal::freertos::task_waiter` in permanent storage per FreeRTOS task,
passing that task's non-null `TaskHandle_t`. Register it before the task starts,
or construct it from that task's own entry point. Call
`hal::freertos::install_waiter_provider()` before starting the scheduler.
Then `hal::current_waiter()`, `hal::sleep_for()`, and driver notifiers select
the running task automatically.

Task notification index **1** and TLS pointer index **0** are reserved. The
provider uses neither C++ `thread_local` nor the unfinished emutls shim. This
FreeRTOS pointer slot is independent of picolibc's C-runtime TLS mechanism.
External code must not consume or overwrite the reserved slots. Tasks and
their waiters must outlive every notifier that can reach them; task deletion
and waiter unregistration are outside this initial implementation.

Blocking operations require the owning task, a running (not suspended)
scheduler, and task context. Notifications support both task and ISR context;
ISRs must obey FreeRTOS's interrupt-priority rules. Cross-core notification is
not supported by the current single-core Cortex-M package.

Positive timed waits round up and include an extra tick for tick phase, so
they do not finish early. Long waits split into finite chunks; zero/negative
timeouts poll without waiting. Sleep does not consume pending notifications.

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

Hardware verification with an application-owned tick source remains necessary.
