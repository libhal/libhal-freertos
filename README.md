# libhal-freertos

> [!NOTE]
> **AI authorship:** The hardware test suites, benchmarks, and accompanying
> analysis were generated and written by **GPT Sol (OpenAI)**, with later
> contributions from other AI agents. The maintainer did not author these
> materials and has not thoroughly reviewed the analysis.
>
> **Notice added: 2026-12-09.** Original test and capture dates are unchanged.

[![✅ Checks](https://github.com/libhal/libhal-freertos/actions/workflows/v2-demos.yml/badge.svg)](https://github.com/libhal/libhal-freertos/actions/workflows/v2-demos.yml)
[![GitHub stars](https://img.shields.io/github/stars/libhal/libhal-freertos.svg)](https://github.com/libhal/libhal-freertos/stargazers)
[![GitHub forks](https://img.shields.io/github/forks/libhal/libhal-freertos.svg)](https://github.com/libhal/libhal-freertos/network)
[![GitHub issues](https://img.shields.io/github/issues/libhal/libhal-freertos.svg)](https://github.com/libhal/libhal-freertos/issues)

FreeRTOS utilities for developers using libhal.

The libhal v5 waiter integration is developed under [`v2/`](v2/README.md).
The legacy libhal v4 integration is kept under [`v1/`](v1/README.md).

> [!NOTE]
> `libhal-freertos` is versioned independently of the FreeRTOS kernel.
> The kernel is supplied by the [`freertos` Conan package](https://github.com/libhal/freertos).
>
> In v2, the `freertos_version` Conan option selects the kernel release.
> Choose a release available from that package and compatible with this
> integration. See the [v2 documentation](v2/README.md) for the default version
> and runtime requirements.

## TLS support

The [v2 integration](v2/README.md) supports native C/C++ `thread_local` storage
with LLVM/Clang and picolibc. See its [TLS setup and task-lifetime requirements](v2/README.md#c-tls-prerequisite).

## Performance snapshot

Measured on an **STM32F103C8 at 72 MHz**, using LLVM 23.1.0, Release (`-O3`),
picolibc and FreeRTOS 10.6.0. Rounded times come from the logic-analyzer
cross-check of isolated accessor calls:

| Operation | Approximate time per call |
| --- | ---: |
| Read a global variable | 0.36 µs |
| Read a `thread_local` variable, resolving TLS each call | 0.72 µs |
| Read through a previously obtained TLS pointer | 0.30 µs |
| Increment a global variable (read/modify/write) | 0.40 µs |
| Increment a `thread_local` variable (read/modify/write) | 0.78 µs |
| Get an already-initialized `hal::current_waiter()` | 1.43 µs |

These include accessor-call and loop overhead. The TLS read's additional
lookup costs about **0.36 µs** here; reusing its address avoids that repeated
lookup. Blocking, waking a task and context switching are separate operations
and are not included in this table.

These are examples for this chip and build. See the
[full benchmarks and captures](v2/hardware_test/stm32f103c8/tls_benchmark/README.md)
for first-use costs, optimized loops, other build settings and reproduction.

## Contributing

See [`CONTRIBUTING.md`](CONTRIBUTING.md) for details.

## License

Apache 2.0; see [`LICENSE`](LICENSE) for details.
