# libhal-freertos v1 (legacy)

This directory contains the libhal v4 integration, including its headers,
sources, Conan recipe, demos and consumer test package. Its task/TLS wrapper
is unfinished. Use the [v2 integration](../v2/README.md) for the libhal v5
waiter provider and native picolibc TLS.

Use `v1` as the recipe directory for `conan build` and `conan create`, and
`v1/demos` for demo builds. The package name remains `libhal-freertos`, the
CMake target remains `libhal::freertos`, and public includes remain under
`libhal-freertos/`.

The recipe uses the legacy `libhal-bootstrap` build integration and its
compatible dependency versions. The existing legacy CI/deploy workflows
target this directory. The shared [license](../LICENSE) and
[modification notice](../MODIFICATIONS) remain at the repository root.
