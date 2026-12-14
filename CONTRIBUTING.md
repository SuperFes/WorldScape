# Contributing

## Building

Needs CMake 3.28+, Ninja, and Clang 20+ (primary) or GCC 14+. Dependencies are pinned and fetched by
[CPM.cmake](https://github.com/cpm-cmake/CPM.cmake) into `.cache/cpm`; `-DWS_USE_SYSTEM_PACKAGES=ON`
prefers installed packages.

```sh
cmake --workflow --preset debug                 # configure, build, test
cmake --preset asan && cmake --build --preset asan && ctest --preset asan
```

| Preset | Purpose |
| --- | --- |
| `debug` | Day-to-day development (Clang) |
| `release` | Optimised with debug info |
| `gcc` | Debug with GCC, warnings as errors |
| `asan` | Address and undefined-behaviour sanitizers |
| `tsan` | Thread sanitizer |
| `ci` | Release, warnings as errors |

Build presets use 4 jobs. Run with `build/debug/apps/worldscape/worldscape [--config <file>] [--report]`;
runtime output (logs, crash dumps, reports) goes under `var/`.

## Layout

Libraries live in `libs/<name>/` with `include/ws/<name>/`, `src/` and `tests/`, declared with
`ws_add_library()` and `ws_add_tests()`. Executables in `apps/` keep their logic in a tested library
and have a thin `main.cpp`.

Third-party C libraries are reached only through their wrapper library (`libs/zstd`, `libs/sqlite`),
which links the `ws_ext_*` target privately and exposes safe types. Pinned versions live in
`cmake/WsDependencies.cmake`; `WS_USE_SYSTEM_PACKAGES=ON` uses installed copies instead.

## Code rules

- **C++23, memory-safe subset.** No owning raw pointers, `new`/`delete`, pointer arithmetic, C arrays
  or C-style casts. The hardened standard library is on in every build, and Clang rejects unsafe
  buffer use (`-Werror=unsafe-buffer-usage`). The only exception is code that wraps a C API or raw
  memory: bracket the smallest possible region with `WS_UNSAFE_BUFFER_BEGIN`/`WS_UNSAFE_BUFFER_END`
  and expose only safe types from it. `grep WS_UNSAFE_BUFFER` lists every such place.
- **Ownership.** Values, `unique_ptr`, `shared_ptr` and RAII handles own; references and nullable
  pointers only observe. Views (`span`, `string_view`) are parameters, not stored members.
- **Errors are values.** Fallible functions return `ws::Result<T>` / `ws::Status`. Config lookups
  fail on wrong types rather than falling back.
- **Checked integers.** Sizes, offsets and spatial keys use `ws::checked_*`.
- **Static dispatch by default.** Virtual interfaces only where the set is open at runtime (modules,
  log sinks) and never per element in a hot loop.
- **Determinism.** Generation must give identical bits on every platform and compiler:
  - `-ffp-contract=off` everywhere; never fast-math.
  - Transcendentals come from `ws::dmath` (`sin`, `exp`, `log`...), never `<cmath>`; `sqrt`,
    `floor`, `round` and the basic operators are exact and fine.
  - Randomness comes from `ws::dmath::hash` (position-keyed) or `ws::dmath::Rng`, never the
    standard distributions, whose results are implementation-defined.
  - Draw from an `Rng` once per statement: argument and operand evaluation order is unspecified,
    and GCC and Clang really do differ.
  - Each deterministic library pins a golden hash of its outputs; a change to it changes worlds.
- **Assertions take one named condition.** `WS_ASSERT(octaves_ok, ...)` rather than a compound
  expression, which clang-tidy flags inside the macro.
- **Tests for everything**, landed in small steps that each build and pass. Take an expected value
  out of an optional or a `Result` with `ws::testing::unwrap`, not `*` after `REQUIRE`: clang-tidy
  cannot see through `REQUIRE`. Including it also makes a failed check on a `Result` print the
  error. Tests that need files use `ws::testing::TempDir`.
- **Untrusted bytes are decoded defensively.** Anything read from disk or the network is
  length-checked through `ws::ByteReader`, checksummed, and rejected as `Corrupt`, `Unsupported` or
  `Parse` rather than asserted on.
- **Spatial values are integers.** Positions are `ws::spatial::WorldPos` (2^-16 m units); octree
  cells are `CellKey`s interpreted through their `OctreeFrame`. Floats appear only relative to a
  nearby origin.
- **Comments say why, not what.**

## Naming

| Kind | Style | Example |
| --- | --- | --- |
| Namespaces, functions, variables | `lower_case` | `ws::log::set_thread_name()` |
| Types, enums, enum values, concepts, template parameters | `CamelCase` | `ModuleHost`, `Level::Warn` |
| Private and protected members | `lower_case_` | `channel_` |
| Macros | `WS_UPPER_CASE` | `WS_ASSERT` |

`.clang-format` and `.clang-tidy` are the authority.

## Commits

Short, imperative, conventional: `feat(core): ...`, `fix(engine): ...`, `build: ...`, `test: ...`.
