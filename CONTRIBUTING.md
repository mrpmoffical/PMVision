# Contributing to PMVision

## Ground rules

- **No third-party dependencies.** Only the C++20 standard library and
  operating-system APIs (Media Foundation, V4L2, POSIX, Win32). This includes
  test and benchmark code.
- **Zero warnings.** The code must build with `-Wall -Wextra -Wpedantic`
  (and the rest of `cmake/PmvisionCompilerOptions.cmake`) under GCC and Clang
  with `PMVISION_WARNINGS_AS_ERRORS=ON`.
- **Sanitizer-clean.** ASan + UBSan and TSan runs must pass.
- **No heap allocation on the frame path.** Per-frame memory comes from the
  stage arenas. `tests/alloc_counter.*` checks this; keep that test passing.
- **SIMD must match scalar bit for bit.** Every AVX2/NEON kernel needs a
  scalar reference and a test comparing the two (`tests/test_simd.cpp`).
- **No TODO/FIXME markers** in committed code. Finish the work or open an
  issue.
- **Interfaces first.** New components implement an existing interface or
  add one; the pipeline depends on interfaces, not concrete classes.
- **Measured claims only.** Performance changes come with before/after
  numbers from `benchmarks/`, including the machine and thread count.

## Build and test

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
```

Before opening a pull request, also run:

```bash
# Address + undefined behaviour sanitizers
cmake -S . -B build-asan -G Ninja -DCMAKE_BUILD_TYPE=Debug "-DPMVISION_SANITIZER=address;undefined"
cmake --build build-asan && ctest --test-dir build-asan

# Thread sanitizer
cmake -S . -B build-tsan -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPMVISION_SANITIZER=thread
cmake --build build-tsan && ctest --test-dir build-tsan

# Scalar-only build
cmake -S . -B build-nosimd -G Ninja -DPMVISION_ENABLE_SIMD=OFF
cmake --build build-nosimd && ctest --test-dir build-nosimd
```

On kernels with high `vm.mmap_rnd_bits` (Ubuntu 24.04 and newer) the
sanitizers may fail at start-up; `sudo sysctl vm.mmap_rnd_bits=28` fixes it.

Changes to NEON code: build with `cmake/toolchains/aarch64-linux-gnu.cmake`
and run the tests under qemu (see README).

The CI workflow (`.github/workflows/ci.yml`) runs all of the above plus
Clang, a shared build, AArch64 under qemu, MinGW cross and MSYS2 on Windows.

## Code style

- C++20, `CXX_EXTENSIONS OFF`. Namespace `pmvision`.
- Types `PascalCase`, functions and variables `camelCase`, constants
  `kPascalCase`, members end with `_`.
- Public headers under `include/pmvision/` must compile on their own
  (`pmvision_header_check`).
- Every new file starts with the SPDX header:

  ```cpp
  // SPDX-FileCopyrightText: 2026 Poyraz
  // SPDX-License-Identifier: Apache-2.0
  ```

## Tests

- New behaviour needs a test in `tests/`. The project uses its own minimal
  framework (`tests/test_framework.hpp`).
- Robustness numbers in `tests/test_robustness.cpp` are pinned. If a change
  moves them, update the table in README and `docs/USAGE.md` §5 in the same
  commit, and explain why.
- Generated files (`src/decoding/charset_tables.cpp`,
  `tests/golden_symbols.inc`) are not edited by hand; change the generator in
  `tools/` and regenerate.

## Commits and pull requests

- One logical change per commit; imperative subject line ("Add ...",
  "Fix ...").
- Add an entry under `[Unreleased]` in `CHANGELOG.md`.
- Documentation under `docs/` is in Turkish; README, CHANGELOG and this file
  are in English. Update both when behaviour visible to users changes.

## License

By submitting a contribution you agree that it is licensed under the
Apache License 2.0 (see `LICENSE`, section 5).
