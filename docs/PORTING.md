# Porting MuJoCo 4.1.0 to QNX 8.0

This is what it took to build [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1.0, Google
DeepMind's physics engine, for QNX SDP 8.0, and why each choice was made. The port itself lives in
[`ports/mujoco/`](../ports/mujoco) in the format of
[qnx-ports/build-files](https://github.com/qnx-ports/build-files), and it is offered there as
`ports/mujoco/` in [qnx-ports/build-files#389](https://github.com/qnx-ports/build-files/pull/389).

**Status legend:** ✅ verified (where and how is stated), ⏳ not done yet. Full results:
[`TEST_RESULTS.md`](TEST_RESULTS.md).

## At a glance

| Item | Choice | Status |
|---|---|---|
| Upstream source | MuJoCo 4.1.0 tag, fetched by URL (not a fork) | ✅ |
| Language | C11 and **C++20**, libc++ (SDP 8.0's GCC 12 toolchain) | ✅ builds with SDP 8.0 (`ntox86_64-gcc` 12.2.0) |
| Source changes | **Four small patches**, three of them QNX-only: [`0001`](../ports/mujoco/patches/0001-xml-no-per-thread-locale-on-qnx.patch) XML locale; [`0002`](../ports/mujoco/patches/0002-cmake-opengl-only-with-simulate.patch) CMake package config; [`0003`](../ports/mujoco/patches/0003-errmem-localtime-r-on-qnx.patch) `localtime_r`; [`0004`](../ports/mujoco/patches/0004-glad-no-dl-iterate-phdr-on-qnx.patch) OpenGL loader | ✅ all apply to 4.1.0 and build on SDP 8.0 |
| Dependency fixes | Two CMake hooks, no source changes: miniz as GNU C90, googletest linked with `libregex` | ✅ SDP 8.0 |
| Build options | AVX off, LTO off, tests on demand, no GUI | ✅ SDP 8.0 and Linux GCC 12.2 |
| Floating-point text | `libmuslflt` linked whole-archive | ✅ found and linked by the SDP 8.0 build |
| Unit tests | MuJoCo's googletest suite on the QNX target, `qnxtests.sh` | ✅ 66/66 test programs, 4,779 tests passed, 0 failed, 2 skipped by MuJoCo's own platform checks |
| Benchmarks | `*_benchmark_test` and `*_performance_test` not run and not published | ✅ by design |

## Build configuration, option by option

All of these live in [`ports/mujoco/common.mk`](../ports/mujoco/common.mk) and
[`qnx.nto.toolchain.cmake`](../ports/mujoco/qnx.nto.toolchain.cmake).

### CMake calls the QNX compiler "QCC", not "GNU"

CMake identifies `qcc`/`q++` as compiler ID `QCC`. MuJoCo's CMake attaches several flags only when
the ID is `GNU` or `Clang`, so on QNX they silently disappear:

| MuJoCo flag (GNU/Clang only) | Effect on QNX | What the port does |
|---|---|---|
| `-ffp-contract=off -fno-math-errno` on `libmujoco` | Not applied | **Added back** in `common.mk`. Without `-ffp-contract=off` GCC may fuse `a*b+c` into one FMA instruction (part of the aarch64 base ISA), changing results in the last bits and breaking MuJoCo's exact-value tests and cross-platform determinism |
| `-Werror -Wall -Wpedantic …` | Not applied | Nothing: warnings must not stop a port build (the toolchain file also passes `-w` for C++, as qnx-ports toolchains do) |
| `-fdata-sections -ffunction-sections` | Not applied | Nothing: size only |

✅ Checked in MuJoCo 4.1.0's `CMakeLists.txt` and `cmake/MujocoOptions.cmake`.

### LTO must be off

`MUJOCO_ENABLE_LTO` defaults to ON, which turns on `CMAKE_INTERPROCEDURAL_OPTIMIZATION` for
Release builds. CMake's own `Modules/Compiler/QCC.cmake` declares IPO unsupported for QCC
(`_CMAKE_<LANG>_IPO_SUPPORTED_BY_CMAKE NO`), and MuJoCo sets policy CMP0069 to NEW, which turns an
unsupported IPO request into a configure error. So the port sets `-DMUJOCO_ENABLE_LTO=OFF`. LTO
only affects speed, not results.

✅ Checked in CMake 3.25's `QCC.cmake` and MuJoCo's top-level `CMakeLists.txt`.

### Tests are discovered when they run, not after linking

On Linux-like systems MuJoCo registers tests with `gtest_discover_tests`, whose default
`POST_BUILD` mode **runs every test binary right after linking it** to list its cases. QNX
binaries can't run on the Linux build host, so the build would fail.
`-DCMAKE_GTEST_DISCOVER_TESTS_DISCOVERY_MODE=PRE_TEST` defers discovery to test time; on QNX the
binaries are run directly by `qnxtests.sh` instead.

✅ Checked in MuJoCo's `test/CMakeLists.txt` and CMake's `GoogleTest.cmake`.

### The other options

| Option | Why |
|---|---|
| `MUJOCO_ENABLE_AVX=OFF`, `MUJOCO_ENABLE_AVX_INTRINSICS=OFF` | One binary for every x86_64 target, including QEMU CPU models without AVX |
| `MUJOCO_BUILD_SIMULATE/EXAMPLES/STUDIO=OFF`, `MUJOCO_WITH_USD=OFF`, `MUJOCO_USE_FILAMENT=OFF` | They need GLFW, OpenGL or USD; the engine needs no display |
| `MUJOCO_ENABLE_RPATH=OFF` | Installed into a staging tree; the target sets `LD_LIBRARY_PATH` |
| `-D_QNX_SOURCE` | Exposes the POSIX and QNX extensions MuJoCo's C and C++ code expects |
| `CMAKE_CXX_STANDARD 20` | MuJoCo 3.4 and later are C++20; SDP 8.0 supports C++20 with libc++ |
| `libmuslflt` linked with `--whole-archive` ([`project_hooks.cmake`](../ports/mujoco/project_hooks.cmake)) | MuJoCo writes and reads numbers with `printf`/`strtod` (XML, model files) and its tests compare the text exactly. qnx-ports made muslflt for this |

MuJoCo's CMake fetches its third-party dependencies at configure time (qhull, tinyxml2, libccd,
tinyobjloader, lodepng, MarchingCubeCpp, miniz; plus abseil, googletest and benchmark for the
tests) and builds them as static libraries with the same QNX toolchain.

### Two dependencies need a nudge (CMake hooks, no source changes)

Both fixes are in [`project_hooks.cmake`](../ports/mujoco/project_hooks.cmake), which CMake runs
after every `project()` call, so they reach the fetched dependencies without patching them.

| Dependency | Problem on QNX 8.0 | Fix |
|---|---|---|
| miniz | It asks for C90, and MuJoCo turns C extensions off, so it compiled with `-std=c90`. QNX 8.0's `<time.h>` and `<stdlib.h>` define `static inline` functions, and strict C90 has no `inline` | `CMAKE_C_EXTENSIONS ON` for the miniz project: `-std=gnu90`, still C90 |
| googletest | Uses POSIX `regcomp()`/`regexec()`/`regfree()`. On QNX they are in `libregex`, not libc, so every test program failed to link | Link `regex` to the gtest project; gmock and the test programs inherit it. `libmujoco` does not need it |

✅ Found and fixed by the first SDP 8.0 build.

## Source changes: four patches

MuJoCo has only a few platform-specific code paths. Each was checked against the QNX 8.0 C library
reference:

| Code | What MuJoCo does | QNX 8.0 | Change |
|---|---|---|---|
| `src/xml/xml.cc` `LocaleOverride` | Switches the calling thread to the "C" locale with `newlocale()`/`uselocale()` while reading or writing XML (everywhere but Windows) | The C library reference lists no `newlocale()`, `uselocale()`, `duplocale()`, `freelocale()` or `*_l()` functions, and [`setlocale()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/setlocale.html) offers only built-in C-style locales | **Patch:** an empty QNX branch. With only C locales there is nothing to override: numbers are always written and read with a `.` |
| `src/engine/engine_util_errmem.c` | C11 `aligned_alloc()` (non-Windows), including `<stdlib.h>` | [`aligned_alloc()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/a/aligned_alloc.html) exists (C11); SDP 8.0's `<stdlib.h>` declares it | None |
| `src/engine/engine_util_errmem.c` | Picks a thread-safe `localtime` by platform macro (`_POSIX_C_SOURCE`, `__linux__`, `__APPLE__`, `_WIN32`, …) and stops with `#error` when none matches | QNX has `localtime_r()`, but code built with `_QNX_SOURCE` does not define `_POSIX_C_SOURCE`, so no branch matched | **Patch `0003`:** also take the `localtime_r()` branch when `__QNX__` is defined |
| `src/render/classic/glad/glad.c` | The OpenGL loader includes `<link.h>` and walks loaded libraries with `dl_iterate_phdr()` to find `libEGL`/`libGL` | QNX has no `<link.h>` with that interface | **Patch `0004`:** on QNX, skip the walk and `dlopen("libEGL.so")` directly. libmujoco only loads OpenGL if a program asks for rendering; mjrt never does |
| `src/engine/engine_plugin.cc` | Loads plugin `*.so` files with `opendir()` and `dlopen()` | POSIX, supported | None |
| `src/user/user_util.cc` | `strtod_l()` on macOS only | Not compiled on QNX | None |
| `cmake/mujocoConfig.cmake.in` | The installed package config calls `find_dependency(OpenGL)`, so every project doing `find_package(mujoco)` must find desktop OpenGL. libmujoco does not link OpenGL (its renderer loads it at run time); only the simulate library, which joins the same export set, needs it | No desktop OpenGL | **Patch:** require OpenGL only when `MUJOCO_BUILD_SIMULATE` is on. The port builds with it off |

We found `0002` by building. The CI job, run in a Debian container with no OpenGL, stopped
at `find_package(mujoco)` with "Could NOT find OpenGL". mjrt's QNX build makes the same call, so it
would have stopped there too. `0003` and `0004` came from the first SDP 8.0 build.

The port applies the patches itself: `common.mk` runs `git apply` once before configuring, and
stops the build if a patch no longer applies. No patch changes behaviour on other platforms, or
in builds that include simulate, so all four can be offered upstream.

✅ All four patches apply cleanly to the 4.1.0 tag, and MuJoCo with all four builds with SDP 8.0
and with Linux GCC 12.2 (CI). The patched `glad.c` compiles with `-Wall -Werror` with both. The patched `xml.cc` compiles with GCC 12.2 both
with and without `__QNX__` defined, with no new warnings. With 0002, the CI job's
`find_package(mujoco)` succeeds on a machine with no OpenGL. The `common.mk` rule applies the
patches once, skips them when already applied, and fails on a mismatched source (tested with GNU
make in a Debian container).

✅ The QNX docs only show what is *documented*, so `scripts/build-all.sh` compiles two probes with
the SDP's `qcc`/`q++` and writes `build/qnx-facts-<arch>.txt`. With SDP 8.0: `<stdlib.h>` declares
`aligned_alloc()`, and `newlocale()`/`uselocale()` are not available, so patch `0001` is needed.

## Running MuJoCo's tests on QNX

[`ports/mujoco/qnxtests.sh`](../ports/mujoco/qnxtests.sh) runs on the target with shell built-ins
only (no `sed` or `grep` needed on minimal images):

- Layout: `bin/*_test`, `lib/libmujoco.so*`, `lib/mujoco_plugin/`, `lib/package_uri/`, and
  MuJoCo's `test/` and `model/` directories (about 30 MB of test data).
- `package_uri_test` gets `MUJOCO_PLUGIN_DIR=lib/package_uri`, the `package://` resource
  provider it tests, as MuJoCo's own CMake does; the other tests get `lib/mujoco_plugin`.
- MuJoCo's test fixture finds its data through `TEST_SRCDIR` (`test/fixture.cc`:
  `GetRunfilesPrefix()`); the script sets it and runs from `test/`, the working directory MuJoCo's
  CMake uses.
- Each binary writes a log and a googletest XML report to `results/`; the script prints passed and
  failed binaries and test cases.
- **`*_benchmark_test` and `*_performance_test` binaries are skipped.** The hackathon rules don't
  allow publishing QNX benchmarks, so this project reports pass/fail counts only.
- **Give the VM enough memory.** Two tests allocate more than 2 GB on purpose
  (`EngineIoTest.LargeMemory`, `XMLReaderTest.LargeTextureAddressTest`), and QNX commits memory
  when it is allocated, not when it is first touched. With `mkqnximage --ram=2G` they fail, and so
  does `xml_write_read_test`; with `--ram=6G` everything passes.

`scripts/build-all.sh --tests` assembles that layout in `build/mujoco-tests-<arch>`, and
`scripts/deploy-qemu.sh --tests` copies it to `/data/mujoco-tests` on the target.

## Using MuJoCo 4.1 from C on QNX (notes from mjrt and the controllers)

- **Model sizes are `mjtSize` (64-bit) in MuJoCo 4.x**, not `int`. Printing `m->nq` with `%d`
  is undefined behaviour; the code casts explicitly. The loopback build caught this.
- **Determinism across builds:** the controllers run unchanged against a Linux build of MuJoCo
  4.1.0 made with this port's options (AVX and LTO off) and match the Python references (MuJoCo's
  4.1.0 wheel) within 1e-6 (see [`TEST_RESULTS.md`](TEST_RESULTS.md)).
- **Runtime libraries:** `libmujoco.so` is C++ and needs the SDP's `libc++.so`. `build-all.sh`
  copies both into the stage's `lib/` in case the image lacks them, and the SLM configuration sets
  `LD_LIBRARY_PATH=/data/mjrt/lib`.
- **Real-time use:** MuJoCo allocates its `mjData` arena once (`mj_makeData`); stepping
  (`mj_step`) does not allocate. mjrt locks its memory with `mlockall()` after loading the model,
  so the physics loop never takes a page fault.

## Lua for the Playground

`ctl_lua` embeds [Lua 5.4.7](https://www.lua.org) (MIT), cloned at its `v5.4.7` tag by
`build-all.sh`. It needed no port: [`cmake/lua.cmake`](../cmake/lua.cmake) builds the core and
the five libraries the sandbox opens as a static library with `qcc`, as C11 with GNU
extensions, without `LUA_USE_POSIX` or `LUA_USE_DLOPEN`, since the sandbox uses neither.
The same file builds it on Linux for the loopback tests.

## What is verified where

| Check | Where | Result |
|---|---|---|
| The port's patches and CMake options configure, build and install MuJoCo 4.1.0, and `find_package(mujoco)` works without OpenGL | Linux, GCC 12.2 (Debian 12), Docker | ✅ `libmujoco.so.4.1.0` |
| Controllers (unchanged C) vs Python references | Linux, the build above | ✅ 11/11 tests, within 1e-6; repeat runs bit-identical |
| The same, with the C side on QNX (`deploy-qemu.sh --loopback`) | QNX 8.0, QEMU x86_64 | ✅ 11/11 |
| Patches apply, 0001 compiles, and the port's patch rule works | Linux, GCC 12.2, GNU make | ✅ |
| All project C code compiles (`-Wall -Wextra`, no warnings) | Linux GCC 12.2 against stand-in QNX headers | ✅ syntax and types only |
| MuJoCo, mjrt, controllers and mjweb build with SDP 8.0 (x86_64) | WSL Ubuntu 24.04 | ✅ |
| MuJoCo's unit tests on QNX | QNX 8.0, QEMU x86_64, 6 GB | ✅ 66/66 programs; 4,779 passed, 0 failed, 2 skipped |
| aarch64le build: MuJoCo, its 83 test programs, mjrt, controllers, mjweb | SDP 8.0, `build-all.sh --arch aarch64le --tests` | ✅ builds (`ELF 64-bit LSB pie executable, ARM aarch64 … ldqnx-64.so.2`); ⏳ not run: no aarch64 QNX target here |

## Sources

- QNX 8.0 C library reference: [`aligned_alloc()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/a/aligned_alloc.html),
  [`setlocale()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/s/setlocale.html),
  [N index](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/lib-n.html),
  [U index](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/lib-u.html)
- [QNX SDP 8.0 C++ support](https://qnx.com/developers/docs/8.0/com.qnx.doc.qnxsdp.migration/topic/c_apps.html)
- [qnx-ports/build-files](https://github.com/qnx-ports/build-files) (port format, muslflt)
- MuJoCo 4.1.0 source: `CMakeLists.txt`, `cmake/MujocoOptions.cmake`, `test/CMakeLists.txt`,
  `test/fixture.cc`, `src/xml/xml.cc`, `src/engine/engine_util_errmem.c`,
  `src/render/classic/glad/glad.c`
