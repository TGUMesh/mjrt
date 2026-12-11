# Test results

What has been tested, where, and what still has to run on QNX. Every result comes from a
command in this repository, given with it, so anyone can reproduce it.

✅ passed · ⏳ not run yet

QNX runs: QNX SDP 8.0.0 (`com.qnx.qnx800` 8.0.0.00141), image made with `mkqnximage
--type=qemu --arch=x86_64 --cpu=4 --ram=6G`, QEMU with KVM in WSL 2 (Ubuntu 24.04) on a
Windows 11 laptop, December 10, 2026; the Playground (section 6) on December 12. Raw outputs:
`build/*-qnx-x86_64.txt` after a run.

## Summary

| Check | Where it ran | Command | Result |
|---|---|---|---|
| Controllers against the Python reference | Linux, GCC 12 (CI) | `pytest tests/test_loopback.py` | ✅ 11/11 |
| The same, with the C side running on QNX | QNX 8.0, QEMU x86_64 | `scripts/deploy-qemu.sh --loopback` | ✅ 11/11 |
| MuJoCo's own unit tests on QNX | QNX 8.0, QEMU x86_64 | `qnxtests.sh` | ✅ 66/66 binaries, 3,335/3,335 tests |
| mjrt on QNX: push, kill, hang, NaN, crash, escape | QNX 8.0, QEMU x86_64 | `scripts/demo.sh` | ✅ (escape: see 5.4) |
| The Playground's Lua controller: examples, broken code, sandbox limits | Linux; QNX 8.0, QEMU x86_64 | `pytest tests/test_playground.py`; `deploy-qemu.sh --loopback` | ✅ 17/17 on both |
| The Playground on QNX: uploads, model swaps, errors, faults, upload rules | QNX 8.0, QEMU x86_64, plain and `--secpol=secure` | `scripts/demo.sh`, the viewer, `curl` | ✅ (see 6) |
| MuJoCo 4.1.0 builds for QNX | SDP 8.0, x86_64 | `scripts/build-all.sh --tests` | ✅ |
| The same for aarch64le, with mjrt | SDP 8.0, aarch64le | `scripts/build-all.sh --arch aarch64le --tests` | ✅ builds; not run (no aarch64 target) |
| C sources compile against the QNX APIs | Linux, GCC 12 (CI) | `tests/compile_check.sh` | ✅ 11 files, no warnings |
| MuJoCo 4.1.0 builds with the port's patches and CMake options | Linux, GCC 12 (CI) | ci.yml, `loopback` job | ✅ |
| The port's four patches apply to MuJoCo 4.1.0 | Linux, g++ 12 (CI) | `git apply` | ✅ |
| Security-policy review script, including the policy recorded on QNX | Linux (CI) | `pytest tests/test_secpol_review.py` | ✅ 9/9 |
| Viewer builds | Linux (CI), Windows | `npm run build` in `web/` | ✅ |

## 1. The controllers, tested without QNX

[`tests/loopback`](../tests/loopback) compiles the controllers' own source files,
unchanged, against a stand-in for mjrt: each `ctl_step()` applies the command to an
in-process MuJoCo simulation and calls `mj_step()` once, as mjrt's physics tick does.
[`tests/test_loopback.py`](../tests/test_loopback.py) runs the same scenarios through the
Python reference controllers in [`host/mjrt_ref`](../host/mjrt_ref) on MuJoCo's official
Python bindings, and compares the results.

The C side links MuJoCo built from source with the port's patches and options (AVX off, no
LTO). The Python side uses the official `mujoco` 4.1.0 wheel. Matching to 1e-6 means the port's
build gives the same trajectories as the official one.

| Test | Scenario | Passes when | Result |
|---|---|---|---|
| `test_quadruped_stands_up_from_lying` | Robot lying down (keyframe `lie`), 4 s | It ends standing, and `qpos` is within 1e-6 of the reference | ✅ |
| `test_quadruped_runs_are_identical` | Standing; 100 ms push of (60, 80, 0) N on the torso at t = 2 s; run twice | Both runs end in bit-identical `qpos` and `qvel` | ✅ |
| `test_quadruped_push_matches_reference` (8 cases) | Standing; 100 ms push on the torso at t = 2 s, then 4 s. Cases (N/kg, direction): (4, 0°), (4, 90°), (8, 0°), (8, 45°), (8, 90°), (8, 135°), (8, 180°), (10, 90°) | Up to 8 N/kg: it ends standing, within 1e-6 of the reference. 10 N/kg sideways: it falls, as the reference does | ✅ 8/8 |
| `test_policy_swings_up_and_holds` | Cart-pole hanging down, 10 s | Upright (\|θ\| < 0.2 rad) before 3 s, held for the last 2 s, and the whole trajectory within 1e-6 of the reference | ✅ |

`LOOPBACK_BIN=build-loopback pytest -q tests/test_loopback.py` (MuJoCo 4.1.0 built as in the
CI job): **11 passed**.

## 2. How hard can you push the quadruped?

`python host/push_map.py` runs the Python reference controller. The robot weighs 13.70 kg.
It starts standing, gets a 100 ms push on the torso at t = 2 s, and must still be upright
4 s later.

| N/kg | 0° (forward) | 45° | 90° (left) | 135° | 180° (back) |
|---|---|---|---|---|---|
| 3 | ok | ok | ok | ok | ok |
| 4 | ok | ok | ok | ok | ok |
| 5 | ok | ok | ok | ok | ok |
| 6 | ok | ok | ok | ok | ok |
| 7 | ok | ok | ok | ok | ok |
| 8 | ok | ok | ok | ok | ok |
| 10 | ok | ok | falls | ok | ok |
| 12 | ok | ok | falls | falls | falls |

8 N/kg is a 110 N shove for 100 ms. The loopback tests check the C controller against eight
of these cells (section 1).

## 3. The cart-pole policy

A neural network, trained on a laptop CPU with the cross-entropy method
([`host/train_policy.py`](../host/train_policy.py); no GPU). Training took two runs, about
1.5 hours in total: the second continued from the first and added random pushes. The network
has:

- 5 observations;
- one hidden layer of 24 tanh units;
- a tanh output;
- 169 parameters;
- a new action every 10 physics steps (20 ms).

The C controller ([`controllers/ctl_policy.c`](../controllers/ctl_policy.c)) runs it with
weights compiled in. The training script evaluated it on random starts it had not trained
on, and recorded the results in [`models/cartpole_policy.json`](../models/cartpole_policy.json):

| Trial | Setup | Result |
|---|---|---|
| Swing-up | 20 random hanging-down starts: cart within ±0.5 m, pole within ±0.3 rad of straight down, small velocities; 10 s each | 20/20 swung up and held for the last 2 s. Mean time to upright 1.47 s. The cart stayed within 1.06 m of centre |
| Push recovery | Balanced at rest; one 100 ms shove at t = 1 s, alternately on the pole (0.5–2 N) or the cart (3–10 N); 8 s | 20/20 upright for the last 2 s |
| Hard pushes | As above, with the pole at 2–3.5 N or the cart at 10–15 N | 20/20 |

## 4. Build checks without QNX

- **The QNX APIs.** [`tests/compile_check.sh`](../tests/compile_check.sh) compiles all eleven C
  files of mjrt, the controllers (with `ctl_lua.c` against Lua 5.4.7's headers) and mjweb with
  GCC 12.2 (`-Wall -Wextra -Wshadow`). It
  compiles against declarations of the QNX APIs, written from the QNX 8.0 documentation
  ([`tests/qnx-stubs`](../tests/qnx-stubs)). The result is no errors and no warnings. This
  catches C mistakes on every push. It is not a QNX build: nothing is linked or run.
- **The patches.** All four patches in [`ports/mujoco/patches`](../ports/mujoco/patches)
  apply cleanly to MuJoCo's `4.1.0` tag, and CI builds MuJoCo on Linux with all of them. With
  `0001`, `src/xml/xml.cc` compiles with g++ 12.2 both with and without `-D__QNX__`, with the
  same warnings as the unpatched file. With `0002`, `find_package(mujoco)` works on a machine
  with no OpenGL; without it, the loopback build stopped with "Could NOT find OpenGL". The
  file `0004` patches, `glad.c`, compiles with `-Wall -Werror` with both the QNX compiler and
  Linux gcc.
- **The patch step.** The build applies the patches once, reports "already applied" on later
  builds, and stops with an error if a patch no longer applies.
- **The port's build.** MuJoCo 4.1.0, with the port's patches and options (AVX off, LTO off,
  tests off, GUI off, RPATH off), configures, builds and installs on Linux. That build is the
  MuJoCo the loopback tests link.
- **The viewer.** `npm run build` (TypeScript check, then Vite).

## 5. On QNX 8.0

These are pass/fail results from the QEMU runs (README, "Run it"). The only timing is our own
loop's, measured by our own code inside a virtual machine; it is not a measure of QNX.
MuJoCo's benchmark and performance tests are built but never run.

### 5.1 Build: `scripts/build-all.sh --tests`

| Item | Result |
|---|---|
| `file build/stage-x86_64/bin/mjrt build/stage-x86_64/lib/libmujoco.so.*` | ✅ `ELF 64-bit LSB pie executable, x86-64 … interpreter /usr/lib/ldqnx-64.so.2`; `libmujoco.so.4.1.0: ELF 64-bit LSB shared object, x86-64` |
| `build/qnx-facts-x86_64.txt` | ✅ `ntox86_64-gcc` 12.2.0; `aligned_alloc()` declared by `<stdlib.h>`: yes; `newlocale()`/`uselocale()`: not available, so patch `0001` is needed |
| MuJoCo test binaries built | ✅ 83 (66 test programs, 17 benchmark/performance programs) |

The first QNX build found four things the Linux checks could not; each is fixed in the port
and explained in [PORTING.md](PORTING.md): miniz's strict C90 against QNX's `inline` headers,
`localtime_r` (patch `0003`), the OpenGL loader's `dl_iterate_phdr` (patch `0004`), and
googletest's POSIX regex in `libregex`.

### 5.2 MuJoCo's unit tests: `qnxtests.sh` on the target

| Test binaries | Tests | Passed | Failed | Skipped |
|---|---|---|---|---|
| 66 | 3,337 | 3,335 | 0 | 2 |

The two skips are MuJoCo's own platform checks, not failures: `SetConstTest.AccessMatchesTable`
runs only on Linux x86-64 and macOS ("accesses are tracked with page protection"), and
`XMLWriterLocaleTest.IgnoresLocale` needs the `de_DE.UTF-8` locale, which QNX does not provide
(the same gap patch `0001` handles).

On the first run, with a 2 GB VM, 62 of 67 programs passed (2,951 tests passed, 13 failed).
Every failure had a cause outside the port, and each was fixed or explained before the run above:

| Failure on the first run | Cause | Now |
|---|---|---|
| `EngineIoTest.LargeMemory`, `XMLReaderTest.LargeTextureAddressTest` | They allocate 2.4 GB and over 2 GB on purpose. QNX commits memory when it is allocated (Linux does it when pages are touched), and the VM had 2 GB | Pass with `--ram=6G` |
| `xml_write_read_test` (out of memory, then `bad_alloc`) | Loads 371 models in one process, on the same 2 GB VM, with mjrt running | Passes with `--ram=6G` |
| `package_uri_test`, 11 tests | The `package://` plugin was not deployed; upstream runs this test with `MUJOCO_PLUGIN_DIR` set to the plugin's directory | `build-all.sh` deploys it and `qnxtests.sh` sets the variable for this test, as upstream's CMake does |
| `thread_performance_test` | A performance program (google-benchmark), so it rejected the gtest flag | Not run: `qnxtests.sh` skips `*_performance_test` as well as `*_benchmark_test` |

### 5.3 The controllers on QNX: `scripts/deploy-qemu.sh --loopback`

The tests from section 1, with the C side on QNX and the Python reference on the PC.
They check that MuJoCo on QNX reproduces the reference trajectories, and that two runs on
QNX are bit-identical.

| Tests | Result |
|---|---|
| 11 | ✅ 11 passed (on both the 2 GB and the 6 GB VM) |

### 5.4 mjrt on QNX: `scripts/demo.sh`

| Check | How | Result |
|---|---|---|
| Physics stepped by the QNX timer at 500 Hz | `cat /dev/mujoco/quadruped/info`; `pidin` shows the physics thread at priority 40 | ✅ `rate 500.0 Hz (QNX timer pulse)`, `physics SCHED_FIFO priority 40, cpu 1`; `pidin`: physics thread `40f` |
| Controller runs once per tick | `pidin`: controller REPLY-blocked on mjrt | ✅ `ctl_quadruped 35f REPLY` |
| Push: the robot holds | Viewer click, or `echo "0 80 0" > /dev/mujoco/quadruped/push/torso` | ✅ both |
| Kill: safe action on the next tick, SLM restart, robot stands again | `fault kill`; event log | ✅ torso 31 cm → about 10 cm → 31 cm (screenshot in the viewer's torso-height chart) |
| Hang: watchdog kills it after 250 ms | `fault hang` | ✅ `watchdog: controller pid … silent for 250 ms, sending SIGKILL`; restarted |
| NaN: commands rejected, safe action until valid commands return | `fault nan`; `stats` | ✅ `rejected (NaN) 250` per scene, safe action released after 0.5 s |
| Crash: SLM restart | `fault crash` | ✅ restarted, back in control |
| Escape without a security policy | `fault escape` | ✅ `open(secret)=Permission denied open(/etc/passwd)=ALLOWED connect(net)=ALLOWED`: user IDs keep root's file out of reach, nothing else |
| Security policy recorded and reviewed | `--secpol=open` image, `demo.sh --learn` and a redeploy, `secpol-review.py policy.txt` | ✅ 115 statements; `mjrt_t`, `ctl_t`, `mjweb_t` declared; `derive_type ctl_t run ctl_t__run`; `ctl_t__run` has no rules. The second recording (the redeploy) added one rule, `allow user_root_t self:ability { signal:15 }`, for stopping mjrt. The policy and its review: [`qnx/secpol-qemu-x86_64/`](../qnx/secpol-qemu-x86_64) |
| Security types in force | `pidin -f an_` on the `--secpol=secure` image | ✅ `mjrt_t`, `mjweb_t`; both controllers `ctl_t__run` after the lockdown, restarted ones too |
| Escape under the security policy | `fault escape` on the `--secpol=secure` image | ✅ `open(secret)=Permission denied open(/etc/passwd)=ALLOWED connect(net)=Operation not permitted`: the policy refuses the network. It does not refuse `/etc/passwd`: QNX's filesystem driver serves every type on a public channel, so files stay under file modes and user IDs ([SECURITY.md](SECURITY.md)). The robot kept standing |
| The whole demo under the security policy | `scripts/demo.sh` on the `--secpol=secure` image | ✅ every fault recovered; each restarted controller logs `security policy: now in run type, no network, no private services` |
| Stop and redeploy under the security policy | `mjrt-stop.sh`, `deploy-qemu.sh --secpol` | ✅ no mjrt process left after the stop; redeploy and restart work. With the first recording, which never saw a stop, they did not: `kill(…, 9) : Operation not permitted`, and mjweb kept running |
| Isolation by user ID | `pidin -F "%a %U %N"` | ✅ mjrt uid 0, controllers uid 1001 (`user1`), mjweb uid 1000 (`qnxuser`) |
| Our loop's statistics | `cat /dev/mujoco/quadruped/stats` | ✅ ticks, overruns, missed and rejected commands, watchdog kills and a jitter histogram; in this VM, with KVM on a Windows laptop, the period jitter has a long tail (`build/demo-qnx-x86_64.txt`) |
| `/dev/mujoco` from the shell | `ls`, `cat`, `echo` | ✅ `ls /dev/mujoco/quadruped` lists 13 files, `push/` the 13 bodies |
| Tracelogger capture of our loop | `mjrt-trace.sh 2` | ✅ on CPU 1, each tick: `TICK_BEGIN` (10), `STEP_DONE` (11), `REPLY` (12), `TICK_END` (13), then the controller's `CTL_BEGIN` (20), `CTL_END` (21) and `CMD_RECV` (14) |
| The viewer is served by QNX | `http://localhost:8080` through `deploy-qemu.sh --tunnel` | ✅ |

The QNX run found two bugs in mjrt itself, both fixed: on QNX 8.0 `readdir()` reads with
`_IO_XTYPE_READDIR`, which the resource manager refused, so `ls` showed empty directories
(`mjrt/resmgr.c`); and SLM opens each component's log as the component's user, so the
controllers and mjweb could not start until `mjrt-start.sh` gave each its own log file.

## 6. The Playground

### 6.1 `ctl_lua`: `pytest tests/test_playground.py`

The loopback harness of section 1 runs `ctl_lua.c`, unchanged, with the Playground's examples and
with code written to break it. `LOOPBACK_COPY` replaces `controller.lua` partway through a run,
the way an upload does.

| Test | Passes when | Result |
|---|---|---|
| `test_pendulum_swings_up_and_balances` | The pendulum example ends within 0.02 rad of upright | ✅ |
| `test_cartpole_catches_the_tilted_pole` | The LQR example, from a 0.2 rad tilt, holds the pole up | ✅ |
| `test_arm_follows_its_circle` | The arm's tip is within 5 cm of its circle at t = 6 s | ✅ |
| `test_syntax_error_is_reported_with_its_line_and_holds` | The note names line 3, and every tick asks mjrt for the safe action | ✅ |
| `test_runtime_error_stops_the_code_not_the_robot` | An error from t = 0.5 s holds the rest of the run | ✅ |
| `test_endless_loop_hits_the_instruction_budget` (in `control()`), `test_endless_loop_in_the_file_itself` | `ran too long`, and the controller keeps answering | ✅ 2/2 |
| `test_memory_is_capped` | A memory bomb gets `not enough memory` | ✅ |
| `test_wrong_return_values` (3 cases) | A wrong count, an empty table or a string is reported, not sent | ✅ 3/3 |
| `test_nan_reaches_mjrt_which_rejects_it` | NaN passes through to mjrt's own check | ✅ |
| `test_no_files_no_os_no_loading` | `io`, `os`, `require`, `load`, `loadfile`, `dofile`, `string.dump` are all nil | ✅ |
| `test_print_is_rate_limited` | `print()` every tick gives at most 5 lines a second | ✅ |
| `test_fixed_code_is_picked_up`, `test_broken_update_keeps_the_running_code` | Hot reload takes good code and refuses bad code | ✅ 2/2 |
| `test_model_names_reach_init` | `init(model)` sees joint, actuator and range names from the model | ✅ |

On Linux (MuJoCo 4.1.0 as in CI, Lua 5.4.7) and on QNX: `deploy-qemu.sh --loopback`, December 12,
**28 passed** (the 11 of section 5.3 and these 17).

### 6.2 On QNX: the viewer and `scripts/demo.sh`

| Check | How | Result |
|---|---|---|
| The playground runs | `ls /dev/mujoco`; `slmctl`; `pidin` | ✅ `playground` next to the two scenes; `mjrt-playground` and `ctl-playground` under SLM; `ctl_lua` at `35f` as uid 1001 |
| Lua code edited in the viewer runs on QNX | Viewer, Run on QNX | ✅ the pendulum example swings up and holds at 3.142 rad |
| A syntax error | Viewer and `demo.sh` | ✅ `lua error: controller.lua:1: 'end' expected near 'en' (still running the previous code)`; the line is highlighted in the editor |
| A runtime error | Viewer and `demo.sh` | ✅ `SAFE ACTION ENGAGED: controller asked for it (it has no valid command)`; the fixed code takes control back (`safe action released`) |
| A new model | Viewer (examples menu) and `demo.sh` | ✅ `model ok: arm (nq 2, nv 2, nu 2); mjrt restarts to run it`; SLM restarts mjrt with it, `ctl_lua` reconnects, the 3D view loads the new model |
| A broken model | Viewer and `demo.sh` | ✅ `model error: XML parse error … Line number=1` (or MuJoCo's own message); the old model keeps running |
| A timestep out of range | Viewer, `timestep="0.05"` | ✅ `model error: timestep 0.05 s is outside the playground's 1 .. 20 ms (1000 .. 50 Hz)` |
| Kill, Hang, NaN, Crash, Escape on the playground | `demo.sh` and the viewer | ✅ as for the other scenes; after Kill, SLM restarted `ctl_lua` in 0.56 s and it reloaded the code |
| Uploads only from loopback | `curl -X PUT` to the VM's own address, then through the tunnel | ✅ 403 from the network; through the tunnel: 404 for another name, 413 for 40 KB |
| Your own C controller | `scripts/run-own.sh` with `controllers/ctl_template.c` and `models/play/arm.xml` | ✅ compiled with `qcc`, running as `ctl_own_mine` at `35f`, uid 1001; the `mine` tab appears in the viewer without reloading the page, and goes away after `--stop` |
| Policy recorded with the Playground | `--secpol=open` image, `demo.sh --learn` and a redeploy | ✅ one addition: `allow_attach mjrt_t { /dev/mujoco/playground }`; review passes ([`qnx/secpol-qemu-x86_64/`](../qnx/secpol-qemu-x86_64)) |
| The Playground under the enforced policy | `--secpol=secure` image, `demo.sh` | ✅ `ctl_lua` in `ctl_t__run`; the whole demo passes; hot reload still works after the lockdown; Escape from `ctl_lua`: `open(secret)=Permission denied open(/etc/passwd)=ALLOWED connect(net)=Operation not permitted`; stop and redeploy leave no process behind |

The QNX run found one gap, now closed: mjrt accepted any timestep of at least 1 ms, so a typo
(`5.002`) would have made a playground loop that ticks every 5 s. It now takes 1 to 20 ms.

