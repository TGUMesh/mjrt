# Test results

What has been tested, where, and what still has to run on QNX. Every result comes from a
command in this repository, given with it, so anyone can reproduce it.

✅ passed · ⏳ not run yet

QNX runs: QNX SDP 8.0.0 (`com.qnx.qnx800` 8.0.0.00141), image made with `mkqnximage
--type=qemu --arch=x86_64 --cpu=4 --ram=6G`, QEMU with KVM in WSL 2 (Ubuntu 24.04) on a
Windows 11 laptop, December 10, 2026; the Playground (section 6), the stress
test (section 7) and driving (section 8) on December 12 and 13. Raw outputs:
`build/*-qnx-x86_64.txt` after a run.

## Summary

| Check | Where it ran | Command | Result |
|---|---|---|---|
| Controllers against the Python reference | Linux, GCC 12 (CI) | `pytest tests/test_loopback.py` | ✅ 11/11 (before the ten driving tests) |
| The same, with the C side running on QNX | QNX 8.0, QEMU x86_64 | `scripts/deploy-qemu.sh --loopback` | ✅ 21/21 |
| MuJoCo's own unit tests on QNX | QNX 8.0, QEMU x86_64 | `qnxtests.sh` | ✅ 66/66 binaries; 4,779 tests passed, 0 failed, 2 skipped |
| mjrt on QNX: push, kill, hang, NaN, crash, escape | QNX 8.0, QEMU x86_64 | `scripts/demo.sh` | ✅ (escape: see 5.4) |
| The Playground's Lua controller: examples, broken code, sandbox limits | Linux; QNX 8.0, QEMU x86_64 | `pytest tests/test_playground.py`; `deploy-qemu.sh --loopback` | ✅ 19/19 on QNX; 17/17 on Linux (before the two newest examples) |
| Robots and courses from the block canvas | Linux; QNX 8.0, QEMU x86_64 | `pytest tests/test_blocks.py`; `deploy-qemu.sh --loopback` | ✅ 16/16 on both (smaller samples on QNX, see 6.3) |
| The block canvas's own rules: snapping, refusals, messages, saving | Linux, Windows (Node.js 22 and 24) | `npm test` in `web/` | ✅ 15/15 |
| The Playground on QNX: uploads, model swaps, errors, faults, upload rules | QNX 8.0, QEMU x86_64, plain and `--secpol=secure` | `scripts/demo.sh`, the viewer, `curl` | ✅ (see 6) |
| The stress test on QNX: weight, wind, ice, heat, a dead motor | QNX 8.0, QEMU x86_64, plain and `--secpol=secure` | `pytest tests/test_stress.py`; `scripts/demo.sh` | ✅ 23/23 (see 7) |
| Driving the quadruped on QNX: walk, turn, jump, poses, ramp and bumps | QNX 8.0, QEMU x86_64 | `pytest tests/test_drive.py` | ✅ 38/38 (see 8) |
| MuJoCo 4.1.0 builds for QNX | SDP 8.0, x86_64 | `scripts/build-all.sh --tests` | ✅ |
| The same for aarch64le, with mjrt | SDP 8.0, aarch64le | `scripts/build-all.sh --arch aarch64le --tests` | ✅ builds; not run (no aarch64 target) |
| C sources compile against the QNX APIs | Linux, GCC 12 (CI) | `tests/compile_check.sh` | ✅ 13 files, no warnings |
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
| `test_quadruped_drives_like_the_reference` (6 cases) | Walk and stop; backwards and sideways; a curve; jump; jump while walking; sit, wave, lie, stand (5 to 15 s) | It ends standing, and the torso stays within 2 cm of the reference's path all the way | ✅ 6/6 on QNX |
| `test_quadruped_walks_on_rough_ground` (4 cases) | Over the ramp; onto it, stop, and back down; stop, sit and jump on top; over the bumps at 1.2 m/s | It ends standing where it should, within 15 cm of the reference's path all the way | ✅ 4/4 on QNX |
| `test_policy_swings_up_and_holds` | Cart-pole hanging down, 10 s | Upright (\|θ\| < 0.2 rad) before 3 s, held for the last 2 s, and the whole trajectory within 1e-6 of the reference | ✅ |

`LOOPBACK_BIN=build-loopback pytest -q tests/test_loopback.py` (MuJoCo 4.1.0 built as in the
CI job): **11 passed**, before the driving tests were added. Those have run with the C side on
QNX (section 5.3). They allow more than 1e-6 because feet landing on a floor amplify rounding.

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

- **The QNX APIs.** [`tests/compile_check.sh`](../tests/compile_check.sh) compiles all 13 C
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
| 66 | 4,781 | 4,779 | 0 | 2 |

These numbers come from two runs. The full run on December 10 (6 GB VM) passed 3,335 tests in 63
programs. The other three, `user_api_test`, `user_model_test` and `user_recompile_test`, exited 0
without running a test: their object files had been left empty when the build machine shut down
in the middle of compiling them, and the linker accepts an empty object without an error. We found
this on December 15 by comparing per-program counts with another port's published logs. The three
programs were rebuilt and run on QNX the same day (2 GB VM), and all 1,444 of their tests passed
(186, 129 and 1,129). `qnxtests.sh` now counts a program that runs no tests as failed.

The two skips are MuJoCo's own platform checks, not failures: `SetConstTest.AccessMatchesTable`
runs only on Linux x86-64 and macOS ("accesses are tracked with page protection"), and
`XMLWriterLocaleTest.IgnoresLocale` needs the `de_DE.UTF-8` locale, which QNX does not provide
(the same gap patch `0001` handles).

On the first run, with a 2 GB VM, 62 of 67 programs passed (2,951 tests passed, 13 failed).
Every failure had a cause outside the port, and each was fixed or explained before the run above:

| Failure on the first run | Cause | Now |
|---|---|---|
| `EngineIoTest.LargeMemory`, `XMLReaderTest.LargeTextureAddressTest` | They allocate 2.4 GB and over 2 GB on purpose. QNX commits memory when it is allocated, and the VM had 2 GB | Pass with `--ram=6G` |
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
| 17, with the six driving tests | ✅ 17 passed (6 GB VM, December 12) |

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
| Our loop's statistics | `cat /dev/mujoco/quadruped/stats` | ✅ ticks, overruns, missed and rejected commands, watchdog kills and a jitter histogram (`build/demo-qnx-x86_64.txt`). These are mjrt's own statistics from inside a VM, not a measure of QNX |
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
| `test_hexapod_stands_up_and_walks` | From lying down, the six-legged robot has walked more than 1.2 m after 10 s, straight and level | ✅ (QNX) |
| `test_balancer_gets_up_and_balances` | The two-wheeled robot gets up off its bumper (14° lean) and is upright after 10 s | ✅ (QNX) |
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
**30 passed** (the first 11 of section 5.3 and these 19).

### 6.2 On QNX: the viewer and `scripts/demo.sh`

| Check | How | Result |
|---|---|---|
| The playground runs | `ls /dev/mujoco`; `slmctl`; `pidin` | ✅ `playground` next to the two scenes; `mjrt-playground` and `ctl-playground` under SLM; `ctl_lua` at `35f` as uid 1001 |
| Lua code edited in the viewer runs on QNX | Viewer, Run on QNX | ✅ the pendulum example swings up and holds at 3.142 rad |
| A syntax error | Viewer and `demo.sh` | ✅ `lua error: controller.lua:1: 'end' expected near 'en' (still running the previous code)`; the line is highlighted in the editor |
| A runtime error | Viewer and `demo.sh` | ✅ `SAFE ACTION ENGAGED: controller asked for it (it has no valid command)`; the fixed code takes control back (`safe action released`) |
| A new model | Viewer (examples menu) and `demo.sh` | ✅ `model ok: arm (nq 2, nv 2, nu 2); mjrt restarts to run it`; SLM restarts mjrt with it, `ctl_lua` reconnects, the 3D view loads the new model |
| Describe a robot (a scripted preview, no AI model) | Viewer, descriptions typed or clicked | ✅ each of the five prepared robots was written into the editor, compiled on QNX and ran under its own code; a description that fits none ("pizza") builds nothing, and "a robot dog" points to the Quadruped tab |
| A broken model | Viewer and `demo.sh` | ✅ `model error: XML parse error … Line number=1` (or MuJoCo's own message); the old model keeps running |
| A timestep out of range | Viewer, `timestep="0.05"` | ✅ `model error: timestep 0.05 s is outside the playground's 1 .. 20 ms (1000 .. 50 Hz)` |
| Kill, Hang, NaN, Crash, Escape on the playground | `demo.sh` and the viewer | ✅ as for the other scenes; after Kill, SLM restarted `ctl_lua` in 0.56 s and it reloaded the code |
| Uploads only from loopback | `curl -X PUT` to the VM's own address, then through the tunnel | ✅ 403 from the network; through the tunnel: 404 for another name, 413 for 40 KB |
| Your own C controller | `scripts/run-own.sh` with `controllers/ctl_template.c` and `models/play/arm.xml` | ✅ compiled with `qcc`, running as `ctl_own_mine` at `35f`, uid 1001; the `mine` tab appears in the viewer without reloading the page, and goes away after `--stop` |
| Policy recorded with the Playground | `--secpol=open` image, `demo.sh --learn` and a redeploy | ✅ one addition: `allow_attach mjrt_t { /dev/mujoco/playground }`; review passes ([`qnx/secpol-qemu-x86_64/`](../qnx/secpol-qemu-x86_64)) |
| The Playground under the enforced policy | `--secpol=secure` image, `demo.sh` | ✅ `ctl_lua` in `ctl_t__run`; the whole demo passes; hot reload still works after the lockdown; Escape from `ctl_lua`: `open(secret)=Permission denied open(/etc/passwd)=ALLOWED connect(net)=Operation not permitted`; stop and redeploy leave no process behind |

The QNX run found one gap, now closed: mjrt accepted any timestep of at least 1 ms, so a typo
(`5.002`) would have made a playground loop that ticks every 5 s. It now takes 1 to 20 ms.

### 6.3 Blocks: `pytest tests/test_blocks.py`, and `npm test` in `web/`

The block canvas writes a model and a Lua controller. These tests run what it writes with the real
`ctl_lua` in the loopback harness, and drive it as the viewer's Drive panel does.

| Test | Passes when | Result |
|---|---|---|
| `test_rover_drives_turns_and_stops` | 0.8 m back in a straight line, a turn to the left on the spot, back again in the new direction, then still | ✅ |
| `test_starter_crosses_its_course_and_stops_the_clock` (3 cases) | The rover (at both speeds) and the six-legged walker go over the ramp and through the gate, upright, and the time they report is right within 0.15 s | ✅ 3/3 |
| `test_clock_stops_only_once` | Through the gate, back, and through it again: one time reported | ✅ |
| `test_walker_stands_up_walks_turns_and_sidesteps` | From lying down: each moves it the right way, level throughout | ✅ |
| `test_three_wheeler_turns_on_the_spot` | It turns by more than 100° and stays within 20 cm | ✅ |
| `test_three_wheeler_finds_the_way_out_of_its_maze` (2 cases) | Straight on, left, and out through the gate, at both speeds | ✅ 2/2 |
| `test_hinge_swings_as_set` | The walker's tail follows its set motion within 15% for 6 s | ✅ |
| `test_only_code_that_says_so_can_be_driven` | Code without `drives = true` can't be driven, as before; code with it gets every command in `s.drive` | ✅ |
| `test_starter_files_load_within_the_limits`, `test_starter_files_are_what_the_canvas_makes` | [`models/blocks/`](../models/blocks) loads, fits the protocol, and is exactly what the canvas writes today | ✅ 2/2 |
| `test_robots_climb_what_the_canvas_says` | 22 kinds of robot, each in front of the steepest ramp and the highest step, bump and tiles that the canvas promises, at both speeds: over it, upright | ✅ 176/176 on Linux; a sample of 16 on QNX |
| `test_random_designs_run_and_stay_up` | 200 random robots that the canvas accepts, two thirds of them moved, resized or turned after they were put together: they load, fit the protocol and drive on a flat floor. Those without a warning stay upright | ✅ 200/200 on Linux; a sample of 15 on QNX |
| `test_random_courses_load_and_run` | 60 random robots with random courses: the code keeps running and nothing blows up | ✅ 60/60 on Linux; a sample of 6 on QNX |

On QNX: `deploy-qemu.sh --loopback`, December 13, **56 passed** (21 of section 1, the 19 of 6.1 and
these 16), on a smaller VM with 2 CPUs and 2 GB.

`npm test` checks the canvas's own rules without a browser (15 tests): where blocks snap, that parts
stay in touch with their neighbors (150 random robots, up to 40 changes to each), each reason for
refusing a place, each message that stops or warns about a design, and that a design survives being
saved and read back, however broken the file is.

Arms on hinges can tip a robot over, so the canvas works out how far their weight gets and whether
they reach the floor. Besides the tests above, that rule got one larger check, whose script is not in
this repository. It made difficult robots, with heavy parts on one to three hinges. Of the ones that
the canvas has no warning for, 6,000 on wheels and 400 with legs drove and turned for 18 s in
simulation, and none fell over. Whether an arm goes into the floor was compared with MuJoCo's own
geometry on 3,600 robots, and the two agreed on all.

In the viewer, with the mouse, on QNX:

| Check | Result |
|---|---|
| From an empty canvas: a rover and a course, Run on QNX, drive it to the gate | ✅ `Finished in 6.4 s` in the event log and in the viewer |
| The six-legged walker over its ramp, then a turn and a sidestep | ✅ upright |
| The three-wheeler out of its maze | ✅ `Finished in 9.2 s` |
| Places that don't fit, and designs that can't work | ✅ the reason is shown, and Run on QNX is off |
| Undo, redo, drag, copy, turn, resize; switch tabs and come back; reload the page | ✅ the design is still there |
| Code of your own in the editor | ✅ the canvas asks before it replaces it |

## 7. The stress test

### 7.1 Where the quadruped gives way: `python host/stress_map.py`

The Python reference: the stance controller with its own, unloaded model, and
[`host/mjrt_ref/env.py`](../host/mjrt_ref/env.py), the same physics as
[`mjrt/env.c`](../mjrt/env.c). "Down" is the torso below 0.27 m (it stands at 0.31 m) or tilted by
more than about 25° for 0.3 s.

**Weight added at 0.5 kg/s until it goes down:**

| condition | down at |
|---|---|
| dry floor | 19.1 kg |
| wet floor | 20.2 kg |
| ice | 20.1 kg |
| wind 15 m/s from the side, gusts | 18.9 kg |
| storm (the same wind, wet floor) | 19.8 kg |
| storm on ice | 21.5 kg |

What gives way is the posture, not the motors' peak torque. Under a load it was never told about,
the robot leans back, the hind legs carry more and more of it, and at about 0.27 m they fold until
the shins rest on the floor. A slippery floor hardly matters for standing still.

**A fixed load, held for 180 s** (hottest motor at the end):

| load | 25 °C | 45 °C | 60 °C |
|---|---|---|---|
| 10 kg | holds (57 °C) | holds (76 °C) | holds (90 °C) |
| 12 kg | holds (66 °C) | holds (85 °C) | holds (99 °C) |
| 14 kg | holds (79 °C) | holds (98 °C) | holds (112 °C) |
| 15 kg | holds (89 °C) | holds (108 °C) | down after 137 s |
| 16 kg | holds (104 °C) | down after 127 s | down after 89 s |
| 17 kg | down after 30 s | down after 30 s | down after 30 s |
| 18 kg | down after 7 s | down after 7 s | down after 7 s |
| 20 kg | down after 3 s | down after 3 s | down after 3 s |
| 25 kg | down after 1 s | down after 1 s | down after 1 s |

So 16 kg is fine on a cool day, and too much at 45 °C: the hind knees heat up until their torque is
limited. From 17 kg the posture fails first, at any temperature.

**Gusting wind for 20 s, without a load** (distance moved):

| floor, wind | 10 m/s | 15 m/s | 20 m/s | 25 m/s | 30 m/s |
|---|---|---|---|---|---|
| dry, from behind | up (0.0 m) | up (0.0 m) | up (0.1 m) | up (0.1 m) | up (0.2 m) |
| dry, from the side | up (0.0 m) | up (0.1 m) | down after 6 s | down after 2 s | down after 1 s |
| ice, from behind | up (0.0 m) | up (0.0 m) | up (0.4 m) | up (10.7 m) | up (64.6 m) |
| ice, from the side | up (0.1 m) | up (0.6 m) | up (56.6 m) | up (133.7 m) | up (218.1 m) |

On ice the gale cannot topple the robot, because the feet slide before it tips.

### 7.2 On QNX: `pytest tests/test_stress.py`

Drives the running quadruped through mjweb, as the viewer does. `deploy-qemu.sh --loopback` runs it
on the target; to run it by hand, set `MJRT_URL`.

| Test | Passes when | Result |
|---|---|---|
| `test_bad_commands_are_refused` (16 cases) | Out of range, NaN, unknown names: refused, and nothing changes | ✅ 16/16 |
| `test_ten_kilograms_hold_with_the_sag_of_the_reference` | Torso at 0.300 m ± 4 mm, as in the reference; back to its old height without the load | ✅ |
| `test_breaking_point_matches_the_reference` | Starting from 12 kg, plus 0.5 kg/s: down within 1.5 kg of the reference's 19.1 kg | ✅ held 18.6 kg, down at 19.1 kg |
| `test_it_stands_up_again_without_the_load` | After `env clear` and `reset` it stands at full height | ✅ |
| `test_storm_is_survived_and_a_side_gale_is_not` | Up after 10 s of `storm`; down within 10 s at 30 m/s from the side | ✅ |
| `test_on_ice_the_gale_slides_it_away` | Moved by more than 1 m, still standing | ✅ |
| `test_heavy_load_heats_the_knees_until_torque_is_limited` | A motor reaches 90 °C and is limited, then cools | ✅ |
| `test_a_dead_knee_brings_it_down` | Down, with zero torque on that motor | ✅ |

The heat result was repeated by hand on QNX: with 16 kg at 45 °C the robot went down after 127 s, as
in the reference, and at 25 °C it held for the full 180 s.

Changing the load costs the physics loop nothing we could measure: with 200 load changes in 20 s,
mjrt's average tick work was the same as without (our own statistics, in a VM).

On the image that enforces the security policy, `demo.sh` runs the whole stress test without a new
rule: it uses the `cmd` file that was already there.

## 8. Driving the robot dog

### 8.1 On QNX: `pytest tests/test_drive.py`

Drives the running quadruped through mjweb, as the viewer does. `deploy-qemu.sh --loopback` runs
it on the target after the stress tests.

| Test | Passes when | Result |
|---|---|---|
| `test_bad_commands_are_refused` (10 cases) | Too fast, NaN, extra or missing words: refused, and nothing changes | ✅ 10/10 |
| `test_the_limits_themselves_are_allowed` (7 cases) | `walk 1.2` and the other top speeds are accepted. (QNX reads "1.2" as a number one bit larger than the compiler's, so an exact comparison refused it) | ✅ 7/7 |
| `test_walks_at_full_speed` | 4 s at 1.2 m/s: more than 3.3 m ahead, upright | ✅ |
| `test_only_for_controllers_that_can_be_driven` | `walk` on the cart-pole is refused (501) | ✅ |
| `test_walks_forward_and_stops` | 4 s at 0.8 m/s: 2.3 to 3.6 m ahead, less than 0.2 m sideways; then it stands still | ✅ |
| `test_walks_backwards_sideways_and_turns` | Each moves it the right way, upright throughout | ✅ |
| `test_a_timed_walk_ends_by_itself` | It stops 1 s after the last renewal; renewals don't fill the log | ✅ |
| `test_jumps` | The body rises above 0.42 m (it stands at 0.31 m), and it lands standing | ✅ |
| `test_jumps_out_of_a_walk` | It leaps, lands and walks on | ✅ |
| `test_poses_are_not_a_collapse` | Sit, lie and wave reach their heights, no DOWN event, and it gets up again | ✅ |
| `test_walks_with_a_load_and_on_a_wet_floor` | 8 kg on its back, friction 0.5, 4 s at 0.5 m/s: more than 1.2 m ahead, upright | ✅ |
| `test_a_controller_crash_while_walking` | Safe action, restart, standing again, and it does not walk until told to | ✅ |
| `test_the_safe_action_stops_a_walk` | It sinks while mjrt holds the safe action, then gets up and goes on | ✅ |
| `test_a_fallen_robot_says_so` | Turned over by a push, it answers `walk` with "I have fallen over: reset me first" | ✅ |
| `test_unknown_terrain_is_refused` (3 cases) | Unknown names and extra words: refused | ✅ 3/3 |
| `test_terrain_comes_in_front_of_the_robot_and_leaves` | 0.6 m ahead, whichever way it faces; one terrain at a time; in front of it again after a reset; gone after `env clear` | ✅ |
| `test_walks_up_the_ramp_and_down_again` | 0.6 m/s: 25 cm up, across the top and down, upright, no DOWN event | ✅ |
| `test_stops_on_the_slope_survives_a_crash_there_and_walks_on` | It stands on the slope, the controller is killed, the new one stands it up there and walks on to the top | ✅ |
| `test_crosses_the_bumps_fast` | 1.2 m/s over three humps and twenty uneven slabs, upright, no DOWN event | ✅ |
| `test_jumps_on_top_of_the_ramp` | It jumps and lands standing, 25 cm above the floor | ✅ |
| `test_a_collapse_on_top_of_the_ramp_is_seen` | 35 kg up there: DOWN, although the torso is higher than when it stands on the floor | ✅ |

`scripts/demo.sh` starts with a walk, a leap out of it (the body rose to 0.50 m), a curve, the poses,
the ramp (the torso at 0.53 m on top) and the bumps.
It passes on the plain image and on the one that enforces the security policy, without a new rule.

### 8.2 What the Python reference can do

Single runs of [`host/mjrt_ref/quadruped.py`](../host/mjrt_ref/quadruped.py), to show where the limits are:

| Scenario | Result |
|---|---|
| Jump, standing | The body rises to 0.48 m, about 0.4 s in the air, and lands upright |
| Jump while walking at 0.5, 1.0 and 1.2 m/s, sideways, and turning | Lands upright and walks on |
| Jump with 3 and 6 kg on its back | Rises to 0.49 and 0.48 m, lands upright |
| Jump with 10 kg | Barely leaves the ground, stays upright |
| Pushes of 8 N/kg for 100 ms from eight directions, while walking at 0.8 m/s | All survived |
| Walking at 0.6 m/s with 15, 18, 20 and 22 kg put on just before the first step | Walks |
| Walking and jumping on ice (friction 0.1) | Falls over |
| 36 random sequences of commands on the flat floor, 28 s each | Upright at the end of all 36 |
| The same with the ramp; with the bumps | Upright at the end of 33; of 35 |
| Over the ramp at 0.6 m/s, 30 starts up to 20 degrees off its line; at 1.2 m/s | 30 of 30; 30 of 30 |
| Over the bumps, the same | 30 of 30; 30 of 30 |
| Straight over the ramp on a wet floor (friction 0.5), 5 starts each at 0.3, 0.6, 0.9 and 1.2 m/s | 5, 4, 1 and 2 of 5 stay upright: it slips when it goes fast |
| Stopping every 30 cm along the ramp or the bumps, then moving on in any direction, with 0 or 8 kg on its back: 400 runs | Upright in 393. Six walked sideways off the edge of the ramp; one fell on the bumps with 8 kg |
