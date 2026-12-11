# Test results

What has been tested, where, and what still has to run on QNX. Every result comes from a
command in this repository, given with it, so anyone can reproduce it.

✅ passed · ⏳ not run yet

QNX runs: QNX SDP 8.0.0 (`com.qnx.qnx800` 8.0.0.00141), image made with `mkqnximage
--type=qemu --arch=x86_64 --cpu=4 --ram=6G`, QEMU with KVM in WSL 2 (Ubuntu 24.04) on a
Windows 11 laptop, December 10, 2026. Raw outputs: `build/*-qnx-x86_64.txt` after a run.

## Summary

| Check | Where it ran | Command | Result |
|---|---|---|---|
| Controllers against the Python reference | Linux, GCC 12 (CI) | `pytest tests/test_loopback.py` | ✅ 11/11 |
| The same, with the C side running on QNX | QNX 8.0, QEMU x86_64 | `scripts/deploy-qemu.sh --loopback` | ✅ 11/11 |
| MuJoCo's own unit tests on QNX | QNX 8.0, QEMU x86_64 | `qnxtests.sh` | ✅ 66/66 binaries, 3,335/3,335 tests |
| mjrt on QNX: push, kill, hang, NaN, crash, escape | QNX 8.0, QEMU x86_64 | `scripts/demo.sh` | ✅ (escape: see 5.4) |
| MuJoCo 4.1.0 builds for QNX | SDP 8.0, x86_64 | `scripts/build-all.sh --tests` | ✅ |
| C sources compile against the QNX APIs | Linux, GCC 12 (CI) | `tests/compile_check.sh` | ✅ 9 files, no warnings |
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

- **The QNX APIs.** [`tests/compile_check.sh`](../tests/compile_check.sh) compiles all nine C
  files of mjrt, the controllers and mjweb with GCC 12.2 (`-Wall -Wextra -Wshadow`). It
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
