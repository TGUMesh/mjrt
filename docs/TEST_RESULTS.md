# Test results

What has been tested, where, and what still has to run on QNX. Every result comes from a
command in this repository, given with it, so anyone can reproduce it.

✅ passed · ⏳ waiting for a run on QNX 8.0 (QEMU x86_64)

## Summary

| Check | Where it ran | Command | Result |
|---|---|---|---|
| Controllers against the Python reference | Linux, GCC 12 (CI) | `pytest tests/test_loopback.py` | ✅ 11/11 |
| The same, with the C side running on QNX | QEMU x86_64 | `scripts/deploy-qemu.sh --loopback` | ⏳ |
| MuJoCo's own unit tests on QNX | QEMU x86_64 | `qnxtests.sh` | ⏳ |
| mjrt on QNX: push, kill, hang, NaN, crash, escape | QEMU x86_64 | `scripts/demo.sh` | ⏳ |
| MuJoCo 4.1.0 builds for QNX | SDP 8.0 | `scripts/build-all.sh --tests` | ⏳ |
| C sources compile against the QNX APIs | Linux, GCC 12 (CI) | `tests/compile_check.sh` | ✅ 9 files, no warnings |
| MuJoCo 4.1.0 builds with the port's patches and CMake options | Linux, GCC 12 (CI) | ci.yml, `loopback` job | ✅ |
| The port's two patches apply to MuJoCo 4.1.0 | Linux, g++ 12 (CI) | `git apply` | ✅ |
| Security-policy review script | Linux (CI) | `pytest tests/test_secpol_review.py` | ✅ 6/6 |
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
- **The patches.** Both patches in [`ports/mujoco/patches`](../ports/mujoco/patches) apply
  cleanly to MuJoCo's `4.1.0` tag. With `0001`, `src/xml/xml.cc` compiles with g++ 12.2 both
  with and without `-D__QNX__`, with the same warnings as the unpatched file. With `0002`,
  `find_package(mujoco)` works on a machine with no OpenGL; without it, the loopback build
  stopped with "Could NOT find OpenGL".
- **The patch step.** The build applies the patches once, reports "already applied" on later
  builds, and stops with an error if a patch no longer applies.
- **The port's build.** MuJoCo 4.1.0, with the port's patches and options (AVX off, LTO off,
  tests off, GUI off, RPATH off), configures, builds and installs on Linux. That build is the
  MuJoCo the loopback tests link.
- **The viewer.** `npm run build` (TypeScript check, then Vite).

## 5. On QNX 8.0

To be filled in from the QEMU runs (README, "Run it"). These are pass/fail results. The only
timing is our own loop's, measured by our own code inside a virtual machine; it is not a
measure of QNX. MuJoCo's benchmark tests are not run.

### 5.1 Build: `scripts/build-all.sh --tests`

| Item | Result |
|---|---|
| `file build/stage-x86_64/bin/mjrt build/stage-x86_64/lib/libmujoco.so.*` | ⏳ |
| `build/qnx-facts-x86_64.txt`: `aligned_alloc()` in `<stdlib.h>`; `newlocale()`/`uselocale()` | ⏳ |
| MuJoCo test binaries built | ⏳ |

### 5.2 MuJoCo's unit tests: `qnxtests.sh` on the target

| Test binaries | Tests | Passed | Failed | Skipped |
|---|---|---|---|---|
| ⏳ | | | | |

Any failure is listed here with its cause.

### 5.3 The controllers on QNX: `scripts/deploy-qemu.sh --loopback`

The tests from section 1, with the C side on QNX and the Python reference on the PC.
They check that MuJoCo on QNX reproduces the reference trajectories, and that two runs on
QNX are bit-identical.

| Tests | Result |
|---|---|
| 11 | ⏳ |

### 5.4 mjrt on QNX: `scripts/demo.sh`

| Check | How | Result |
|---|---|---|
| Physics stepped by the QNX timer at 500 Hz | `cat /dev/mujoco/quadruped/info`; `pidin` shows the physics thread at priority 40 | ⏳ |
| Controller runs once per tick | `pidin`: controller REPLY-blocked on mjrt | ⏳ |
| Push: the robot holds | Viewer click, or `echo "0 80 0" > /dev/mujoco/quadruped/push/torso` | ⏳ |
| Kill: safe action on the next tick, SLM restart, robot stands again | `fault kill`; event log | ⏳ |
| Hang: watchdog kills it after 250 ms | `fault hang` | ⏳ |
| NaN: commands rejected, safe action until valid commands return | `fault nan`; `stats` | ⏳ |
| Crash: SLM restart | `fault crash` | ⏳ |
| Escape: files and network refused under the security policy | `fault escape` on the `--secpol=secure` image | ⏳ |
| Our loop's statistics | `cat /dev/mujoco/quadruped/stats` | ⏳ |
| Tracelogger capture of our loop | `mjrt-trace.sh 2` | ⏳ |
| The viewer is served by QNX | `http://localhost:8080` through `deploy-qemu.sh --tunnel` | ⏳ |
