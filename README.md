# mjrt: MuJoCo robot physics, running in real time on QNX 8.0

**MuJoCo is where robots learn. QNX is where robots run. mjrt puts them on the same OS.**

mjrt ports [MuJoCo](https://github.com/google-deepmind/mujoco) 4.1.0, Google DeepMind's physics
engine for robotics and physical AI, to **QNX 8.0**. It wraps it in a QNX-native real-time physics
server:

- A **QNX timer pulse** steps the simulation every 2 ms.
- Controllers are **separate, isolated processes** that talk to the physics over **native message
  passing**.
- Every scene is a directory under **`/dev/mujoco`** that you can `cat` and `echo` from the QNX
  shell.
- A browser viewer, **served by QNX itself**, lets you push the robot and inject faults, then
  watch QNX keep it under control.

Teams can test controllers and AI policies against real physics *under the real RTOS
scheduler* before the robot exists. And because MuJoCo is also a dynamics library, a QNX
controller can link it on the robot itself. The quadruped controller here does exactly that.

<!-- Hero screenshot of the viewer served from QNX in QEMU: added after the QNX run. -->

| | |
|---|---|
| **Category** | Open-Source Ports |
| **QNX version** | QNX SDP 8.0 |
| **Target** | QEMU x86_64 (made with `mkqnximage`), on Windows 11 through WSL 2. The port also has an aarch64le variant |
| **Toolchain** | `qcc`/`q++` (GCC 12) with libc++, CMake, the qnx-ports `build-files` structure |
| **Upstream** | [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) 4.1.0, Apache-2.0, fetched by URL |
| **Port** | [`ports/mujoco/`](ports/mujoco): proposed to [qnx-ports/build-files](https://github.com/qnx-ports/build-files) as `ports/mujoco` |
| **License** | [Apache-2.0](LICENSE) |

## What it does

```mermaid
flowchart LR
  subgraph qnx["QNX 8.0"]
    timer["timer_create()<br/>SIGEV_PULSE every 2 ms"] -->|pulse| phys
    subgraph mjrt["mjrt: root, SCHED_FIFO 40, pinned, mlockall"]
      phys["physics thread<br/>mj_step()"]
      rm["resource manager<br/>/dev/mujoco/scene/*"]
    end
    ctl["controller process<br/>user1, SCHED_FIFO 35,<br/>locked-down secpol type"] -->|"MsgSend: command"| rm
    phys -->|"MsgReply: sensors, next tick"| ctl
    web["mjweb: qnxuser<br/>HTTP + Server-Sent Events"] -->|"read / write"| rm
    shell["QNX shell<br/>cat, echo"] -->|"read / write"| rm
    slm["SLM"] -.->|"restarts"| ctl
  end
  browser["browser<br/>three.js viewer"] <-->|"HTTP :8080"| web
```

1. **The physics runs on QNX.** `mjrt` loads a MuJoCo model and steps it from a `SIGEV_PULSE`
   timer, on a `SCHED_FIFO` thread pinned to one CPU with its memory locked.
2. **Controllers live in their own processes.** Each tick a controller sends its command with
   `MsgSend()` and stays blocked. mjrt keeps the receive ID and **replies from the physics
   thread with the next tick's sensors** (deferred `MsgReply()`). QNX runs the thread that
   receives the command at the controller's priority, and the controller's loop is clocked by
   the physics.
3. **Faults are survivable.** A controller that misses deadlines, sends NaN, hangs, crashes or is
   killed gets the scene's **safe action** on the next tick. The quadruped sinks gently on its
   damped joints, the way real legged robots fail safe. mjrt's watchdog kills a hung controller,
   **SLM** restarts it, and the robot stands back up.
4. **Controllers are contained.** They run as an unprivileged user. Under a **QNX security policy**
   they lock themselves into a type that can use their connection to mjrt and nothing else: no
   files, no network ([`docs/SECURITY.md`](docs/SECURITY.md)).
5. **Two scenes, two kinds of control:**
   - A 12-joint quadruped held up by a model-based stance controller. It links MuJoCo on QNX and
     uses its own internal model (`mj_forward` → gravity and Coriolis terms) plus PD control.
   - A cart-pole swung up and balanced by a small neural network policy trained on a laptop
     (cross-entropy method, no GPU), running as plain C on QNX.

How one tick works, and why the protocol is shaped this way: [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

Everything is also a file: `/dev/mujoco` is a resource manager, so the QNX shell works on the
simulation directly:

```sh
ls /dev/mujoco/quadruped
cat /dev/mujoco/quadruped/qpos                        # joint positions
cat /dev/mujoco/quadruped/stats                       # our loop's timing, misses, restarts
echo "0 80 0 100" > /dev/mujoco/quadruped/push/torso  # 80 N sideways for 100 ms
echo "fault kill" > /dev/mujoco/quadruped/cmd         # kill the controller; watch SLM bring it back
slog2info | grep mjrt                                 # the same events, in the QNX system log
```

## QNX features it uses

| Feature | Used for | Code |
|---|---|---|
| Timers with pulse events, channels | The 500 Hz physics clock | [`mjrt/physics.c`](mjrt/physics.c) |
| Message passing, deferred `MsgReply()`, unblock handling | Lock-step controller protocol | [`mjrt/resmgr.c`](mjrt/resmgr.c), [`controllers/ctl_common.c`](controllers/ctl_common.c) |
| Resource manager framework (`iofunc`, `secpol_resmgr_attach()`) | `/dev/mujoco` | [`mjrt/resmgr.c`](mjrt/resmgr.c) |
| `SCHED_FIFO`, `ThreadCtl(_NTO_TCTL_RUNMASK)`, `mlockall()`, `ClockCycles()` | Deterministic loop and our own timing statistics | [`mjrt/physics.c`](mjrt/physics.c), [`mjrt/main.c`](mjrt/main.c) |
| System Launch and Monitor (SLM) | Start order, supervision, restarts | [`qnx/slm-mjrt.xml`](qnx/slm-mjrt.xml) |
| Security policies (`secpol`, `secpolgenerate`) | Per-component types; controller lockdown | [`docs/SECURITY.md`](docs/SECURITY.md) |
| `slog2` | Event log, readable with `slog2info` | [`mjrt/events.c`](mjrt/events.c) |
| Tracelogger user events | Our loop in the System Profiler: pulse → step → reply | [`mjrt/mjrt_trace.h`](mjrt/mjrt_trace.h), [`qnx/mjrt-trace.sh`](qnx/mjrt-trace.sh) |

[`docs/QNX_EVIDENCE.md`](docs/QNX_EVIDENCE.md) maps every QNX API call to its file and function.

## Results

- **The controllers behave on MuJoCo's C library exactly as designed.** Their C sources, compiled
  unchanged against MuJoCo 4.1.0 built with the port's options, match the Python reference
  implementations within 1e-6:
  - the quadruped stands up from lying down and survives 100 ms pushes of up to 8 N/kg from five
    directions between front and back (10 N/kg sideways topples it, as in the reference);
  - the cart-pole swings up in under 3 s and holds;
  - two runs of the same scenario end bit-identical.

  `deploy-qemu.sh --loopback` repeats these tests with the C side running on QNX.
- **MuJoCo's own unit tests on QNX:** pass/fail counts, the full push map and the policy's evaluation
  are in [`docs/TEST_RESULTS.md`](docs/TEST_RESULTS.md).
- **Porting notes:** [`docs/PORTING.md`](docs/PORTING.md). It covers why the port turns LTO off and
  adds `-ffp-contract=off` back for QCC, and the four small patches: QNX has no per-thread locales,
  MuJoCo's CMake package asks for OpenGL that QNX doesn't have, `localtime_r()` is chosen by a
  macro QNX doesn't define, and the OpenGL loader uses `dl_iterate_phdr()`.

Per the hackathon rules there are **no benchmarks of QNX and no comparisons with other operating
systems** here. The timing numbers are only our own software's statistics, measured inside a
virtual machine.

## Run it

### On QNX in QEMU (Windows 11 + WSL 2)

First, in a browser:

1. Request the free non-commercial license for QNX SDP 8.0 at [qnx.com/getqnx](https://www.qnx.com/getqnx)
   (it needs a myQNX account). When it's ready, accept it and deploy it to yourself in the
   [myQNX License Manager](https://www.qnx.com/account/dashboard/).
2. Download the QNX Software Center installer for **Linux hosts**, `qnx-setup-<version>-linux.run`,
   from [myQNX downloads](https://www.qnx.com/download/group.html?programid=29178). The SDP runs
   inside WSL, so it needs the Linux version.

```powershell
wsl --install -d Ubuntu-24.04
```

In WSL, with this repository cloned to `~/mjrt`:

```bash
cd ~/mjrt
bash scripts/setup-wsl.sh        # QEMU, libvirt bridge, build tools, Node.js, Python venv; then: wsl --shutdown, reopen
bash scripts/install-qnx-sdp.sh /mnt/c/Users/<you>/Downloads/qnx-setup-*-linux.run   # QNX SDP 8.0 into ~/qnx800
source ~/qnx800/qnxsdp-env.sh
scripts/build-all.sh             # muslflt + MuJoCo 4.1.0 + mjrt + viewer, staged in build/stage-x86_64

mkdir -p ~/qnx-vm && (cd ~/qnx-vm && mkqnximage --type=qemu --arch=x86_64 --cpu=4 --ram=6G --run=-h)   # QNX boots in the background; keep this terminal open
scripts/deploy-qemu.sh --image-dir ~/qnx-vm --tunnel
```

Then open **http://localhost:8080** in Windows. `scripts/demo.sh` drives every push and fault
from a second terminal.

Two more checks run on the target:

- `scripts/build-all.sh --tests` with `deploy-qemu.sh --tests` copies MuJoCo's unit tests there;
  run them with `qnxtests.sh`.
- `deploy-qemu.sh --loopback` runs the controllers against the Python reference, with the C side
  on QNX.

With security policies: [`docs/SECURITY.md`](docs/SECURITY.md).

### Without QNX (viewer development only)

`host/mock_mjrt.py` runs the same models with MuJoCo's Python bindings and serves the same HTTP
API, so the viewer can be developed on any PC. It is **not QNX**: the viewer shows a **MOCK**
badge, and none of its numbers say anything about QNX.

```bash
python -m pip install -r host/requirements.txt
npm --prefix web ci && npm --prefix web run build
PYTHONPATH=host python host/mock_mjrt.py --port 8091 --web web/dist
```

## Repository

| Path | What |
|---|---|
| [`ports/mujoco/`](ports/mujoco) | The MuJoCo port in qnx-ports `build-files` format: makefiles, toolchain, the patches, `qnxtests.sh`, README |
| [`mjrt/`](mjrt) | The physics server: timer and step loop, `/dev/mujoco` resource manager, events, state export |
| [`controllers/`](controllers) | Quadruped stance controller (links MuJoCo), neural cart-pole policy, shared client code |
| [`mjweb/`](mjweb) | Small C web server: the viewer's files, a JSON API, Server-Sent Events at 60 Hz |
| [`web/`](web) | The viewer: TypeScript, three.js, Vite |
| [`qnx/`](qnx) | SLM configuration, start/stop/trace scripts, security policy fallback |
| [`models/`](models) | The two scenes (original models), the policy's weights |
| [`host/`](host) | Policy training, Python reference controllers, the push map, the mock |
| [`scripts/`](scripts) | WSL setup, build, deploy, demo, security policy review, the QNX API map generator |
| [`tests/`](tests) | Loopback tests (controllers vs references), policy review tests, C compile check |
| [`docs/`](docs) | Architecture, porting notes, security, QNX evidence map, test results, the codelab draft |

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) by Google DeepMind (Apache-2.0), built from
  upstream source with its own fetched dependencies.
- [qnx-ports/build-files](https://github.com/qnx-ports/build-files) for the port structure and
  [muslflt](https://github.com/qnx-ports/muslflt).
- [three.js](https://threejs.org) (MIT) for the viewer.
- The quadruped and cart-pole models are original to this project (Apache-2.0).
