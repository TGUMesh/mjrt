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

![The mjrt viewer, served by QNX 8.0: the quadruped standing under its controller, the real-time loop at 500 Hz, the event log and /dev/mujoco](docs/codelab/viewer.png)

*The viewer as served by `mjweb` on QNX 8.0 in QEMU. Physics, controller and web server all run on QNX; the browser only draws. The loop numbers are mjrt's own, measured in a VM: not a benchmark of QNX.*

| | |
|---|---|
| **Category** | Open-Source Ports |
| **QNX version** | QNX SDP 8.0 |
| **Target** | QEMU x86_64 (made with `mkqnximage`), on Windows 11 through WSL 2. The port and mjrt also build for aarch64le (built, not run on a target) |
| **Toolchain** | `qcc`/`q++` (GCC 12) with libc++, CMake, the qnx-ports `build-files` structure |
| **Upstream** | [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) 4.1.0, Apache-2.0, fetched by URL |
| **Port** | [`ports/mujoco/`](ports/mujoco), in the layout of [qnx-ports/build-files](https://github.com/qnx-ports/build-files); offered upstream in [qnx-ports/build-files#389](https://github.com/qnx-ports/build-files/pull/389) |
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
3. **Faults are survivable.** When a controller crashes, is killed or sends NaN, mjrt applies the
   scene's **safe action** on the next tick; when it hangs or runs late, after three missed ticks.
   The quadruped sinks gently on its damped joints, the way real legged robots fail safe. mjrt's
   watchdog kills a hung controller, **SLM** restarts it, and the robot stands back up.
4. **Controllers are contained.** They run as an unprivileged user, so root's files are out of
   reach. Under a **QNX security policy** they lock themselves into a type that can use their
   connection to mjrt and no other private service: no network
   ([`docs/SECURITY.md`](docs/SECURITY.md)).
5. **Two scenes, two kinds of control:**
   - A 12-joint robot dog that stands, walks, turns, jumps and sits on command
     ([Drive the robot dog](#drive-the-robot-dog)). Its controller links MuJoCo on QNX and works
     out from its own internal model, every tick, how hard each foot has to push.
   - A cart-pole swung up and balanced by a small neural network policy trained on a laptop
     (cross-entropy method, no GPU), running as plain C on QNX.

   A third scene, the **Playground**, runs the robot and the obstacle course that *you* put
   together from blocks, or *your* model and *your* code: see [Build your own](#build-your-own).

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

## Drive the robot dog

In the viewer's Quadruped tab, hold **W A S D** or the arrow keys, or the buttons of the **Drive**
panel. Shift with left or right steps sideways, **J** jumps and **F** switches to the fast trot.
The panel also makes it sit, wave a paw, lie down and stand up.

![The robot dog in mid-jump on QNX 8.0, all four feet off the ground, with the Drive panel on the left](docs/codelab/dog.png)

*A leap out of a walk, served by QNX 8.0 in QEMU and paused in the air.*

Nothing is an animation. mjrt passes the command on with the next state, and the controller turns
it into twelve motor torques, 500 times a second. Walking is a trot: one diagonal pair of legs
carries the robot and keeps it level while the other pair swings to the next step. For a jump it
crouches, pushes off, tucks its legs and lands on them. Because it is physics, the stress test
applies: it walks with 8 kg on its back on a wet floor, and slips on ice.

**Ramps and bumps.** Under **Ground** in the Stress test panel, put a ramp or a field of bumps in
front of the robot and walk over it. The ramp climbs 25 cm at 12 degrees, and the bumps are up to
4 cm high. Nobody tells the controller: it has no map and no camera. It works out how high and how
steep the ground is from where its feet touch it, steps on that plane and leans with it. It can
stop, turn and jump up there, and gets up again on the slope after a crash. It has limits, too: it
slips on a wet ramp at speed, and it can walk off the edge.

![The robot dog walking up the ramp on QNX 8.0](docs/codelab/ramp.png)

*Up the ramp, served by QNX 8.0 in QEMU.*

From the QNX shell:

```sh
echo "walk 0.5" > /dev/mujoco/quadruped/cmd           # m/s; walk <forward> [left] [turn, rad/s] [seconds]
echo "walk 0.5 0 0.8" > /dev/mujoco/quadruped/cmd     # a curve to the left
echo "jump" > /dev/mujoco/quadruped/cmd               # also: sit, wave, lie, stand
echo "stop" > /dev/mujoco/quadruped/cmd
echo "terrain ramp" > /dev/mujoco/quadruped/cmd       # or bumps, or flat
```

The viewer asks for one second of walking at a time and renews it while the key is down, so the
robot stops by itself if the browser goes away. How the controller works:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md#driving-the-quadruped).

## Stress it until it breaks

The viewer's **Stress test** panel changes the world around the quadruped while it runs. The
controller is never told. Like a real robot's, it only sees the joints and the torso move.

![The stress test on QNX 8.0: about 20 kg of plates on the quadruped's back, its hind legs have given way, and the banner says Broke at 20.3 kg](docs/codelab/stress.png)

*The stress test, served by QNX 8.0 in QEMU: 20.3 kg of plates, and the hind legs have given way.*

| Control | What mjrt changes | What happens |
|---|---|---|
| **Weight** | Real mass and inertia on the torso | 10 kg: it sags 1 cm and holds. Adding weight steadily, it sits down at about 19 to 20 kg |
| **Wind** | Drag on the torso and its load, in gusts | It stands through gusts around 15 m/s. From 20 m/s, wind from the side blows it over |
| **Floor** | The friction coefficient: dry, wet, ice | On ice a gale doesn't topple it: it slides away, still standing |
| **Heat** | A temperature model per motor that limits a hot motor's torque | 16 kg holds at 25 °C, and goes down after about two minutes at 45 °C |
| **Break a knee** | That motor gives no torque | It goes down at once |

There is no scripted breaking point. The physics decides, and the robot goes down at the load the
Python reference predicts: 19.1 kg in both, with weight added at 0.5 kg/s
([`docs/TEST_RESULTS.md`](docs/TEST_RESULTS.md#7-the-stress-test)). The models are simple on
purpose: no water is simulated, only a wet floor's friction, and the motor constants are
illustrative, not a datasheet's ([`mjrt/env.c`](mjrt/env.c)).

It all works from the QNX shell too:

```sh
echo "load 10" > /dev/mujoco/quadruped/cmd            # kg on its back
echo "load ramp 0.5" > /dev/mujoco/quadruped/cmd      # half a kilogram more every second, until it goes down
echo "wind 15 90 0.5" > /dev/mujoco/quadruped/cmd     # m/s, direction, gusts; also: storm
echo "floor ice" > /dev/mujoco/quadruped/cmd
echo "heat 45" > /dev/mujoco/quadruped/cmd            # air temperature, C
echo "motor FL_knee 0" > /dev/mujoco/quadruped/cmd    # a dead knee
cat /dev/mujoco/quadruped/env                         # all of it, with the motor temperatures
echo "env clear" > /dev/mujoco/quadruped/cmd
```

## Build your own

**With blocks.** In the viewer's Playground tab, **Build with blocks** opens a canvas. Put wheels,
legs, powered hinges and shapes on a body, lay out a course of ramps, steps, rough tiles, walls and
loose balls, and press **Run on QNX**. Then drive your robot to the finish gate with **W A S D**.

![The block canvas: a rover in front of a speed bump, a ramp, a platform, rough tiles, poles and a finish gate, with the settings of the selected ramp on the right](docs/codelab/blocks.png)

- **Parts snap on.** Click a block, then click where it goes. A ghost shows the place: orange if it
  fits, red with the reason if it doesn't. Drag to move, R to turn, Ctrl+Z to undo.
- **It tells you before it fails.** "Two wheels tip over: add a caster ball or another pair of
  wheels." The course blocks say how steep or high your robot can climb. Those limits were measured
  in simulation, and a test drives every kind of robot over them.
- **Nothing is hidden.** The canvas writes the same two files that you could write yourself, a MuJoCo
  model and a commented Lua controller. They are in the editor afterwards, to read and to change.
- **Three designs to start from:** a rover, a six-legged walker and a three-wheeler in a maze.

Four-legged and self-balancing robots are not among the parts: the controller that the canvas
writes would not keep them up.

![The rover driving up its ramp on QNX 8.0, with the Drive panel on the left and its Lua code in the editor below](docs/codelab/blocks-run.png)

*The rover from the canvas on its ramp, served by QNX 8.0 in QEMU and paused halfway up.*

**With code.** The viewer's Playground tab is an editor for a MuJoCo model
and a Lua controller. **Run on QNX** sends both to the target:

- **The model** goes to mjrt, which compiles it with MuJoCo and checks that it fits:
  - the controller protocol's size limits;
  - a timestep of 1 to 20 ms;
  - no `file=` or `<include>`, since mjrt runs as root and the text comes from a browser.

  A model that passes replaces the old one: mjrt exits and **SLM restarts it** with the new model.
  A model that fails is reported with MuJoCo's message and line, and the old one keeps running.
- **The code** runs in `ctl_lua`, a controller process like the others: `SCHED_FIFO`,
  unprivileged, and locked into the rule-less security type. Inside, Lua 5.4.7 calls your
  `control()` every physics tick, 500 times a second for the examples:
  - it runs in a sandbox: no files, no OS, no loading of other code, 16 MB of memory and an
    instruction budget per tick;
  - a syntax error is reported with its line, and the previous code keeps running;
  - an error while running sends the controller into **hold**: mjrt applies the scene's safe
    action until you fix the code. Kill, Hang and the other faults work here as well.

```lua
function control(s)            -- s.t, s.qpos[i], s.qvel[i], s.sensor[i] (1-based)
  local q, v = s.qpos[1], s.qvel[1]
  return { -20 * q - 2 * v }   -- one number per actuator
end
-- optional: function init(model) ... end   (model.nu, model.qpos["shoulder"], model.ctrl_max[i], ...)
-- optional: drives = true   (the viewer shows the Drive panel; s.drive = forward, left, turn)
```

Five examples, original to this project, are in [`models/play/`](models/play):
- a six-legged robot that stands up and walks (18 motors, a tripod gait, inverse kinematics for
  every foot);
- a two-wheeled robot that gets up off its bumper and balances while it rolls back and forth;
- a pendulum swung up by energy pumping with a motor too weak to lift it;
- a two-link arm drawing a circle (inverse kinematics plus gravity compensation);
- the cart-pole balanced by LQR gains computed with MuJoCo's own linearization.

**Describe a robot** (a preview): type "a six-legged robot that walks", and the panel writes the
robot's model and code into the editor and runs them on QNX. **There is no AI model behind it yet.**
It matches your words to one of the five examples above ([`web/src/builder.ts`](web/src/builder.ts)),
and says so when none fits. It shows how a code-writing model could plug in: everything after the
words, from MuJoCo's check on QNX to the sandbox the code runs in, is the real path.

![The Playground on QNX 8.0 with the Describe a robot preview: the six-legged walker it picked is walking, and its Lua code is in the editor](docs/codelab/builder.png)

Uploads are accepted only from `127.0.0.1`, which is where the SSH tunnel arrives. mjweb, which
serves the viewer to the network, refuses them from anywhere else
([`docs/SECURITY.md`](docs/SECURITY.md#the-playground)).

![The Playground on QNX 8.0: the pendulum example balanced upright by Lua code running in ctl_lua, with the editor, the joint angle chart and the controller's state](docs/codelab/playground.png)

*The Playground, served by QNX 8.0 in QEMU: the pendulum example's Lua code has swung it up and
holds it at π.*

**In C, next to the built-in scenes.** [`controllers/ctl_template.c`](controllers/ctl_template.c)
is an 84-line PD controller on the shared client code. [`scripts/run-own.sh`](scripts/run-own.sh)
compiles your copy with `qcc`, copies it and your model to the target, and starts an mjrt and the
controller for them. The new scene appears in the viewer as its own tab:

```bash
cp controllers/ctl_template.c my_ctl.c        # change control()
scripts/run-own.sh --model my_robot.xml --controller my_ctl.c --name mine --image-dir ~/qnx-vm
scripts/run-own.sh --stop --name mine --image-dir ~/qnx-vm
```

## QNX features it uses

| Feature | Used for | Code |
|---|---|---|
| Timers with pulse events, channels | The 500 Hz physics clock | [`mjrt/physics.c`](mjrt/physics.c) |
| Message passing, deferred `MsgReply()`, unblock handling | Lock-step controller protocol | [`mjrt/resmgr.c`](mjrt/resmgr.c), [`controllers/ctl_common.c`](controllers/ctl_common.c) |
| Resource manager framework (`iofunc`, `secpol_resmgr_attach()`) | `/dev/mujoco` | [`mjrt/resmgr.c`](mjrt/resmgr.c) |
| `SCHED_FIFO`, `ThreadCtl(_NTO_TCTL_RUNMASK)`, `mlockall()`, `ClockCycles()` | Deterministic loop and our own timing statistics | [`mjrt/physics.c`](mjrt/physics.c), [`mjrt/main.c`](mjrt/main.c) |
| System Launch and Monitor (SLM) | Start order, supervision, restarts, and the Playground's restart into a new model | [`qnx/slm-mjrt.xml`](qnx/slm-mjrt.xml) |
| Security policies (`secpol`, `secpolgenerate`) | Per-component types; controller lockdown | [`docs/SECURITY.md`](docs/SECURITY.md) |
| `slog2` | Event log, readable with `slog2info` | [`mjrt/events.c`](mjrt/events.c) |
| Tracelogger user events | Our loop in the System Profiler: pulse → step → reply | [`mjrt/mjrt_trace.h`](mjrt/mjrt_trace.h), [`qnx/mjrt-trace.sh`](qnx/mjrt-trace.sh) |

[`docs/QNX_EVIDENCE.md`](docs/QNX_EVIDENCE.md) maps every QNX API call to its file and function.

## Results

- **The controllers behave on MuJoCo's C library exactly as designed.** Their C sources, compiled
  unchanged against MuJoCo 4.1.0 built with the port's options, match the Python reference
  implementations (within 1e-6, except where noted):
  - the quadruped stands up from lying down and survives 100 ms pushes of up to 8 N/kg from five
    directions between front and back (10 N/kg sideways topples it, as in the reference);
  - the cart-pole swings up in under 3 s and holds;
  - walking, turning, jumping and sitting follow the reference within 2 cm over the whole run, and
    walking over the ramp and the bumps within 15 cm;
  - two runs of the same scenario end bit-identical.

  `deploy-qemu.sh --loopback` repeats these tests with the C side running on QNX.
- **The Playground's controller is tested the same way:** 19 tests run `ctl_lua` with the
  examples and with broken code (syntax and runtime errors, endless loops, a memory bomb, wrong
  return values, NaN, attempts to reach files or load code, hot reload). All pass with `ctl_lua`
  running on QNX, and the whole demo passes on the image that enforces the security policy.
- **Robots from blocks do what the canvas promises:** 16 tests run the models and the code it writes.
  The three designs get through their courses, 22 kinds of robot climb what the blocks say they
  can, and 200 random designs load and run. Those that the canvas has no warning for stay up while
  they drive on a flat floor. All 16 pass with `ctl_lua` on QNX, with a smaller sample of the climbs
  and the random designs.
- **The stress test breaks where the reference says:** 23 tests drive the running quadruped on QNX
  through weight, wind, ice, heat and a dead knee. The demo passes with it under the enforced
  security policy, with no new rule.
- **The robot dog does as it is told:** 38 tests drive it on QNX: walking in every direction,
  stopping, jumping, jumping out of a walk, the poses, walking under a load, the ramp and the
  bumps, and a controller killed in mid-walk and on the slope.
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

Then open **http://localhost:8080** in Windows. `scripts/demo.sh` drives every push, fault and
stress test from a second terminal. (The 6 GB are for MuJoCo's own unit tests: for everything else
`--ram=2G` is enough. Keep the 4 CPUs, because mjrt pins its physics threads to CPUs 1 and 2.)

Two more checks run on the target:

- `scripts/build-all.sh --tests` with `deploy-qemu.sh --tests` copies MuJoCo's unit tests there;
  run them with `qnxtests.sh`.
- `deploy-qemu.sh --loopback` runs the controllers against the Python reference and robots from the
  block canvas, with the C side on QNX, then the stress and driving tests against the running
  quadruped.

With security policies: [`docs/SECURITY.md`](docs/SECURITY.md).

### Without QNX (viewer development only)

`host/mock_mjrt.py` runs the same models with MuJoCo's Python bindings and serves the same HTTP
API, so the viewer can be developed on any PC. It is **not QNX**: the viewer shows a **MOCK**
badge, and none of its numbers say anything about QNX. Its Playground checks and swaps models but
does not run Lua code, so you can design a robot on the block canvas there, but not drive it.

```bash
python -m pip install -r host/requirements.txt
npm --prefix web ci && npm --prefix web run build
PYTHONPATH=host python host/mock_mjrt.py --port 8091 --web web/dist
```

## Repository

| Path | What |
|---|---|
| [`ports/mujoco/`](ports/mujoco) | The MuJoCo port in qnx-ports `build-files` format: makefiles, toolchain, the patches, `qnxtests.sh`, README |
| [`mjrt/`](mjrt) | The physics server: timer and step loop, `/dev/mujoco` resource manager, drive commands, the stress test, events, state export |
| [`controllers/`](controllers) | Quadruped controller: stand, walk, jump (links MuJoCo), neural cart-pole policy, the Playground's Lua runner, a C template for your own, shared client code |
| [`mjweb/`](mjweb) | Small C web server: the viewer's files, a JSON API, Server-Sent Events at 60 Hz |
| [`web/`](web) | The viewer and the block canvas ([`web/src/blocks/`](web/src/blocks)): TypeScript, three.js, Vite |
| [`qnx/`](qnx) | SLM configuration, start/stop/trace scripts, security policy fallback |
| [`models/`](models) | The two scenes (original models), the policy's weights, the Playground's examples, what the canvas makes of its three designs |
| [`host/`](host) | Policy training, Python reference controllers and stress test, the push and stress maps, the mock |
| [`scripts/`](scripts) | WSL setup, build, deploy, demo, your own scene, security policy review, the QNX API map generator |
| [`tests/`](tests) | Loopback tests (controllers vs references, the Playground, the block canvas), stress and driving tests for a running mjrt, policy review tests, C compile check |
| [`docs/`](docs) | Architecture, porting notes, security, QNX evidence map, test results, the codelab |

## Credits

- [MuJoCo](https://github.com/google-deepmind/mujoco) by Google DeepMind (Apache-2.0), built from
  upstream source with its own fetched dependencies.
- [qnx-ports/build-files](https://github.com/qnx-ports/build-files) for the port structure and
  [muslflt](https://github.com/qnx-ports/muslflt).
- [Lua](https://www.lua.org) 5.4.7 by PUC-Rio (MIT), built from its source into `ctl_lua`.
- [three.js](https://threejs.org) and [CodeMirror](https://codemirror.net) (MIT) for the viewer.
- The quadruped, cart-pole and Playground models are original to this project (Apache-2.0).
