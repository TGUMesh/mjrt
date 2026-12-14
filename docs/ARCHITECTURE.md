# Architecture

mjrt turns MuJoCo into a QNX service. One `mjrt` process runs per scene. Controllers are separate
processes that exchange one message with it per physics tick. Everything else (the shell, the web
viewer, SLM) works through the `/dev/mujoco` resource manager.

## Processes

| Process | Runs as | Scheduling | Threads | Role |
|---|---|---|---|---|
| `mjrt -n quadruped`, `mjrt -n cartpole` | root (`mjrt_t`) | physics thread `SCHED_FIFO` 40, pinned to CPU 1; resource-manager threads at their clients' priority | physics + a pool of 2–8 resmgr threads | Steps MuJoCo, owns `/dev/mujoco/<scene>` |
| `mjrt -n playground -R …` | root (`mjrt_t`) | the same, pinned to CPU 2 | the same | The same for the Playground's model, which `reload` can replace |
| `ctl_quadruped` | `user1` (`ctl_t`, then the run type) | `SCHED_FIFO` 35, CPU 1 | 1 | Quadruped controller; links MuJoCo for its own model of the robot |
| `ctl_policy` | `user1` (`ctl_t`, then the run type) | `SCHED_FIFO` 35, CPU 1 | 1 | Neural swing-up policy in plain C |
| `ctl_lua` | `user1` (`ctl_t`, then the run type) | `SCHED_FIFO` 35, CPU 2 | 1 | Runs the Playground's Lua code in a sandbox |
| `mjweb` | `qnxuser` (`mjweb_t`) | normal priority | 1 (`poll()` loop) | Serves the viewer, `/api`, Server-Sent Events; takes Playground uploads from `127.0.0.1` |
| `slm -n /dev/slm-mjrt` | root | — | — | Start order, supervision, restarts |

All of them are started by a separate SLM instance ([`qnx/slm-mjrt.xml`](../qnx/slm-mjrt.xml),
[`qnx/mjrt-start.sh`](../qnx/mjrt-start.sh)), so the system's own startup is never touched.

## One physics tick

The physics thread blocks in `MsgReceivePulse()` on a private channel. A `timer_create()` timer on
`CLOCK_MONOTONIC` sends it a pulse every period (2 ms: the model's timestep). Each pulse runs
`tick()` in [`mjrt/physics.c`](../mjrt/physics.c), holding the state lock:

1. **Command or safe action.** If the controller delivered a valid command since the last tick,
   it goes into `d->ctrl`. Otherwise the tick counts as missed and the last command stays. After
   more than `-M` (3) missed ticks in a row, after a rejected command, or with no controller
   connected, mjrt writes the scene's **safe action** instead: joint damping for the quadruped, a
   cart brake for the cart-pole. Every transition into or out of safe action is an event.
   Then each motor delivers what it can: a hot or broken one less than the command
   (see [The stress test](#the-stress-test)).
2. **Watchdog.** A controller that has sent nothing for `-W` (250) ms is killed with `SIGKILL`;
   SLM restarts it.
3. **Pushes.** Forces requested through `push/<body>` are added to `d->xfrc_applied` for their
   duration, and so is the stress test's wind.
4. **`mj_step()`.** MuJoCo advances the model by one timestep. It works in the `mjData` arena
   allocated at startup, so stepping does not call `malloc()`.
5. **Publish.** `qpos`, `qvel`, `ctrl`, sensors and body poses are copied into a snapshot. Readers
   (the shell, mjweb) only ever see snapshots, copied under the lock.
6. **Release the controller.** If a controller is waiting, it gets `MsgReply()` with the new
   state.
7. **Our own statistics.** `ClockCycles()` gives the tick's own duration, overruns (a tick longer
   than the period), and a histogram of how far each pulse arrived from its ideal time.

Tracelogger user events mark each stage (`MJRT_TR_TICK_BEGIN`, `STEP_DONE`, `REPLY`, `TICK_END`;
[`mjrt/mjrt_trace.h`](../mjrt/mjrt_trace.h)), so a `tracelogger` capture shows the loop in the
QNX System Profiler next to the kernel's own events.

## The controller protocol: deferred reply

```
controller                               mjrt
----------                               ----
open("/dev/mujoco/quadruped/ctl")  --->  resmgr thread: the caller becomes the scene's controller
MsgSend(STEP, no command)          --->  resmgr thread stores the rcvid, returns _RESMGR_NOREPLY
  (reply-blocked)                        ... physics thread, next pulse: mj_step()
                                   <---  MsgReply(rcvid, state k)
compute command k
MsgSend(STEP, command k)           --->  resmgr thread checks it (size, finite), stores it and the rcvid
  (reply-blocked)                        ... next pulse: apply command k, mj_step()
                                   <---  MsgReply(rcvid, state k+1)
```

The message layouts are in [`mjrt/mjrt_proto.h`](../mjrt/mjrt_proto.h): a request carries up to 32
commands and an optional note for mjrt's event log; a reply carries the tick, simulation time,
status bits, a one-shot fault request, `qpos`, `qvel` and sensor data.

Why this shape:

- **The controller is clocked by the physics.** It cannot run ahead or fall behind: it computes
  exactly once per tick, right after the step it needs.
- **Priorities follow the work.** The message arrives at a resmgr thread, which QNX runs at the
  sending controller's priority. The physics thread replies at its own.
- **mjrt never waits for a controller.** The physics thread only *replies*; it never blocks on a
  client. A slow controller just misses ticks.
- **Unblocking is safe.** If a controller is interrupted while reply-blocked (a signal, a timeout),
  the resource manager's unblock handler clears the stored rcvid and answers `EINTR`, so the
  physics thread never replies to a stale rcvid.
- **One controller per scene, one outstanding message.** A second `open()` of `ctl` gets `EBUSY`,
  and so does a second message before the reply.

The state lock is a `PTHREAD_PRIO_INHERIT` mutex. When a low-priority reader such as mjweb holds it
to copy a snapshot, it runs at the physics thread's priority until it lets go.

## `/dev/mujoco/<scene>`

| Node | Mode | Contents |
|---|---|---|
| `info` | r | Model sizes, rate, priorities, MuJoCo version |
| `model.json` | r | Geometry for the viewer, generated from `mjModel` at startup |
| `state` | r | Everything the viewer needs for one frame (JSON) |
| `qpos`, `qvel`, `ctrl`, `sensordata` | r | One line of numbers each |
| `stats` | r | Our loop's statistics: tick time, overruns, pulse timing histogram, missed and rejected commands, safe action, watchdog kills, restarts |
| `events` | r | The event log (also in `slog2info`) |
| `bodies` | r | Body names, for `push/` |
| `env` | r | The stress test: load, wind, floor, air and motor temperatures |
| `cmd` | w | `reset [key]`, `pause`, `resume`, `safe on/off`, `stats reset`, `fault kill/hang/nan/crash/escape/clear`; driving: `walk <vx> [vy] [turn] [seconds]`, `stop`, `jump`, `sit`, `lie`, `stand`, `wave`; the stress test's `load`, `wind`, `floor`, `terrain`, `heat`, `motor`, `storm`, `env clear` |
| `push/<body>` | w | `fx fy fz [ms]`: a force on that body, 100 ms by default |
| `ctl` | rw | The controller connection: open read/write, then `MsgSend()` |

The nodes are attached with `secpol_resmgr_attach()`, so a security policy can set their
permissions. Without a policy mjrt falls back to `resmgr_attach()`.

## Faults and recovery

| Fault | Injected by | What happens |
|---|---|---|
| Push | Click in the viewer, or `push/<body>` | The controller rejects the disturbance; strong pushes topple the robot |
| Kill | `fault kill`: mjrt sends `SIGKILL` | Safe action on the next tick; SLM restarts the controller; it waits 1.5 s for the robot to settle, then takes over from where the robot is |
| Hang | `fault hang`: the controller spins forever | Missed ticks → safe action; after 250 ms the watchdog kills it; SLM restarts it |
| NaN | `fault nan`: the controller sends NaN for 0.5 s | Every command is rejected → safe action; control resumes with the first valid command |
| Crash | `fault crash`: the controller raises `SIGSEGV` | Like kill: safe action, SLM restart |
| Escape | `fault escape` | The controller tries to read files and reach the network, and reports what was allowed ([`SECURITY.md`](SECURITY.md)) |

Fault requests reach the controller in its next reply, so they hit it mid-loop, just as real bugs
would.

## The stress test

[`mjrt/env.c`](../mjrt/env.c) changes the robot's world while it runs. The controller is not told:
the quadruped's keeps using its own, unloaded model of the robot.

- **Load.** `load <kg>` puts steel plates on the payload body (`-B torso:0.27`). The body's mass,
  centre of mass and inertia are combined with the plates' (parallel axes, then `mju_eig3()` for
  the new principal axes), and `mj_setConst()` updates the derived constants in a scratch `mjData`,
  so the running state is untouched. This happens only when the load changes. `load ramp <kg/s>`
  adds weight every 0.25 s until the robot goes down, and logs the breaking point.
- **Down.** The payload body below the height given with `-B`, or tilted by more than about 25°,
  for 0.3 s. At 0.27 m the quadruped's hind legs have given way. A robot that sinks because mjrt
  applies the safe action does not count.
- **Wind.** Drag `½ρC_dAv²` on the payload body's box and its load, from the side facing the wind.
  The speed gusts (an Ornstein-Uhlenbeck process with a fixed seed), falls off near the ground (a
  log profile), and is relative to the moving body. The legs' drag is left out.
- **Floor.** MuJoCo uses the larger friction of two touching geoms, so `wet` (0.5) and `ice` (0.1)
  cap the sliding friction of all of them. No water is simulated.
- **Terrain.** `terrain ramp` and `terrain bumps` move a body named `terrain_<name>` 0.6 m in front
  of the robot, facing the way it faces. `terrain flat` puts it away again. The bodies are part of
  the model (`mocap="true"`, so they are fixed in the world but can be placed while it runs) and
  wait below the floor. "Down" is then measured from the ground under the robot
  (`mju_rayGeom()`), so a collapse on top of the ramp counts.
- **Heat.** Each torque motor has a first-order temperature: heating with torque squared, cooling
  towards the air with a 60 s time constant. A third of full torque for ever settles 65 K above the
  air. The torque limit falls from 100% at 90 °C to zero at 130 °C. These constants are
  illustrative, not a datasheet's.

`env clear` restores the model's original values exactly. `reset` keeps the conditions but starts
with a cool robot. [`host/mjrt_ref/env.py`](../host/mjrt_ref/env.py) is the same in Python: the
mock runs it, and [`host/stress_map.py`](../host/stress_map.py) finds where the robot gives way.

## Driving the quadruped

[`mjrt/drive.c`](../mjrt/drive.c) takes the commands and moves nothing itself:

- A controller says that it can be driven with a flag in its messages (`MJRT_REQ_DRIVES`). For
  any other controller, `walk` and the rest fail with `ENOTSUP` (HTTP 501).
- The wanted speed is in every reply (`drive[3]`: forward, left, turn). The other commands
  (`action`) come once, with the next reply, as the injected faults do.
- `walk` with a time limit runs out by itself, in simulated time. That is the dead-man's switch:
  the viewer asks for 1 s and renews it every 0.3 s while a key is down.
- A reset clears the command, and so does a controller that disconnects. The one SLM starts next
  stands and waits for orders.
- A robot told to sit or lie down has not collapsed: the stress test's "down" is suspended in a
  pose, and for 3 s while it gets up or jumps.

The controller decides how to do it ([`controllers/ctl_quadruped.c`](../controllers/ctl_quadruped.c);
the same in Python: [`host/mjrt_ref/quadruped.py`](../host/mjrt_ref/quadruped.py)):

- **Walk.** A trot with a 0.4 s cycle. Each tick it computes the force and moment the body needs
  to stay level, at 0.30 m and at the commanded speed, and shares them among the feet on the
  floor (least squares, then `Jᵀ f`, inside a friction cone). Swinging feet are pulled along an
  arc to where the next step should land: under the hip, half a stance ahead, and further if the
  robot is faster than it should be. Bounded integrals learn a load and a speed error. To stop,
  it makes two steps in place and fades into the stand controller.
- **Jump.** Crouch, then push off with constant acceleration to the speed that raises the body by
  another 0.25 m. Up to take-off it holds the angular momentum of the whole robot (`mj_subtreeVel`)
  at zero, the legs' share included: what spins at take-off keeps spinning in the air. Then it
  tucks its legs, stretches them out again, absorbs the landing and walks on.
- **Rough ground.** It feels its way. While a foot's contact sensor reads more than 5 N, the
  controller notes where that foot is. A plane through the last contact of each foot (least
  squares, low-pass filtered) gives the height and slope of the ground, and everything else is
  measured from that plane: the body's height and tilt, the arc of a swinging foot, the jump. To
  stand on a slope it turns its legs from the hips, so the feet stay under its weight, and it leans
  over the middle of its feet before the first step.
- **Limits.** It looks only at the robot's own state and foot contacts, so it can't see an edge
  coming. It assumes a grippy floor: it slips on ice, and on a wet ramp at speed. It won't sit on a
  slope steeper than about 10 degrees. A robot that has fallen over says so and needs a `reset`.

## The controllers

- **Quadruped** ([`controllers/ctl_quadruped.c`](../controllers/ctl_quadruped.c)): keeps its own
  `mjModel`/`mjData` copy of the robot. Each tick it loads the measured `qpos`/`qvel` and
  evaluates the dynamics with MuJoCo, then computes feed-forward torques: the bias forces
  (`qfrc_bias`: gravity and Coriolis), minus `Jᵀ f` for each stance foot carrying its share of the
  weight. PD feedback tracks a posture ramped from wherever the robot is to standing, so the
  robot gets up smoothly after start-up, resets and safe stops. That is how it stands; for
  walking and jumping see [above](#driving-the-quadruped).
- **Cart-pole** ([`controllers/ctl_policy.c`](../controllers/ctl_policy.c)): a small tanh network
  whose weights are compiled in ([`controllers/policy_weights.h`](../controllers/policy_weights.h)),
  trained on a laptop with the cross-entropy method in MuJoCo's Python bindings
  ([`host/train_policy.py`](../host/train_policy.py)).
- **Shared code** ([`controllers/ctl_common.c`](../controllers/ctl_common.c)): real-time setup,
  waiting for the robot to settle, the protocol, the lockdown, fault handling, compute-time
  statistics.

- **Playground** ([`controllers/ctl_lua.c`](../controllers/ctl_lua.c)): Lua 5.4.7 in a sandbox
  (no `io`/`os`/loading, 16 MB, an instruction budget per call) calls the user's `control(s)`
  every tick. When the code fails, `ctl_lua` sends `MJRT_REQ_HOLD`: a message with no command that
  asks for the safe action. So mjrt shows "controller asked for it" instead of counting missed
  deadlines, and the watchdog stays out of it. The file is checked for changes twice a second;
  new code that fails to load leaves the running code in place. Code that sets `drives = true` can
  be driven like the quadruped: `ctl_lua` sets `MJRT_REQ_DRIVES`, and `s.drive` has the wanted speed.
- **Template** ([`controllers/ctl_template.c`](../controllers/ctl_template.c)): a PD controller
  to copy for your own scene, run with [`scripts/run-own.sh`](../scripts/run-own.sh).

The controllers are tested without QNX: [`tests/loopback`](../tests/loopback) compiles their
unchanged sources against an in-process MuJoCo. [`tests/test_loopback.py`](../tests/test_loopback.py)
compares the two built-in ones with the Python references,
[`tests/test_playground.py`](../tests/test_playground.py) runs `ctl_lua` with good and broken code,
and [`tests/test_blocks.py`](../tests/test_blocks.py) runs it with what the block canvas writes.

## The Playground: replacing a model

A running mjrt never swaps its model in place: the physics thread, the snapshot buffers,
`model.json` and every client assume one model for the life of the process. Instead:

1. mjweb writes an upload to `model.next.xml` (temporary file, then rename).
2. `echo reload > /dev/mujoco/playground/cmd` makes mjrt check the text (no `file=`, no
   `<include>`), compile it with `mj_loadXML()`, and check the result against the protocol's
   limits and a 1 to 20 ms timestep, all in the resource-manager thread. The physics keeps running.
3. On success it renames the file over `model.xml`, logs `model ok`, and exits 0.1 s later with
   code 75. SLM treats any exit it did not ask for as abnormal, so it restarts mjrt, which loads
   the new model. `ctl_lua` loses its connection, and SLM restarts it too. `ctl_open()` waits for
   the scene to reappear.
4. The viewer sees the tick count start over and reloads `model.json`.

On failure, nothing changes and the event log says why.

## Blocks: from a canvas to a model and a controller

The canvas ([`web/src/blocks/`](../web/src/blocks)) runs in the browser. QNX sees only its result,
the Playground's two files, which take the way described above. So mjrt, mjweb and the security
policy needed no change for it.

- **A design is data** ([`design.ts`](../web/src/blocks/design.ts)): a body, the parts on it and the
  blocks on the floor. This file also has the snapping rules, the checks, and `toXml()`. It has no
  browser code, so the tests run it in Node.js.
- **The model.** The robot touches the floor and the course, but not itself. A wheel is a cylinder on
  a hinge with a torque motor. A caster ball is a low-friction sphere that stands in for a rolling
  one. The design itself is saved in the file's first comment, which is how the canvas reads it back.
- **The controller** ([`lua.ts`](../web/src/blocks/lua.ts)) is put together from what the robot has:
  - *wheels*: each gets the speed that its place on the robot needs, and a heading hold keeps the
    robot straight;
  - *legs*: the tripod gait and the inverse kinematics of `models/play/hexapod.lua`, steered by
    `s.drive`;
  - *hinges*: a PD controller with gains from the inertia of what the hinge carries;
  - *the finish gate*: a clock that starts with the first command and stops in the gate.
- **The checks** run with every change: the weight has to be between the wheels or over the middle of
  the legs, nothing may overlap, and the result has to fit the protocol (64 positions and speeds, 32
  motors, 32 KB a file). For hinges the canvas follows the motion that the controller will command. It
  warns if they swing the weight too far out, or push a part into the floor. What passes the checks is
  meant to work: `tests/test_blocks.py` makes random designs, which all have to load and run. Those
  that the canvas has no warning for also have to stay up while they drive on a flat floor.
- **What a robot climbs** (`reach()` in `design.ts`) was measured in simulation for every body size
  and wheel, with nothing on the robot:

| Robot | Ramp | Step | Bump | Rough tiles |
|---|---|---|---|---|
| Four wheels or more | 24° | 6 cm | 5 cm | 5 cm |
| The same with a caster ball | 24° | 3 cm | 5 cm | 5 cm |
| Two wheels and a caster ball | 16° | 2 cm | 5 cm | 3 cm |
| Six legs | 12° | 4 cm | 4 cm | 5 cm |
| Eight legs | 24° | 4 cm | 5 cm | 5 cm |

A tall or top-heavy robot climbs less. The canvas says when a robot is tall for its wheels, but it
can't foresee every fall: this is physics, and a robot can tip over on a course that it was built for.

## mjweb and the viewer

`mjweb` ([`mjweb/mjweb.c`](../mjweb/mjweb.c)) is one thread around `poll()`, with plain POSIX
file I/O on `/dev/mujoco`. It serves the viewer's files, maps `/api/s/<scene>/<file>` to the
nodes above, and streams `state` as Server-Sent Events at the rate each browser asks for (the
viewer asks for 60 Hz). It runs at normal priority: the physics never waits for it, and a slow
browser only drops frames.

The viewer ([`web/`](../web)) builds the 3D scene from `model.json` with three.js. You can click
a body to push it, press fault buttons, and watch our loop's timing histogram and the event log
update live. Each controller also reports its compute time to the event log every 5 s.
