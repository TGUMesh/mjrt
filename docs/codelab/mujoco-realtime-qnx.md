id: mujoco-realtime-qnx
title: Run MuJoCo Robot Physics in Real Time on QNX 8.0
summary: Port Google DeepMind's MuJoCo physics engine to QNX 8.0, step it from a QNX timer, drive a robot from a separate controller process with message passing, then kill, hang and lock down that controller and watch QNX keep the robot safe.
categories: Porting & Open Source, Robotics
tags: intermediate
platforms: QEMU, Windows (WSL)
published: 2026-12-14
status: published
authors: AUTHOR-NAME
feedback_link: https://github.com/qnx/codelabs/issues

<!--
Draft kept in the mjrt repository (docs/codelab/). Before opening the PR to qnx/codelabs
(as markdown/mujoco-realtime-qnx/mujoco-realtime-qnx.md):
  - make github.com/TGUMesh/mjrt public, and replace AUTHOR-NAME with the author;
  - set "published" to the day the PR is opened;
  - add the screenshots (viewer.png, profiler.png) next to this file and fill in the
    two "Screenshot" lines;
  - check every command against a fresh run.
-->

# Run MuJoCo Robot Physics in Real Time on QNX 8.0

## Overview
Duration: 3:00

[MuJoCo](https://github.com/google-deepmind/mujoco) is Google DeepMind's physics engine, widely
used to develop robot controllers and to train robot policies. In this codelab you build it for
**QNX 8.0** and run it as a real-time service called **mjrt**:

```
               QNX 8.0 (QEMU x86_64)
  +---------------------------------------------------------------+
  |  timer_create() --pulse every 2 ms--> mjrt physics thread     |
  |                                        mj_step()              |
  |  controller process --MsgSend: command--> /dev/mujoco/<scene> |
  |           <--MsgReply: sensors, next tick--                   |
  |  mjweb (HTTP)  and  the QNX shell --read/write--> /dev/mujoco |
  |  SLM restarts controllers that die                            |
  +---------------------------------------------------------------+
        browser: 3D viewer served by QNX, at http://localhost:8080
```

A simulated quadruped stands under a controller running in its own process, and a cart-pole is
swung up by a small neural network. You push the robots from the browser or the QNX shell. You
kill, hang and crash their controllers, and watch QNX keep them safe.

### What you'll learn

* How MuJoCo 4.1, a C++20 library, was ported with the qnx-ports `build-files` structure, and the
  four small patches it needed
* How to step a simulation from a QNX timer pulse on a `SCHED_FIFO` thread
* How a **deferred `MsgReply()`** locks a separate controller process to the physics clock
* How a **resource manager** makes a running simulation readable and writable with `cat` and
  `echo`
* How **SLM** and a watchdog recover from a crashed or hung controller, and how a **security
  policy** contains a misbehaving one
* How to see your own loop in a **tracelogger** capture

### What you'll need

* Windows 11 with WSL 2 (Ubuntu 24.04), or an Ubuntu 24.04 PC. 16 GB of RAM is comfortable
* A myQNX account with a free [QNX SDP 8.0 license](https://www.qnx.com/getqnx)
* Disk space for the SDP and two builds of MuJoCo: budget 20 GB
* Basic C and shell. Robotics knowledge is not needed

> **About timing:** everything here runs in a virtual machine. The loop statistics mjrt shows are
> measurements of mjrt's own code in that VM, not of QNX.

---

## Set up WSL, QEMU and QNX SDP 8.0
Duration: 25:00

1. In PowerShell, install Ubuntu 24.04 under WSL 2:

    ```powershell
    wsl --install -d Ubuntu-24.04
    ```

2. In Ubuntu, clone the project and run its setup script:

    ```bash
    git clone https://github.com/TGUMesh/mjrt.git ~/mjrt
    cd ~/mjrt
    bash scripts/setup-wsl.sh
    ```

    The script installs:

    * build tools;
    * QEMU, with the `virbr0` network bridge set up as in the
      [QSTI on QEMU with WSL](https://qnx.github.io/codelabs/qsti-qemu-on-wsl/) codelab;
    * `sshpass`;
    * Node.js 22 for building the viewer, checked against its published SHA-256;
    * a Python virtual environment with MuJoCo's Python bindings, used by the tests.

    It also reports whether KVM is available.

3. Close WSL so your new group memberships (`kvm`, `libvirt`) apply. In PowerShell:

    ```powershell
    wsl --shutdown
    ```

4. In a browser, request the free non-commercial license for QNX SDP 8.0 at
   [qnx.com/getqnx](https://www.qnx.com/getqnx). It needs a myQNX account. When QNX tells you the
   license is ready, accept it and deploy it to yourself in the
   [myQNX License Manager](https://www.qnx.com/account/dashboard/). Then download the QNX Software
   Center installer for **Linux hosts**, `qnx-setup-<version>-linux.run`, from
   [myQNX downloads](https://www.qnx.com/download/group.html?programid=29178). The SDP runs inside
   WSL, so it needs the Linux version.

5. Reopen Ubuntu and install **QNX Software Development Platform 8.0** with the project's script.
   Give it the installer you downloaded, replacing `<you>` with your Windows user name:

    ```bash
    cd ~/mjrt
    bash scripts/install-qnx-sdp.sh /mnt/c/Users/<you>/Downloads/qnx-setup-*-linux.run
    ```

    QNX's installer asks you to accept QNX's license terms, and installs the Software Center into
    `~/qnx`. The script then asks for your myQNX login. It installs SDP 8.0 into `~/qnx800` with the
    Software Center's command-line tool, the way QNX's own port CI does, and adds the QEMU target
    packages. Your login stays in a file only you can read, deleted when the script ends.

6. Load the SDP's environment in every new shell you build from:

    ```bash
    source ~/qnx800/qnxsdp-env.sh
    echo $QNX_TARGET      # should print a path under ~/qnx800
    ```

---

## Build MuJoCo and mjrt for QNX
Duration: 20:00

One script builds everything:

```bash
cd ~/mjrt
scripts/build-all.sh --tests
```

It runs these steps, each announced with a `====` line:

1. **Clones** `qnx-ports/build-files`, `qnx-ports/muslflt` and MuJoCo's `4.1.0` tag into
   `~/qnx_workspace`.
2. **Probes the toolchain** and writes what it finds to `build/qnx-facts-x86_64.txt`. Does
   `<stdlib.h>` declare `aligned_alloc()`? Do `newlocale()` and `uselocale()` exist?
3. **Builds muslflt**, qnx-ports' library for exact floating-point text conversion.
4. **Builds MuJoCo** with `ports/mujoco`, the port in `build-files` format. The port applies its
   patches, configures with `qcc`/`q++`, and builds the library and, with `--tests`, MuJoCo's unit
   tests.
5. **Builds mjrt, the controllers and mjweb** with CMake and the QNX toolchain file, and the
   loopback test programs (used at the end of this codelab).
6. **Builds the viewer** (TypeScript, three.js, Vite).
7. **Stages everything** in `build/stage-x86_64`, which becomes `/data/mjrt` on the target.

MuJoCo is the long part. When it finishes, check that you have QNX binaries:

```bash
file build/stage-x86_64/bin/mjrt
cat build/qnx-facts-x86_64.txt
```

`file` should report an x86-64 ELF executable whose interpreter is QNX's dynamic linker
(`ldqnx-64.so.2`).

---

## What porting MuJoCo took
Duration: 5:00

Open `ports/mujoco/common.mk` and `ports/mujoco/patches/` while you read this. MuJoCo builds with
CMake, and five things needed care.

**1. CMake doesn't call the QNX compiler GCC.** With `qcc`/`q++`, CMake's compiler ID is `QCC`,
so MuJoCo's GCC/Clang-only settings are skipped. One of them matters:
`-ffp-contract=off -fno-math-errno`, which stops the compiler from fusing multiply-adds
differently from other builds. The port adds those flags back in `common.mk`.

**2. Link-time optimization must be off.** CMake's QCC support doesn't know how to do LTO, and
MuJoCo enables it by default with a policy that turns "unsupported" into a configure error. The
port passes `-DMUJOCO_ENABLE_LTO=OFF`. AVX is off too, because a QEMU CPU may not have it.

**3. Tests are discovered on the target, not the host.** `gtest_discover_tests()` normally runs
every test binary right after building it, on the build machine, which can't run QNX binaries.
The port sets `CMAKE_GTEST_DISCOVER_TESTS_DISCOVERY_MODE=PRE_TEST`. `qnxtests.sh` runs the tests
on the target instead.

**4. Four small source patches.** `common.mk` applies them once, before configuring:

* `0001`: MuJoCo switches to the "C" locale while reading XML using `newlocale()`/`uselocale()`.
  QNX's C library documents neither, and offers only its built-in C locales, so numbers always
  use a `.` and there is nothing to switch. The patch adds an empty QNX branch.
* `0002`: MuJoCo's installed CMake package calls `find_dependency(OpenGL)`, so any project doing
  `find_package(mujoco)` must find desktop OpenGL, which QNX doesn't have. Only MuJoCo's
  `simulate` library needs it, and the port doesn't build it. The patch makes the dependency
  conditional.
* `0003`: MuJoCo picks `localtime_r()` by platform macro. QNX has it, but QNX code is built with
  `_QNX_SOURCE`, not `_POSIX_C_SOURCE`, so no branch matched and the build stopped at `#error`.
* `0004`: MuJoCo's OpenGL loader includes `<link.h>` and walks the loaded libraries with
  `dl_iterate_phdr()`, which QNX doesn't have. On QNX it `dlopen()`s `libEGL.so` directly.

No patch changes anything on other platforms.

> **Check it yourself:** `cat build/qnx-facts-x86_64.txt`. On SDP 8.0 it says `<stdlib.h>`
> declares `aligned_alloc()` and that `newlocale()`/`uselocale()` are not available, which is
> why patch `0001` is needed.

**5. Two dependencies, fixed without patches.** `project_hooks.cmake` runs after every CMake
`project()`, so it can adjust the libraries MuJoCo fetches. miniz asks for strict C90, but QNX
8.0's `<time.h>` uses `inline`, so miniz is built as GNU C90. googletest calls the POSIX regex
functions, which QNX keeps in `libregex`, so gtest is linked with it.

---

## Boot QNX in QEMU and deploy
Duration: 5:00

1. Make a QNX 8.0 image with `mkqnximage` and start it without a window:

    ```bash
    mkdir -p ~/qnx-vm && cd ~/qnx-vm
    mkqnximage --type=qemu --arch=x86_64 --cpu=4 --ram=6G --run=-h
    ```

    With `--run=-h`, QEMU runs in the background and writes the VM's console to
    `output/qemu.out`. Keep this terminal open: QEMU stops when it closes. In `~/qnx-vm`,
    `mkqnximage --getip` prints the VM's address and `mkqnximage --stop` stops the VM.

    `--cpu=4` leaves CPU 1 to the physics thread. 6 GB is for MuJoCo's own unit tests, two of
    which allocate more than 2 GB on purpose; mjrt alone runs in 2 GB. Changing `--cpu` or
    `--ram` rebuilds the image, and a rebuilt image empties `/data`, so deploy again.

2. Copy the stage to the VM, start mjrt, and forward the viewer to Windows:

    ```bash
    cd ~/mjrt
    scripts/deploy-qemu.sh --image-dir ~/qnx-vm --tests --tunnel
    ```

    The script:

    * logs in as root, with your SSH key if the image accepts it, otherwise with the default
      password `root`;
    * copies `build/stage-x86_64` to `/data/mjrt`, and MuJoCo's tests to `/data/mujoco-tests`;
    * copies `slm`, `slmctl`, `tracelogger` and `traceprinter` from the SDP if the image lacks them;
    * starts mjrt under its own SLM instance;
    * forwards `localhost:8080` to the VM. Leave it running.

3. Open **http://localhost:8080** in Windows. The page comes from `mjweb`, running on QNX.

Screenshot: viewer.png

---

## Look around from the QNX shell
Duration: 5:00

In a new Ubuntu terminal, log in to the VM (password `root`):

```bash
ssh root@$(cd ~/qnx-vm && mkqnximage --getip)
```

The simulation is a directory:

```sh
ls /dev/mujoco/quadruped
cat /dev/mujoco/quadruped/info
```

`info` shows MuJoCo's version as it runs on QNX, the model, and the physics thread's rate (500 Hz,
from the model's 2 ms timestep), priority and CPU.

Read the robot's state, as text:

```sh
cat /dev/mujoco/quadruped/qpos       # base position, orientation, 12 joint angles
cat /dev/mujoco/quadruped/stats      # mjrt's own loop statistics
```

Push the robot sideways, 80 N for 100 ms, and watch the browser:

```sh
echo "0 80 0" > /dev/mujoco/quadruped/push/torso
```

Now look at the processes:

```sh
pidin | grep -E 'mjrt|ctl_|mjweb'
```

The `mjrt` physics thread runs at priority 40 and waits in `RECEIVE`, for the next timer pulse.
Each controller runs at priority 35 and spends nearly all its time in `REPLY`. It is blocked in
`MsgSend()` until mjrt answers it on the next tick. The next step shows how.

---

## How one physics tick works
Duration: 10:00

**The clock.** In `mjrt/physics.c`, the physics thread makes a private channel and asks for a
timer that sends it a pulse every period:

```c
SIGEV_PULSE_INIT(&ev, coid, g.cfg.prio, PULSE_TICK, 0);
timer_create(CLOCK_MONOTONIC, &ev, &timer);
/* ... it_interval = 2 ms ... */
timer_settime(timer, 0, &its, NULL);

for (;;) {
    MsgReceivePulse(chid, &pulse, sizeof pulse, NULL);
    if (pulse.code == PULSE_TICK) tick();
}
```

The thread is `SCHED_FIFO`, pinned to one CPU with `ThreadCtl(_NTO_TCTL_RUNMASK)`, and the
process calls `mlockall()`. `mj_step()` works in memory MuJoCo allocated at load time, so the loop
doesn't call `malloc()`.

**The controller.** A controller opens `/dev/mujoco/quadruped/ctl`, then loops. Each call to
`ctl_step()` (`controllers/ctl_common.c`) sends its command and blocks:

```c
MsgSend(c->fd, &c->req, sizeof c->req, &c->rep, sizeof c->rep);
```

**The deferred reply.** The message arrives at one of mjrt's resource-manager threads. QNX runs
that thread at the controller's priority. In `mjrt/resmgr.c` the thread checks the command: right
size, no NaN or Inf. It stores the command and the sender's receive ID, and returns **without
replying**:

```c
g.ctl_rcvid = ctp->rcvid;              /* answered by the physics thread */
return _RESMGR_NOREPLY;
```

On the next pulse, `tick()` applies the command, or the safe action, then calls `mj_step()`,
publishes the state, and only then releases the controller:

```c
MsgReply(g.ctl_rcvid, EOK, &rep, sizeof rep);   /* the new state */
```

So the controller computes exactly once per tick, right after the step it needs. It can't run
ahead, and mjrt never waits for it: a slow controller simply misses ticks. If the controller is
interrupted while blocked, the resource manager's unblock handler takes the receive ID back, so
the physics thread never replies to a stale one.

> **Why not shared memory?** You could share a buffer and a semaphore. Message passing gives you
> the clocking, the priority handling and the "is it still alive" signal in one call, and it
> works through the security policy, which can allow this one connection and nothing else.

---

## Break the controller
Duration: 8:00

mjrt can inject faults into a controller through its next reply, so they strike mid-loop as real
bugs would. Try each one from the QNX shell, or with the viewer's fault buttons. Watch the robot
in the browser, and the event log:

```sh
cat /dev/mujoco/quadruped/events
```

| Command | What happens | Look for |
|---|---|---|
| `echo "fault kill" > /dev/mujoco/quadruped/cmd` | mjrt sends `SIGKILL`. On the next tick there is no command, so mjrt applies the **safe action**: joint damping, and the robot sinks gently. SLM restarts the controller, which waits 1.5 s, then stands the robot back up | `SAFE ACTION ENGAGED`, `controller connected`, `safe action released` |
| `echo "fault hang" > /dev/mujoco/quadruped/cmd` | The controller spins forever. After more than 3 missed ticks the safe action starts. After 250 ms of silence, mjrt's watchdog kills it, and SLM restarts it | `watchdog: controller pid ... silent for 250 ms` |
| `echo "fault nan" > /dev/mujoco/quadruped/cmd` | The controller sends NaN for 0.5 s. mjrt rejects every bad command, and applies the safe action until valid commands return | `rejected invalid controller command` |
| `echo "fault crash" > /dev/mujoco/quadruped/cmd` | The controller raises `SIGSEGV`. SLM restarts it | `controller disconnected` |

The same faults work on the cart-pole: use `/dev/mujoco/cartpole/cmd`. Its safe action is a cart
brake.

SLM's view of the restarts:

```sh
slmctl -n /dev/slm-mjrt "listall"
```

And the same events, in the QNX system logger:

```sh
slog2info | grep -i "safe action\|watchdog"
```

Back on the PC, `scripts/demo.sh` runs this whole sequence on both scenes, through mjweb's HTTP
API.

---

## See the loop in a kernel trace
Duration: 5:00

mjrt marks each stage of a tick with a tracelogger user event: tick begin, step done, reply sent,
tick end. The controllers mark their compute time too. Record two seconds:

```sh
/data/mjrt/bin/mjrt-trace.sh 2
```

The script runs `tracelogger` and lists the first user events with `traceprinter`. Copy
`/data/mjrt/log/mjrt.kev` to your PC with `scp` and open it in the **System Profiler** (Momentics
IDE, or QNX's VS Code tools). On the timeline you see each timer pulse, the `mj_step()`, the
`MsgReply()`, then the controller running as soon as the physics thread goes back to waiting.
Both are pinned to the same CPU, and the physics thread has the higher priority.

Screenshot: profiler.png

---

## Lock the controllers down
Duration: 15:00

The controllers already run as an unprivileged user (`user1`), so they can't read root's files.
A QNX **security policy** goes further. After loading its model, each controller switches itself
into a type that has no rules: it keeps its open connection to mjrt and can do nothing else.

QNX's tools write the policy for you. Boot an image that **records** what everything does, run
the demo, review the result, then boot an image that **enforces** it:

```bash
# 1. a recording image (secpolgenerate)
mkdir -p ~/qnx-vm-secpol && cd ~/qnx-vm-secpol
mkqnximage --type=qemu --arch=x86_64 --secpol=open --run=-h
cd ~/mjrt && scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol --tunnel

# 2. exercise everything except the escape fault (second terminal), then deploy once more,
#    so stopping mjrt is recorded too
scripts/demo.sh --learn
scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol

# 3. fetch and review the recorded policy
cd ~/qnx-vm-secpol
sftp root@$(mkqnximage --getip) <<< 'get /dev/secpolgenerate/policy policy.txt'
~/mjrt/scripts/secpol-review.py policy.txt

# 4. rebuild the image to enforce it, then deploy again
mkqnximage --secpol=secure --policy=$PWD/policy.txt --run=-h
cd ~/mjrt && scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol --tunnel
```

`secpol-review.py` checks that each of mjrt's types was recorded (`mjrt_t`, `ctl_t`, `mjweb_t`),
and that the controllers' locked-down type got **no** rules. It prints every rule for our types,
so you can read what the policy allows.

Now press **Escape** in the viewer, or `echo "fault escape" > /dev/mujoco/quadruped/cmd`. The
controller tries to read a root-only file, read `/etc/passwd`, and open a network connection, and
reports the results in the event log. Compare the two images:

| Attempt | User ID only | With the policy |
|---|---|---|
| Read a root-only file | refused | refused |
| Read `/etc/passwd` | allowed | allowed |
| Open a TCP connection | allowed | refused |

Why can it still read `/etc/passwd`? A secpol type decides which *services* a process may
connect to. QNX's filesystem driver serves everyone on a public channel, so files stay under
the ordinary file modes and user IDs. The network stack is not public, so the policy can shut
the controller out of it.

The robot keeps standing: the controller still talks to mjrt.

---

## Check the port
Duration: 15:00

**MuJoCo's own unit tests.** `deploy-qemu.sh --tests` copied them to the VM. Run them there:

```sh
cd /data/mujoco-tests && ./qnxtests.sh
```

`qnxtests.sh` runs each test binary with its model files, writes a log per binary to `results/`,
and prints a pass/fail summary. It doesn't run MuJoCo's benchmark binaries.

**The controllers against a reference.** `tests/loopback` compiles the controllers' own C files,
unchanged, against an in-process MuJoCo instead of mjrt. `tests/test_loopback.py` runs the same
scenarios with Python reference controllers on MuJoCo's official Python package, and compares
the results to 1e-6. It also checks that two runs are bit-identical. Run the C side on QNX and
the reference on your PC:

```bash
cd ~/mjrt
scripts/deploy-qemu.sh --image-dir ~/qnx-vm --loopback --no-start
```

It ends with pytest's summary, which is also saved in `build/loopback-qnx-x86_64.txt`. If these
pass, MuJoCo on QNX reproduces the official build's trajectories: the quadruped standing up,
eight pushes, and the cart-pole's swing-up.

---

## Clean up and next steps
Duration: 2:00

Stop the demo from the QNX shell with `/data/mjrt/bin/mjrt-stop.sh`. Shut the VM down with
`shutdown` on QNX, or `mkqnximage --stop` in `~/qnx-vm`, and press Ctrl-C in the terminal running
the tunnel.

### What you did

* Built MuJoCo 4.1 for QNX 8.0 with the `build-files` port, and saw why it needs four small patches
* Stepped a physics engine from a QNX timer pulse
* Clocked a separate controller process with a deferred `MsgReply()`
* Exposed a live simulation as files with a resource manager
* Recovered from killed, hung and crashed controllers with a watchdog and SLM
* Contained a controller with a recorded and reviewed security policy

### Ideas for next steps

* Write your own controller: copy `controllers/ctl_policy.c`, which needs only `ctl_common.h`
* Train a new policy with `host/train_policy.py` and run it on QNX
* Read `docs/ARCHITECTURE.md` for the design behind each choice
* Link MuJoCo into a real robot's QNX controller, for its dynamics: `ctl_quadruped.c` does this
  with `mj_forward()`
