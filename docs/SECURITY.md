# Security: how mjrt contains its controllers

A controller is the part of a robot most likely to go wrong. It may be a neural network,
third-party code, or something still being debugged. In mjrt every controller is an ordinary
process outside the physics server, and QNX contains it in five layers, each working without the
next:

| Layer | QNX mechanism | What a bad controller cannot do | Where |
|---|---|---|---|
| 1. Separate processes | Message passing: `MsgSend()` / deferred `MsgReply()`; one controller per scene, one outstanding command at a time | Crash or corrupt the physics: a dying controller only loses its connection | `controllers/ctl_common.c`, `mjrt/resmgr.c` |
| 2. Deadlines | The physics loop runs on timer pulses and never waits for a controller. After more than 3 missed ticks in a row (`-M 3`) mjrt applies the scene's **safe action**; after 250 ms of silence (`-W 250`) it `SIGKILL`s the controller | Stall the robot or the loop | `mjrt/physics.c` |
| 3. Input checks | Every command is checked before use: right size, every value finite | Push NaN or Inf into the simulation: the command is rejected (counted in the stats) and the safe action applies until valid commands arrive | `mjrt/resmgr.c`, `mjrt/physics.c` |
| 4. User IDs | SLM starts controllers as `user1`, the web bridge as `qnxuser` | Read root's files (such as `/data/mjrt/secret.txt`, mode 600) | `qnx/slm-mjrt.xml` |
| 5. Security policy | secpol types for every component; controllers **lock themselves down** once connected | Open *any* new file, even world-readable ones, or reach the network | `qnx/slm-mjrt.xml`, `controllers/ctl_common.c` |

SLM restarts a controller that dies for any reason, and the restarted controller waits for the
robot to settle before taking over (`-w 1500`).

## The lockdown

A controller needs files and abilities only while it starts:

1. load its model and libraries (the quadruped controller links MuJoCo),
2. set `SCHED_FIFO` priority, pin itself to a CPU, `mlockall()`,
3. open `/dev/mujoco/<scene>/ctl`.

Then it calls `secpol_transition_type(NULL, NULL, 0)` once
(`ctl_lockdown()` in [`controllers/ctl_common.c`](../controllers/ctl_common.c)). Under a security
policy this moves the process to the type the policy derives from `ctl_t` for "run". That type has
**no rules**: the connection to mjrt that the controller already holds keeps working, and nothing
else does. If no policy is in force the call fails (QNX's documented behaviour); the controller
says so in mjrt's event log and carries on, isolated by its user ID.

The result arrives in mjrt's event log (viewer, `slog2info`) as the controller's first message:
`security policy: now in run type, may talk to mjrt only` or `... no type change (...)`.

MuJoCo would normally also append warnings to `MUJOCO_LOG.TXT`, a new file open after the
lockdown; mjrt and the controllers turn that off (`mju_setLogConfig()`), so warnings go to stderr,
which SLM sends to each component's log.

## The "Escape" fault

The viewer's **Escape** button (or `echo "fault escape" > /dev/mujoco/<scene>/cmd`) makes the
running controller try three things a compromised controller would: read `/data/mjrt/secret.txt`
(root only), read `/etc/passwd` (world-readable), and open a TCP connection to the internet
(non-blocking, so a permitted attempt can't stall the control loop). It reports each result to the
event log:

| Attempt | User IDs only (layer 4) | With the security policy (layer 5) |
|---|---|---|
| `open("/data/mjrt/secret.txt")` | refused by the file mode | refused |
| `open("/etc/passwd")` | **allowed**: the file is world-readable | refused: no rule lets the run type reach the filesystem |
| `connect()` to 1.1.1.1:80 | **allowed** if the image has networking | refused: no rule lets the run type reach the network stack |

The middle column is why layer 5 exists. Both columns are shown as they come out on the target;
neither is faked by the viewer.

## Phase A: user IDs only

Works on any image:

```bash
scripts/deploy-qemu.sh --image-dir ~/qnx-vm --tunnel      # starts with: mjrt-start.sh
```

## Phase B: with a security policy

QNX policies are recorded, not hand-written: on an image built with `--secpol=open`,
`secpolgenerate` watches everything the system does and writes the rules it needed. The recording
must include every normal action and **no** escape attempt.

1. **Build an image that records.** Use a separate directory so the plain image stays usable:

   ```bash
   mkdir -p ~/qnx-vm-secpol && cd ~/qnx-vm-secpol
   mkqnximage --type=qemu --arch=x86_64 --secpol=open --run=-h
   ```

2. **Deploy and start with security types.** SLM launches `mjrt` as `mjrt_t`, the controllers as
   `ctl_t` and `mjweb` as `mjweb_t` (`mjrt-start.sh secpol` turns the `secpol:` comments in
   `slm-mjrt.xml` into `<SLM:type>` elements):

   ```bash
   scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol --tunnel
   ```

3. **Exercise everything except Escape** (second terminal), so restarts, watchdog kills and
   pushes are all recorded:

   ```bash
   scripts/demo.sh --learn
   ```

   `ssh root@<ip> pidin -f an_` now shows the types, including `ctl_t__run` for the locked-down
   controllers (secpolgenerate derives that name the same way QNX's own services get
   `slogger_t__run`).

4. **Fetch and review the policy:**

   ```bash
   cd ~/qnx-vm-secpol
   sftp root@$(mkqnximage --getip) <<< 'get /dev/secpolgenerate/policy policy.txt'
   ~/mjrt/scripts/secpol-review.py policy.txt
   ```

   [`scripts/secpol-review.py`](../scripts/secpol-review.py) lists every rule that mentions
   `mjrt_t`, `ctl_t` or `mjweb_t` for you to read (QNX advises against applying a recorded policy
   blindly), and fails unless all three types are declared, a `derive_type ctl_t run ...` rule
   exists, and the run type has no rules of its own. If the derive rule is missing, append
   [`qnx/mjrt.secpol`](../qnx/mjrt.secpol), which adds a rule-less `ctl_run_t`, and review again.

5. **Rebuild the image to enforce the policy, deploy again, and try to escape:**

   ```bash
   mkqnximage --secpol=secure --policy=$PWD/policy.txt --run=-h   # keeps the other options
   ~/mjrt/scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol --tunnel
   ```

   The rebuilt image has a fresh `/data`, hence the second deploy. In the viewer, press
   **Escape**: all three attempts are refused, and the controller keeps balancing the robot.

## If something is refused that should not be

`secpolgenerate` also runs on the secure image and records failures in
`/dev/secpolgenerate/errors`. A normal action that was never exercised while recording (for
example a fault you skipped) shows up there; record it on the open image and repeat steps 4 and 5.

## Sources

- [Secpol and policy options of mkqnximage](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/mkqnximage_secpol.html)
- [Tutorial: Build a system that uses a security policy](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/tutorial.html)
- [Developing systems with a security policy](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/tuning.html)
- [`secpolgenerate`](https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/secpolgenerate.html)
- [`secpol_transition_type()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/libsecpol/secpol_transition_type.html)
- [`mkqnximage`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html)
- [System Launch and Monitor (`slm`)](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html)
