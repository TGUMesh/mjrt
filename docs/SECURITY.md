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
| 5. Security policy | secpol types for every component; controllers **lock themselves down** once connected | Reach the network, or any other service whose channel is not public | `qnx/slm-mjrt.xml`, `controllers/ctl_common.c` |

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
**no rules**: the connection to mjrt that the controller already holds keeps working, and a new
connection to any service whose channel is not public is refused. That includes the network
stack (`io_sock_t`). If no policy is in force the call fails (QNX's documented behaviour); the
controller says so in mjrt's event log and carries on, isolated by its user ID.

**What the policy does not cover: files.** QNX's filesystem driver (`devb_t`) has the
`public_channel` ability, so every process can reach it, whatever its type. Which files a
controller can read is decided by the file modes and its user ID (layer 4). So a controller
can still read a world-readable file such as `/etc/passwd`, but never root's `secret.txt`.
Keep anything a controller must not read out of reach of `user1`.

The result arrives in mjrt's event log (viewer, `slog2info`) as the controller's first message:
`security policy: now in run type, no network, no private services` or
`... no type change (...)`.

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
| `open("/etc/passwd")` | allowed: the file is world-readable | **still allowed**: the filesystem's channel is public (see above) |
| `connect()` to 1.1.1.1:80 | **allowed** if the image has networking | **refused** (`Operation not permitted`): no rule lets the run type reach the network stack |

Both columns are as they came out on QNX 8.0 in QEMU (December 10, 2026), with a policy recorded
by `secpolgenerate` and enforced with `--secpol=secure`
([`TEST_RESULTS.md`](TEST_RESULTS.md#5-on-qnx-80)); neither is faked by the viewer.

## The Playground

The Playground (README, "Build your own") takes a model and code from a browser and runs both on
the target, so it gets its own rules on top of the five layers.

**Who can upload.** mjweb serves the viewer on every interface, but it accepts uploads
(`PUT /api/play/model.xml` and `PUT /api/play/controller.lua`) only from a peer at `127.0.0.1`
(`from_loopback()` in [`mjweb/mjweb.c`](../mjweb/mjweb.c), with `getpeername()`). The SSH tunnel
arrives from there, so uploading takes an SSH login to the target, which already means root. From
any other address mjweb answers 403. (Commands, faults, pushes and the stress test are not uploads:
mjweb passes those on from any address that can reach port 8080, so keep the port on a trusted
network.) Only those two names exist (any
other gets 404), each at most 32 KB (larger gets 413). mjweb writes them as `qnxuser` into
`/data/mjrt/play`, to a temporary file and then a rename, so a reader never sees half a file.
Checked on QNX in QEMU on December 12, 2026: a PUT to the VM's network address got 403, an unknown
name 404, and 40 KB got 413.

**The model** is compiled by mjrt, which runs as root, so mjrt checks the text before MuJoCo sees
it (`mjrt_reload()` in [`mjrt/main.c`](../mjrt/main.c)):
- no `<include>` and no attribute whose name starts with `file`. Otherwise a model could name
  `/data/mjrt/secret.txt` as a mesh or height field and have root read it;
- at most 64 KB;
- after compiling, the controller protocol's limits and a timestep of 1 to 20 ms.

A model that fails any check is reported in the event log and changes nothing. One that passes
replaces `model.xml`, and mjrt exits for SLM to restart it. If MuJoCo's parser itself crashed
on some input, SLM would restart mjrt with the old model, since the new one is only renamed into
place after it compiled.

**The code** runs in `ctl_lua`, which has every layer of the table above:
- it is a separate process, started by SLM as `user1`;
- it is held to the same deadlines, NaN checks and watchdog;
- under a policy it is locked into `ctl_t__run`.

Inside it, Lua is a second sandbox ([`controllers/ctl_lua.c`](../controllers/ctl_lua.c)):
- only the `base`, `coroutine`, `math`, `string` and `table` libraries: no `io`, `os`,
  `package`, `require`, `load`, `loadfile` or `dofile`, and source text only, no bytecode;
- at most 16 MB of memory per Lua state;
- an instruction budget for each call, so `while true do end` becomes an error, not a hang;
- `print()` limited to 5 lines a second in the event log.

An error stops the code, not the robot: `ctl_lua` reports it with its line number and asks mjrt
for the safe action (`MJRT_REQ_HOLD`) until the code is fixed.
[`tests/test_playground.py`](../tests/test_playground.py) checks each of these limits, with
`ctl_lua` running on QNX.

**The block canvas** adds no way in. It runs in the browser and sends its two files through the same
uploads, with the same checks. When it reads a design back, from the first line of `model.xml` or from
a draft in the browser, it keeps only the fields it knows and limits every number (`clean()` in
[`web/src/blocks/design.ts`](../web/src/blocks/design.ts)). Nothing in a design is run as code or put
into the page as HTML.

**With the security policy.** Recording the Playground (the demo now uploads good and broken
Lua, swaps models and has one rejected) added a single rule: `mjrt_t` may attach
`/dev/mujoco/playground`. `ctl_lua` needed nothing new. After the lockdown it still rereads
`controller.lua`, a world-readable file on the public filesystem channel. On the enforcing image
its Escape gives the same result as the other controllers: the secret file and the network are
refused, and `/etc/passwd` is readable.

**`scripts/run-own.sh`** is different: it starts your mjrt and controller from the shell, not
through SLM, without the policy's types, and nothing restarts them. Use it on the plain image while
developing, and add a component to `qnx/slm-mjrt.xml` (and record the policy) for anything you keep.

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
   scripts/deploy-qemu.sh --image-dir ~/qnx-vm-secpol --secpol   # once more: records stopping mjrt
   ```

   The second deploy matters. Stopping mjrt means SLM signals the controllers and mjweb, which
   run as other users and types. If the recording never saw that, the secure image refuses it
   (`kill(…, 9) : Operation not permitted`), mjweb keeps running, and the next deploy cannot
   replace it.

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
   **Escape**: the secret file and the network are refused, `/etc/passwd` is still readable (see
   "What the policy does not cover"), and the controller keeps balancing the robot.

The policy this project recorded and enforced on QNX 8.0 in QEMU, with its review, is in
[`qnx/secpol-qemu-x86_64/`](../qnx/secpol-qemu-x86_64). Read it as an example; record your own
for your image.

## If something is refused that should not be

A normal action that was never exercised while recording (a fault you skipped, or stopping
mjrt) fails on the secure image with `Operation not permitted`, in the component's log
(`/data/mjrt/log/*.log`), the event log or the shell. `secpolgenerate` does not run on the
secure image, so there is no `/dev/secpolgenerate` there. Rebuild the open image, record the
action, and repeat steps 4 and 5. While recording, `/dev/secpolgenerate/errors` lists what the
open image would have refused.

If you rebuild the open image in the same directory, `mkqnximage` keeps the `--policy` option, so
`secpolgenerate` starts from your policy and `/dev/secpolgenerate/policy` holds only the
**additions** ("policy updates for policy id …"). Append its `allow` rules to your policy, review
again, and rebuild the secure image. This project's own second recording added one rule:
`allow user_root_t self:ability { signal:15 };`, so that stopping mjrt can send `SIGTERM` to SLM's
components.

## Sources

- [Secpol and policy options of mkqnximage](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/mkqnximage_secpol.html)
- [Tutorial: Build a system that uses a security policy](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/tutorial.html)
- [Developing systems with a security policy](https://qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/manual/tuning.html)
- [`secpolgenerate`](https://qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/secpolgenerate.html)
- [`secpol_transition_type()`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.security.system/topic/libsecpol/secpol_transition_type.html)
- [`mkqnximage`](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/m/mkqnximage.html)
- [System Launch and Monitor (`slm`)](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/slm.html)
