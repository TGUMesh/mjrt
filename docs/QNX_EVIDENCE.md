# QNX evidence: where each QNX feature is used, and how to see it

This page is for reviewers. It gives:

- commands that show each feature working on the target;
- the configuration that drives it;
- a map from every QNX API call to the file, function and line that makes it.

The map is generated from the source by
[`scripts/qnx-evidence.py`](../scripts/qnx-evidence.py), so it matches the code.

## See it on the target

Log in to the QNX target (`ssh root@<target>`, or the QEMU console) while mjrt runs. Every
command below was run on QNX 8.0 in QEMU on December 10, 2026, except the two marked "secure
image", which need an image built with a security policy; the results are in
[`TEST_RESULTS.md`](TEST_RESULTS.md#5-on-qnx-80).

| Command | What it shows |
|---|---|
| `uname -a` | QNX 8.0 |
| `cat /dev/mujoco/quadruped/info` | MuJoCo's version string as reported on QNX, the model, the timer rate, the physics thread's priority and CPU |
| `pidin \| grep -E 'mjrt\|ctl_\|mjweb'` | The physics threads at priority 40 in `RECEIVE` (waiting for the timer pulse); the controllers at 35 in `REPLY` (blocked in `MsgSend()` until the next tick's deferred `MsgReply()`) |
| `ls -l /dev/mujoco/quadruped` | The resource manager's nodes and their modes |
| `cat /dev/mujoco/quadruped/stats` | Our loop's own statistics: tick time, overruns, pulse timing histogram, missed and rejected commands, safe action, watchdog kills, restarts |
| `echo "fault kill" > /dev/mujoco/quadruped/cmd`, then `slmctl -n /dev/slm-mjrt "listall"` | SLM restarting the controller (new PID in `pidin`) |
| `slog2info \| grep -A3 mjrt` | mjrt's events in the QNX system logger |
| `/data/mjrt/bin/mjrt-trace.sh 2` | A two-second tracelogger capture: our pulse → step → reply markers among the kernel events (open the `.kev` file in the System Profiler) |
| `pidin -f an_` (secure image) | Security types: `mjrt_t`, `mjweb_t`, and the controllers' locked-down run type |
| Viewer **Escape** button (secure image) | The controller's network connection refused by the policy, root's file refused by its mode ([`SECURITY.md`](SECURITY.md)) |

## Configuration

| File | QNX feature |
|---|---|
| [`qnx/slm-mjrt.xml`](../qnx/slm-mjrt.xml) | System Launch and Monitor: start order (`waitfor`), session dependencies, users, environment, security types (`<SLM:type>`), restart on failure |
| [`qnx/mjrt-start.sh`](../qnx/mjrt-start.sh) | A separate SLM instance (`slm -n`), `-R 60/min` restart budget, `waitfor`, `slmctl` |
| [`qnx/mjrt.secpol`](../qnx/mjrt.secpol), [`scripts/secpol-review.py`](../scripts/secpol-review.py) | Security policy: recorded with `secpolgenerate`, reviewed, enforced with `mkqnximage --secpol=secure` |
| [`qnx/secpol-qemu-x86_64/`](../qnx/secpol-qemu-x86_64) | The policy recorded on QNX 8.0 in QEMU and enforced in the tests, with its review |
| [`qnx/mjrt-trace.sh`](../qnx/mjrt-trace.sh) | `tracelogger` capture and `traceprinter` |
| [`ports/mujoco/`](../ports/mujoco) | QNX recursive makefiles (`common.mk`, `nto-*` variants), `qcc`/`q++` CMake toolchain, `qnxtests.sh` for the target |
| [`cmake/qnx.toolchain.cmake`](../cmake/qnx.toolchain.cmake) | Building mjrt, the controllers and mjweb with the SDP |

## QNX API calls in the code

<!-- BEGIN GENERATED: scripts/qnx-evidence.py -->

### Message passing

| API | Called in |
|---|---|
| `ChannelCreate` | [`mjrt/physics.c`](../mjrt/physics.c#L276) `physics_main()` |
| `ConnectAttach` | [`mjrt/physics.c`](../mjrt/physics.c#L277) `physics_main()` |
| `MsgReceivePulse` | [`mjrt/physics.c`](../mjrt/physics.c#L301) `physics_main()` |
| `MsgSend` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L110) `ctl_open()`<br>[`controllers/ctl_common.c`](../controllers/ctl_common.c#L144) `ctl_step()`<br>[`controllers/ctl_common.c`](../controllers/ctl_common.c#L159) `ctl_hold()` |
| `MsgReply` | [`mjrt/physics.c`](../mjrt/physics.c#L134) `reply_to_controller()`<br>[`mjrt/resmgr.c`](../mjrt/resmgr.c#L231) `read_dir()` |
| `MsgError` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L525) `mj_unblock()` |
| `_RESMGR_NOREPLY` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L233) `read_dir()`<br>[`mjrt/resmgr.c`](../mjrt/resmgr.c#L510) `mj_msg()`<br>[`mjrt/resmgr.c`](../mjrt/resmgr.c#L526) `mj_unblock()` |

### Timers and pulses

| API | Called in |
|---|---|
| `timer_create` | [`mjrt/physics.c`](../mjrt/physics.c#L283) `physics_main()` |
| `timer_settime` | [`mjrt/physics.c`](../mjrt/physics.c#L293) `physics_main()` |
| `SIGEV_PULSE_INIT` | [`mjrt/physics.c`](../mjrt/physics.c#L282) `physics_main()` |

### Scheduling, CPU and memory

| API | Called in |
|---|---|
| `pthread_attr_setschedpolicy` | [`mjrt/physics.c`](../mjrt/physics.c#L327) `physics_start()` |
| `pthread_setschedparam` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L36) `ctl_rt_setup()` |
| `ThreadCtl` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L40) `ctl_rt_setup()`<br>[`mjrt/physics.c`](../mjrt/physics.c#L271) `physics_main()` |
| `pthread_mutexattr_setprotocol` | [`mjrt/main.c`](../mjrt/main.c#L277) `main()` |
| `mlockall` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L43) `ctl_rt_setup()`<br>[`mjrt/main.c`](../mjrt/main.c#L286) `main()` |

### Time

| API | Called in |
|---|---|
| `ClockCycles` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L221) `ctl_compute_begin()`<br>[`controllers/ctl_common.c`](../controllers/ctl_common.c#L226) `ctl_compute_end()`<br>[`mjrt/physics.c`](../mjrt/physics.c#L143) `tick()` |
| `SYSPAGE_ENTRY` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L86) `ctl_open()`<br>[`mjrt/export.c`](../mjrt/export.c#L275) `export_info_text()`<br>[`mjrt/physics.c`](../mjrt/physics.c#L321) `physics_start()` |

### Resource manager

| API | Called in |
|---|---|
| `dispatch_create_channel` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L566) `resmgr_start()` |
| `secpol_resmgr_attach` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L598) `resmgr_start()` |
| `resmgr_attach` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L604) `resmgr_start()` |
| `iofunc_func_init` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L575) `resmgr_start()` |
| `iofunc_attr_init` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L583) `resmgr_start()` |
| `iofunc_open` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L143) `mj_open()` |
| `iofunc_ocb_attach` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L151) `mj_open()` |
| `iofunc_ocb_detach` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L551) `mj_close_ocb()` |
| `iofunc_read_verify` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L273) `mj_read()` |
| `iofunc_write_verify` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L423) `mj_write()` |
| `iofunc_unblock_default` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L528) `mj_unblock()` |
| `thread_pool_create` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L627) `resmgr_start()` |
| `thread_pool_start` | [`mjrt/resmgr.c`](../mjrt/resmgr.c#L628) `resmgr_start()` |

### Security policies

| API | Called in |
|---|---|
| `secpol_transition_type` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L72) `ctl_lockdown()` |

### System logger

| API | Called in |
|---|---|
| `slog2_register` | [`mjrt/events.c`](../mjrt/events.c#L41) `events_init()` |
| `slog2f` | [`mjrt/events.c`](../mjrt/events.c#L67) `event()` |

### Tracelogger

| API | Called in |
|---|---|
| `trace_logi` | [`controllers/ctl_common.c`](../controllers/ctl_common.c#L220) `ctl_compute_begin()`<br>[`controllers/ctl_common.c`](../controllers/ctl_common.c#L227) `ctl_compute_end()`<br>[`mjrt/physics.c`](../mjrt/physics.c#L147) `tick()`<br>[`mjrt/resmgr.c`](../mjrt/resmgr.c#L503) `mj_msg()` |
| `trace_logf` | [`mjrt/events.c`](../mjrt/events.c#L69) `event()` |

### Supervision

| API | Called in |
|---|---|
| `kill` | [`mjrt/physics.c`](../mjrt/physics.c#L200) `tick()`<br>[`mjrt/resmgr.c`](../mjrt/resmgr.c#L356) `do_command()` |

<!-- END GENERATED -->

## In the video

| Time | What is shown |
|---|---|
| _filled in after recording_ | |
