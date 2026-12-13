/*
 * mjrt physics thread: a QNX timer delivers a pulse every period; each pulse
 * applies the controller's command (or the safe action), steps MuJoCo,
 * publishes the new state and releases the waiting controller with MsgReply().
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <sys/neutrino.h>
#include <sys/siginfo.h>
#include <sys/syspage.h>

#include "mjrt.h"

#define PULSE_TICK (_PULSE_CODE_MINAVAIL + 1)

static uint64_t cps;            /* ClockCycles() per second */
static uint64_t period_cycles;
static int      watchdog_ticks; /* 0: off */
static int      watchdog_fired;

static unsigned cycles_to_ns(uint64_t c)
{
    return (unsigned)((double)c * 1e9 / (double)cps);
}

static int hist_bin(double us)
{
    static const double edges[MJRT_HIST_BINS - 1] = {5, 10, 20, 50, 100, 200, 500, 1000};
    int b = 0;
    while (b < MJRT_HIST_BINS - 1 && us >= edges[b]) {
        b++;
    }
    return b;
}

/* Safe action: written into d->ctrl. Caller holds g.lock. */
void physics_apply_safe_action(void)
{
    const mjModel *m = g.m;
    mjData *d = g.d;
    for (int i = 0; i < g.nu; i++) {
        double u = 0.0;
        if (g.cfg.safe == SAFE_HOLD) {
            continue;                         /* keep the last applied command */
        }
        if (g.cfg.safe == SAFE_DAMP && m->actuator_trntype[i] == mjTRN_JOINT) {
            int jnt = m->actuator_trnid[2 * i];
            double gear = m->actuator_gear[6 * i];
            double qd = d->qvel[m->jnt_dofadr[jnt]];
            /* generalized force -gain*qdot, expressed in control units */
            u = gear != 0.0 ? -g.cfg.safe_gain * qd / gear : 0.0;
        }
        double lo = m->actuator_ctrlrange[2 * i], hi = m->actuator_ctrlrange[2 * i + 1];
        if (lo < hi) {
            u = u < lo ? lo : (u > hi ? hi : u);
        }
        d->ctrl[i] = u;
    }
}

static void do_reset(void)
{
    int key = g.reset_key >= 0 ? g.reset_key : g.init_key;
    if (key >= 0) {
        mj_resetDataKeyframe(g.m, g.d, key);
    } else {
        mj_resetData(g.m, g.d);
    }
    mj_forward(g.m, g.d);
    memset(g.push, 0, sizeof g.push);
    env_on_reset();
    drive_clear();
    g.epoch++;
    g.reset_pending = 0;
    g.reset_key = -1;
    event("reset (epoch %u)%s%s", g.epoch, key >= 0 ? " to keyframe " : "",
          key >= 0 ? mj_id2name(g.m, mjOBJ_KEY, key) : "");
}

static const char *safe_reason(void)
{
    if (g.force_safe) return "forced by operator";
    if (!g.ctl_open)  return "no controller connected";
    if (g.ctl_bad)    return "controller sent an invalid command (NaN/Inf)";
    if (g.ctl_hold)   return "controller asked for it (it has no valid command)";
    return "controller missed its deadline";
}

static void publish(void)
{
    mjData *d = g.d;
    g.tick++;
    g.time = d->time;
    memcpy(g.s_qpos, d->qpos, sizeof(double) * (size_t)g.nq);
    memcpy(g.s_qvel, d->qvel, sizeof(double) * (size_t)g.nv);
    memcpy(g.s_ctrl, d->ctrl, sizeof(double) * (size_t)g.nu);
    memcpy(g.s_sensor, d->sensordata, sizeof(double) * (size_t)g.nsensordata);
    memcpy(g.s_xpos, d->xpos, sizeof(double) * 3 * (size_t)g.nbody);
    memcpy(g.s_xquat, d->xquat, sizeof(double) * 4 * (size_t)g.nbody);
}

static void reply_to_controller(void)
{
    static mjrt_step_rep_t rep;     /* only the physics thread touches it */
    const mjData *d = g.d;

    if (!g.ctl_rcvid) {
        return;
    }
    rep.tick = g.tick;
    rep.time = d->time;
    rep.epoch = g.epoch;
    rep.status = (g.safe_active ? MJRT_ST_SAFE : 0u) | (g.paused ? MJRT_ST_PAUSED : 0u);
    rep.fault = g.fault_pending;
    g.fault_pending = MJRT_FAULT_NONE;
    rep.action = g.drive.action;
    g.drive.action = MJRT_ACT_NONE;
    memcpy(rep.drive, g.drive.v, sizeof rep.drive);
    rep.nq = (uint32_t)g.nq;
    rep.nv = (uint32_t)g.nv;
    rep.nu = (uint32_t)g.nu;
    rep.nsensordata = (uint32_t)g.nsensordata;
    memcpy(rep.qpos, d->qpos, sizeof(double) * (size_t)g.nq);
    memcpy(rep.qvel, d->qvel, sizeof(double) * (size_t)g.nv);
    memcpy(rep.sensordata, d->sensordata, sizeof(double) * (size_t)g.nsensordata);
    if (MsgReply(g.ctl_rcvid, EOK, &rep, sizeof rep) == -1 && errno != ESRCH) {
        event("MsgReply to controller failed: %s", strerror(errno));
    }
    g.ctl_rcvid = 0;
}

static void tick(void)
{
    static uint64_t prev;
    uint64_t c0 = ClockCycles();
    mjData *d = g.d;
    unsigned tno = (unsigned)(g.tick + 1);   /* the tick this pulse produces (trace markers) */

    trace_logi(MJRT_TR_TICK_BEGIN, tno, g.epoch);
    pthread_mutex_lock(&g.lock);

    if (g.exit_tick && g.tick >= g.exit_tick) {
        /* The playground accepted a new model (mjrt_reload): leave, and SLM starts
         * mjrt again, which loads it. The controller's next MsgSend fails, it exits
         * too, and SLM restarts it for the new model. */
        event("restarting with the new model");
        exit(MJRT_EXIT_RELOAD);
    }
    if (g.reset_pending) {
        do_reset();
    }

    /* 1. controller command or safe action.
     * "missed": no valid command for this tick (deadline). "silent": no message
     * at all (a hung process). A rejected NaN command is neither: the controller
     * is alive but wrong, so it gets the safe action until it sends valid output. */
    if (g.ctl_heard) {
        g.ctl_heard = 0;
        g.ctl_silent = 0;
        watchdog_fired = 0;
    } else if (g.ctl_open) {
        g.ctl_silent++;
    }
    if (g.ctl_fresh) {
        memcpy(d->ctrl, g.ctl_cmd, sizeof(double) * (size_t)g.nu);
        g.ctl_fresh = 0;
        g.ctl_missed = 0;
    } else if (g.ctl_open && !g.ctl_bad && !g.ctl_hold) {
        g.ctl_missed++;
        g.stats.missed++;
    }
    int want_safe = g.force_safe || !g.ctl_open || g.ctl_bad || g.ctl_hold ||
                    g.ctl_missed > g.cfg.max_missed;
    if (want_safe) {
        physics_apply_safe_action();
    }
    if (want_safe != g.safe_active) {
        if (want_safe) {
            g.stats.safe_engaged++;
            event("SAFE ACTION ENGAGED: %s", safe_reason());
        } else {
            event("safe action released: controller back in control");
        }
        g.safe_active = want_safe;
    }

    /* 2. watchdog: a controller that stays silent is killed; SLM restarts it */
    if (watchdog_ticks && g.ctl_open && !watchdog_fired && g.ctl_silent >= watchdog_ticks && g.ctl_pid > 0) {
        watchdog_fired = 1;
        g.stats.watchdog_kills++;
        event("watchdog: controller pid %d silent for %d ms, sending SIGKILL", (int)g.ctl_pid, g.cfg.watchdog_ms);
        kill(g.ctl_pid, SIGKILL);
    }

    /* What the motors deliver can be less than the command (hot or weak motors). The
     * command itself is kept: a later tick without a fresh one applies it again. */
    static double cmd[MJRT_MAX_U];
    double dt = g.m->opt.timestep;
    memcpy(cmd, d->ctrl, sizeof(double) * (size_t)g.nu);
    if (!g.paused) {
        env_limit_motors(d, dt);
    }

    /* 3. operator pushes and the wind, for this step only */
    for (int i = 0; i < (int)(sizeof g.push / sizeof g.push[0]); i++) {
        if (g.push[i].ticks_left > 0) {
            double *f = d->xfrc_applied + 6 * g.push[i].body;
            f[0] += g.push[i].f[0];
            f[1] += g.push[i].f[1];
            f[2] += g.push[i].f[2];
            g.push[i].ticks_left--;
        }
    }
    if (!g.paused) {
        env_apply_wind(d, dt);
    }

    /* 4. physics */
    if (!g.paused) {
        uint64_t s0 = ClockCycles();
        mj_step(g.m, d);
        trace_logi(MJRT_TR_STEP_DONE, tno, cycles_to_ns(ClockCycles() - s0));
        drive_tick(dt);
        env_after_step(d, dt);
    }
    memset(d->xfrc_applied, 0, sizeof(double) * 6 * (size_t)g.nbody);

    /* 5. publish and release the controller */
    publish();
    trace_logi(MJRT_TR_REPLY, tno, g.ctl_rcvid != 0);
    memcpy(d->ctrl, cmd, sizeof(double) * (size_t)g.nu);
    reply_to_controller();

    /* 6. our own timing (ClockCycles: free-running CPU cycle counter) */
    uint64_t c1 = ClockCycles();
    double step_us = (double)(c1 - c0) * 1e6 / (double)cps;
    mjrt_stats_t *st = &g.stats;
    st->ticks++;
    if (st->ticks == 1 || step_us < st->step_us_min) st->step_us_min = step_us;
    if (step_us > st->step_us_max) st->step_us_max = step_us;
    st->step_us_sum += step_us;
    if (c1 - c0 > period_cycles) st->overruns++;
    if (prev) {
        double dp = (double)(int64_t)(c0 - prev - period_cycles) * 1e6 / (double)cps;
        double jitter = fabs(dp);
        st->hist[hist_bin(jitter)]++;
        if (jitter > st->jitter_us_max) st->jitter_us_max = jitter;
    }
    prev = c0;

    pthread_mutex_unlock(&g.lock);
    trace_logi(MJRT_TR_TICK_END, tno, cycles_to_ns(c1 - c0));
}

static void *physics_main(void *arg)
{
    (void)arg;
    struct sigevent ev;
    timer_t timer;

    if (g.cfg.cpu >= 0) {
        unsigned mask = 1u << g.cfg.cpu;
        if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)mask) == -1) {
            event("warning: could not pin physics thread to cpu %d: %s", g.cfg.cpu, strerror(errno));
        }
    }

    int chid = ChannelCreate(0);
    int coid = chid == -1 ? -1 : ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        event("fatal: channel setup failed: %s", strerror(errno));
        exit(EXIT_FAILURE);
    }
    SIGEV_PULSE_INIT(&ev, coid, g.cfg.prio, PULSE_TICK, 0);
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1) {
        event("fatal: timer_create failed: %s", strerror(errno));
        exit(EXIT_FAILURE);
    }
    long long period_ns = (long long)(1e9 / g.cfg.rate_hz + 0.5);
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    its.it_interval.tv_sec = (time_t)(period_ns / 1000000000LL);
    its.it_interval.tv_nsec = (long)(period_ns % 1000000000LL);
    its.it_value = its.it_interval;
    if (timer_settime(timer, 0, &its, NULL) == -1) {
        event("fatal: timer_settime failed: %s", strerror(errno));
        exit(EXIT_FAILURE);
    }
    event("physics running: %.1f Hz, SCHED_FIFO %d, cpu %d", g.cfg.rate_hz, g.cfg.prio, g.cfg.cpu);

    for (;;) {
        struct _pulse pulse;
        if (MsgReceivePulse(chid, &pulse, sizeof pulse, NULL) == -1) {
            if (errno == EINTR) {
                continue;
            }
            event("fatal: MsgReceivePulse failed: %s", strerror(errno));
            exit(EXIT_FAILURE);
        }
        if (pulse.code == PULSE_TICK) {
            tick();
        }
    }
    return NULL;
}

int physics_start(void)
{
    pthread_attr_t attr;
    struct sched_param sp;
    pthread_t tid;

    cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    period_cycles = (uint64_t)((double)cps / g.cfg.rate_hz + 0.5);
    watchdog_ticks = g.cfg.watchdog_ms > 0 ? (int)(g.cfg.watchdog_ms * g.cfg.rate_hz / 1000.0 + 0.5) : 0;

    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = g.cfg.prio;
    pthread_attr_setschedparam(&attr, &sp);
    int rc = pthread_create(&tid, &attr, physics_main, NULL);
    pthread_attr_destroy(&attr);
    if (rc != EOK) {
        fprintf(stderr, "mjrt: cannot start physics thread: %s\n", strerror(rc));
        return -1;
    }
    pthread_setname_np(tid, "physics");
    return 0;
}
