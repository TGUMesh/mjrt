/*
 * Loopback transport for the mjrt controllers (tests only).
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * Implements controllers/ctl_common.h without mjrt: ctl_step() applies the
 * command to an in-process MuJoCo simulation and calls mj_step() once, which is
 * what mjrt's physics tick does when a controller meets its deadline. The
 * controllers' own source files are compiled unchanged against it, so their
 * control laws can be tested against MuJoCo's C library on any host, in CI, or
 * on QNX itself, with no resource manager involved.
 *
 * Environment:
 *   LOOPBACK_MODEL    model XML to simulate (required)
 *   LOOPBACK_KEY      keyframe to start from (optional)
 *   LOOPBACK_SECONDS  simulated duration (default 6)
 *   LOOPBACK_PUSH     "t0 duration body fx fy fz": a force on a body, in N (optional)
 *   LOOPBACK_DRIVE    "t vx vy turn; t jump; ...": what the operator asks for, from time t
 *                     on: a speed, or jump, sit, lie, stand, wave (optional)
 *   LOOPBACK_TERRAIN  "body x y": put this mocap body there, on the floor (optional)
 *   LOOPBACK_TRACE    CSV file: time and qpos after every tick (optional)
 *   LOOPBACK_SAMPLE   seconds: print time and qpos (CSV) this often, before the final line (optional)
 *   LOOPBACK_COPY     "t src dst": at simulated time t, replace file dst with a copy of
 *                     src (tests ctl_lua's reloading of its code; optional)
 *
 * ctl_hold() (the controller asks for the safe action) applies zero commands and is
 * counted in the final line's "holds"; "drives" is whether the controller says that it can
 * be driven; the controller's notes go to stderr.
 * When the time is up it prints one JSON line with the final state and exits 0.
 * A command with the wrong size or a NaN/Inf entry exits 2 at once.
 */
#define _POSIX_C_SOURCE 200809L   /* clock_gettime() under -std=c11 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <mujoco/mujoco.h>

#include "ctl_common.h"

static mjModel *sim_m;
static mjData  *sim_d;
static double   t_end = 6.0;
static struct {
    double t0, dur, f[3];
    int    body;
} push = {0.0, 0.0, {0.0, 0.0, 0.0}, -1};
static struct { double t, v[3]; uint32_t action; } drives[32];
static int      ndrives, next_drive;
static double   drive[3];
static int      drivable;                /* what the controller said last (c->drives) */
static FILE    *trace;
static double   sample, next_sample;     /* LOOPBACK_SAMPLE */
static struct { double t; char src[512], dst[512]; int done; } copy = {0.0, "", "", 1};
static uint64_t holds;
static uint64_t ticks;
static double   us_sum, us_max;
static struct timespec c_start;

static void fill_reply(mjrt_client_t *c)
{
    mjrt_step_rep_t *r = &c->rep;
    r->tick = ticks;
    r->time = sim_d->time;
    r->epoch = 0;
    r->status = 0;
    r->fault = MJRT_FAULT_NONE;
    r->action = MJRT_ACT_NONE;
    while (next_drive < ndrives && drives[next_drive].t <= sim_d->time + 1e-9) {
        if (drives[next_drive].action != MJRT_ACT_NONE) {
            r->action = drives[next_drive].action;
        } else {
            memcpy(drive, drives[next_drive].v, sizeof drive);
        }
        next_drive++;
    }
    memcpy(r->drive, drive, sizeof r->drive);
    r->nq = (uint32_t)sim_m->nq;
    r->nv = (uint32_t)sim_m->nv;
    r->nu = (uint32_t)sim_m->nu;
    r->nsensordata = (uint32_t)sim_m->nsensordata;
    memcpy(r->qpos, sim_d->qpos, sizeof(double) * (size_t)sim_m->nq);
    memcpy(r->qvel, sim_d->qvel, sizeof(double) * (size_t)sim_m->nv);
    memcpy(r->sensordata, sim_d->sensordata, sizeof(double) * (size_t)sim_m->nsensordata);
}

/* LOOPBACK_DRIVE: 0, or -1 if it makes no sense */
static int parse_drives(const char *s)
{
    static const char *names[] = {"", "jump", "sit", "lie", "stand", "wave"};   /* enum mjrt_action */
    while (*s && ndrives < (int)(sizeof drives / sizeof drives[0])) {
        char part[96], word[16];
        size_t n = strcspn(s, ";");
        if (n >= sizeof part) {
            return -1;
        }
        memcpy(part, s, n);
        part[n] = '\0';
        s += n + (s[n] == ';');
        double *v = drives[ndrives].v;
        if (sscanf(part, "%lf %lf %lf %lf", &drives[ndrives].t, &v[0], &v[1], &v[2]) != 4) {
            if (sscanf(part, "%lf %15s", &drives[ndrives].t, word) != 2) {
                return -1;
            }
            for (uint32_t a = 1; a < sizeof names / sizeof names[0]; a++) {
                if (!strcmp(word, names[a])) {
                    drives[ndrives].action = a;
                }
            }
            if (drives[ndrives].action == MJRT_ACT_NONE) {
                return -1;
            }
        }
        ndrives++;
    }
    return *s ? -1 : 0;
}

static void write_row(FILE *f, int digits)
{
    fprintf(f, "%.9g", sim_d->time);
    for (int i = 0; i < sim_m->nq; i++) {
        fprintf(f, ",%.*g", digits, sim_d->qpos[i]);
    }
    fputc('\n', f);
}

static void write_trace(void)
{
    if (trace) {
        write_row(trace, 17);
    }
    if (sample > 0.0 && sim_d->time >= next_sample - 1e-9) {
        write_row(stdout, 7);
        next_sample += sample;
    }
}

static void finish(void)
{
    if (trace) {
        fclose(trace);
    }
    printf("{\"time\": %.6f, \"ticks\": %llu, \"holds\": %llu, \"drives\": %s, \"compute_us_avg\": %.3f, \"compute_us_max\": %.3f, \"qpos\": [",
           sim_d->time, (unsigned long long)ticks, (unsigned long long)holds, drivable ? "true" : "false",
           ticks ? us_sum / (double)ticks : 0.0, us_max);
    for (int i = 0; i < sim_m->nq; i++) {
        printf("%s%.17g", i ? ", " : "", sim_d->qpos[i]);
    }
    printf("], \"qvel\": [");
    for (int i = 0; i < sim_m->nv; i++) {
        printf("%s%.17g", i ? ", " : "", sim_d->qvel[i]);
    }
    printf("]}\n");
    fflush(stdout);
    exit(0);
}

void ctl_rt_setup(const char *who, int prio, int cpu)
{
    (void)who; (void)prio; (void)cpu;
}

void ctl_settle(const char *who, int ms)
{
    (void)who; (void)ms;
}

int ctl_open(mjrt_client_t *c, const char *scene)
{
    char err[1000] = "";
    const char *path = getenv("LOOPBACK_MODEL");
    if (!path || !*path) {
        fprintf(stderr, "loopback: set LOOPBACK_MODEL to the model XML\n");
        return -1;
    }
    sim_m = mj_loadXML(path, NULL, err, sizeof err);
    if (!sim_m) {
        fprintf(stderr, "loopback: cannot load %s: %s\n", path, err);
        return -1;
    }
    sim_d = mj_makeData(sim_m);
    const char *key = getenv("LOOPBACK_KEY");
    if (key && *key) {
        int k = mj_name2id(sim_m, mjOBJ_KEY, key);
        if (k < 0) {
            fprintf(stderr, "loopback: no keyframe named %s\n", key);
            return -1;
        }
        mj_resetDataKeyframe(sim_m, sim_d, k);
    }
    const char *te = getenv("LOOPBACK_TERRAIN");
    if (te && *te) {
        char body[64];
        double at[3] = {0.0, 0.0, 0.0};
        int b = sscanf(te, "%63s %lf %lf", body, &at[0], &at[1]) == 3 ? mj_name2id(sim_m, mjOBJ_BODY, body) : -1;
        if (b < 0 || sim_m->body_mocapid[b] < 0) {
            fprintf(stderr, "loopback: bad LOOPBACK_TERRAIN \"%s\" (want: body x y)\n", te);
            return -1;
        }
        memcpy(sim_d->mocap_pos + 3 * sim_m->body_mocapid[b], at, sizeof at);
    }
    mj_forward(sim_m, sim_d);

    const char *s = getenv("LOOPBACK_SECONDS");
    if (s && *s) {
        t_end = atof(s);
    }
    const char *p = getenv("LOOPBACK_PUSH");
    if (p && *p) {
        char body[64];
        if (sscanf(p, "%lf %lf %63s %lf %lf %lf", &push.t0, &push.dur, body,
                   &push.f[0], &push.f[1], &push.f[2]) != 6 ||
            (push.body = mj_name2id(sim_m, mjOBJ_BODY, body)) < 0) {
            fprintf(stderr, "loopback: bad LOOPBACK_PUSH \"%s\" (want: t0 duration body fx fy fz)\n", p);
            return -1;
        }
    }
    const char *dr = getenv("LOOPBACK_DRIVE");
    if (dr && parse_drives(dr) != 0) {
        fprintf(stderr, "loopback: bad LOOPBACK_DRIVE \"%s\" (want: t vx vy turn; t jump; ...)\n", dr);
        return -1;
    }
    const char *cp = getenv("LOOPBACK_COPY");
    if (cp && *cp) {
        if (sscanf(cp, "%lf %511s %511s", &copy.t, copy.src, copy.dst) != 3) {
            fprintf(stderr, "loopback: bad LOOPBACK_COPY \"%s\" (want: t src dst)\n", cp);
            return -1;
        }
        copy.done = 0;
    }
    const char *sp = getenv("LOOPBACK_SAMPLE");
    if (sp && *sp) {
        sample = atof(sp);
    }
    const char *tp = getenv("LOOPBACK_TRACE");
    if (tp && *tp && !(trace = fopen(tp, "w"))) {
        fprintf(stderr, "loopback: cannot write %s\n", tp);
        return -1;
    }

    memset(c, 0, sizeof *c);
    c->fd = -1;
    fill_reply(c);
    write_trace();
    fprintf(stderr, "loopback: %s as scene '%s' (nq %d, nv %d, nu %d), %.2f s simulated\n",
            path, scene, (int)sim_m->nq, (int)sim_m->nv, (int)sim_m->nu, t_end);
    return 0;
}

static void advance(mjrt_client_t *c)
{
    if (push.body >= 0) {
        int on = sim_d->time >= push.t0 && sim_d->time < push.t0 + push.dur;
        double *f = sim_d->xfrc_applied + 6 * push.body;
        for (int k = 0; k < 3; k++) {
            f[k] = on ? push.f[k] : 0.0;
        }
    }
    mj_step(sim_m, sim_d);
    ticks++;
    fill_reply(c);
    write_trace();
    if (!copy.done && sim_d->time >= copy.t) {
        char tmp[600];
        FILE *in = fopen(copy.src, "rb");
        snprintf(tmp, sizeof tmp, "%s.tmp", copy.dst);
        FILE *out = fopen(tmp, "wb");
        int ch;
        while (in && out && (ch = fgetc(in)) != EOF) {
            fputc(ch, out);
        }
        if (in) fclose(in);
        if (out) fclose(out);
        if (!in || !out || rename(tmp, copy.dst) != 0) {
            fprintf(stderr, "loopback: LOOPBACK_COPY failed\n");
            exit(2);
        }
        fprintf(stderr, "loopback: t=%.3f replaced %s\n", sim_d->time, copy.dst);
        copy.done = 1;
    }
    if (sim_d->time >= t_end - 0.5 * sim_m->opt.timestep) {
        finish();
    }
}

int ctl_hold(mjrt_client_t *c)
{
    if (holds++ == 0) {
        fprintf(stderr, "loopback: t=%.4f the controller asks for the safe action\n", sim_d->time);
    }
    mju_zero(sim_d->ctrl, sim_m->nu);
    advance(c);
    return 0;
}

int ctl_step(mjrt_client_t *c, const double *ctrl, int nu)
{
    if (nu != sim_m->nu) {
        fprintf(stderr, "loopback: command has %d entries, the model has %d actuators\n", nu, (int)sim_m->nu);
        exit(2);
    }
    for (int i = 0; i < nu; i++) {
        if (!isfinite(ctrl[i])) {
            fprintf(stderr, "loopback: non-finite command for actuator %d at t=%.4f\n", i, sim_d->time);
            exit(2);
        }
        sim_d->ctrl[i] = ctrl[i];
    }
    drivable = c->drives;
    advance(c);
    return 0;
}

void ctl_note(mjrt_client_t *c, const char *fmt, ...)
{
    char text[MJRT_NOTE_LEN];
    va_list ap;
    (void)c;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    fprintf(stderr, "loopback: controller says: %s\n", text);
}

int ctl_handle_faults(mjrt_client_t *c, const char *who)
{
    (void)c; (void)who;
    return 0;
}

void ctl_compute_begin(mjrt_client_t *c)
{
    (void)c;
    clock_gettime(CLOCK_MONOTONIC, &c_start);
}

void ctl_compute_end(mjrt_client_t *c)
{
    struct timespec now;
    (void)c;
    clock_gettime(CLOCK_MONOTONIC, &now);
    double us = (double)(now.tv_sec - c_start.tv_sec) * 1e6 + (double)(now.tv_nsec - c_start.tv_nsec) * 1e-3;
    us_sum += us;
    if (us > us_max) {
        us_max = us;
    }
}
