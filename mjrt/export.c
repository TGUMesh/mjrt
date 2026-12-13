/*
 * Text and JSON views of the model and the published state. These are what
 * `cat /dev/mujoco/<scene>/<file>` returns and what mjweb streams to browsers.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syspage.h>

#include "mjrt.h"

char  *g_model_json;
size_t g_model_json_len;

void sb_printf(sbuf_t *s, const char *fmt, ...)
{
    va_list ap;
    for (;;) {
        size_t room = s->cap - s->len;
        va_start(ap, fmt);
        int n = vsnprintf(s->p ? s->p + s->len : NULL, s->p ? room : 0, fmt, ap);
        va_end(ap);
        if (n < 0) {
            return;
        }
        if (s->p && (size_t)n < room) {
            s->len += (size_t)n;
            return;
        }
        size_t cap = s->cap ? s->cap : 1024;
        while (cap - s->len <= (size_t)n) {
            cap *= 2;
        }
        char *p = realloc(s->p, cap);
        if (!p) {
            return;
        }
        s->p = p;
        s->cap = cap;
    }
}

void sb_vec(sbuf_t *s, const double *v, int n, const char *fmt)
{
    sb_printf(s, "[");
    for (int i = 0; i < n; i++) {
        if (i) {
            sb_printf(s, ",");
        }
        sb_printf(s, fmt, v[i]);
    }
    sb_printf(s, "]");
}

static const char *geom_type_name(int t)
{
    switch (t) {
    case mjGEOM_PLANE:     return "plane";
    case mjGEOM_SPHERE:    return "sphere";
    case mjGEOM_CAPSULE:   return "capsule";
    case mjGEOM_ELLIPSOID: return "ellipsoid";
    case mjGEOM_CYLINDER:  return "cylinder";
    case mjGEOM_BOX:       return "box";
    case mjGEOM_MESH:      return "mesh";
    default:               return "other";
    }
}

static const char *name_or(const mjModel *m, int type, int id, const char *fallback)
{
    const char *n = mj_id2name(m, type, id);
    return (n && *n) ? n : fallback;
}

/* MuJoCo uses the material colour unless the geom's own rgba was changed. */
static const float *geom_color(const mjModel *m, int i)
{
    const float *rgba = m->geom_rgba + 4 * i;
    int mat = m->geom_matid[i];
    int is_default = rgba[0] == 0.5f && rgba[1] == 0.5f && rgba[2] == 0.5f && rgba[3] == 1.0f;
    if (mat >= 0 && is_default) {
        return m->mat_rgba + 4 * mat;
    }
    return rgba;
}

char *export_model_json(const mjModel *m, size_t *len)
{
    sbuf_t s = {0};
    char tmp[32];

    sb_printf(&s, "{\"name\":\"%s\",\"mujoco\":\"%s\",\"timestep\":%g,",
              (m->names[0] ? m->names : "model"), mj_versionString(), m->opt.timestep);
    sb_printf(&s, "\"nq\":%d,\"nv\":%d,\"nu\":%d,\"nbody\":%d,",
              (int)m->nq, (int)m->nv, (int)m->nu, (int)m->nbody);

    sb_printf(&s, "\"bodies\":[");
    for (int b = 0; b < (int)m->nbody; b++) {
        snprintf(tmp, sizeof tmp, "body%d", b);
        sb_printf(&s, "%s{\"id\":%d,\"name\":\"%s\",\"parent\":%d,\"mass\":%.4g}", b ? "," : "",
                  b, name_or(m, mjOBJ_BODY, b, tmp), m->body_parentid[b], m->body_mass[b]);
    }
    sb_printf(&s, "],\"geoms\":[");
    for (int i = 0; i < (int)m->ngeom; i++) {
        const float *c = geom_color(m, i);
        snprintf(tmp, sizeof tmp, "geom%d", i);
        sb_printf(&s, "%s{\"id\":%d,\"name\":\"%s\",\"body\":%d,\"type\":\"%s\",\"group\":%d,", i ? "," : "",
                  i, name_or(m, mjOBJ_GEOM, i, tmp), m->geom_bodyid[i], geom_type_name(m->geom_type[i]),
                  m->geom_group[i]);
        sb_printf(&s, "\"size\":");
        sb_vec(&s, m->geom_size + 3 * i, 3, "%.5g");
        sb_printf(&s, ",\"pos\":");
        sb_vec(&s, m->geom_pos + 3 * i, 3, "%.5g");
        sb_printf(&s, ",\"quat\":");
        sb_vec(&s, m->geom_quat + 4 * i, 4, "%.6g");
        sb_printf(&s, ",\"rgba\":[%.3g,%.3g,%.3g,%.3g]}", c[0], c[1], c[2], c[3]);
    }
    sb_printf(&s, "],\"actuators\":[");
    for (int i = 0; i < (int)m->nu; i++) {
        snprintf(tmp, sizeof tmp, "act%d", i);
        sb_printf(&s, "%s{\"name\":\"%s\",\"ctrlrange\":[%g,%g]}", i ? "," : "",
                  name_or(m, mjOBJ_ACTUATOR, i, tmp), m->actuator_ctrlrange[2 * i], m->actuator_ctrlrange[2 * i + 1]);
    }
    sb_printf(&s, "],\"keyframes\":[");
    for (int k = 0; k < (int)m->nkey; k++) {
        snprintf(tmp, sizeof tmp, "key%d", k);
        sb_printf(&s, "%s\"%s\"", k ? "," : "", name_or(m, mjOBJ_KEY, k, tmp));
    }
    sb_printf(&s, "]}\n");
    *len = s.len;
    return s.p;
}

/* Snapshot of the published state, taken under g.lock and formatted outside it,
 * so a slow reader never delays the physics thread by more than a memcpy. */
typedef struct {
    uint64_t tick;
    double   time;
    uint32_t epoch;
    int      safe, forced, paused, ctl_open, ctl_missed, ctl_drives;
    pid_t    ctl_pid;
    uint32_t ctl_restarts;
    mjrt_stats_t st;
    mjrt_env_t env;
    double   qpos[MJRT_MAX_Q], qvel[MJRT_MAX_V], ctrl[MJRT_MAX_U], sensor[MJRT_MAX_S];
    double  *xpos, *xquat;
} snap_t;

static void take_snapshot(snap_t *s)
{
    int nb = g.nbody;
    pthread_mutex_lock(&g.lock);
    s->tick = g.tick;
    s->time = g.time;
    s->epoch = g.epoch;
    s->safe = g.safe_active;
    s->forced = g.force_safe;
    s->paused = g.paused;
    s->ctl_open = g.ctl_open;
    s->ctl_missed = g.ctl_missed;
    s->ctl_drives = g.ctl_drives;
    s->ctl_pid = g.ctl_pid;
    s->ctl_restarts = g.ctl_restarts;
    s->st = g.stats;
    s->env = g.env;
    memcpy(s->qpos, g.s_qpos, sizeof(double) * (size_t)g.nq);
    memcpy(s->qvel, g.s_qvel, sizeof(double) * (size_t)g.nv);
    memcpy(s->ctrl, g.s_ctrl, sizeof(double) * (size_t)g.nu);
    memcpy(s->sensor, g.s_sensor, sizeof(double) * (size_t)g.nsensordata);
    memcpy(s->xpos, g.s_xpos, sizeof(double) * 3 * (size_t)nb);
    memcpy(s->xquat, g.s_xquat, sizeof(double) * 4 * (size_t)nb);
    pthread_mutex_unlock(&g.lock);
}

static int snapshot_alloc(snap_t *s)
{
    s->xpos = malloc(sizeof(double) * 3 * (size_t)g.nbody);
    s->xquat = malloc(sizeof(double) * 4 * (size_t)g.nbody);
    return (s->xpos && s->xquat) ? 0 : -1;
}

static void snapshot_free(snap_t *s)
{
    free(s->xpos);
    free(s->xquat);
}

char *export_state_json(size_t *len)
{
    snap_t sn;
    sbuf_t s = {0};
    char ev[4096];

    if (snapshot_alloc(&sn) != 0) {
        snapshot_free(&sn);
        return NULL;
    }
    take_snapshot(&sn);
    double avg = sn.st.ticks ? sn.st.step_us_sum / (double)sn.st.ticks : 0.0;

    sb_printf(&s, "{\"scene\":\"%s\",\"tick\":%llu,\"t\":%.4f,\"epoch\":%u,\"safe\":%d,\"forced\":%d,\"paused\":%d,",
              g.cfg.scene, (unsigned long long)sn.tick, sn.time, sn.epoch, sn.safe, sn.forced, sn.paused);
    sb_printf(&s, "\"ctl\":{\"connected\":%d,\"pid\":%d,\"restarts\":%u,\"missed\":%d,\"drives\":%d},",
              sn.ctl_open, (int)sn.ctl_pid, sn.ctl_restarts, sn.ctl_missed, sn.ctl_drives);
    sb_printf(&s, "\"stats\":{\"rate_hz\":%.1f,\"ticks\":%llu,\"overruns\":%llu,\"missed\":%llu,\"rejected\":%llu,"
                  "\"safe_engaged\":%llu,\"watchdog_kills\":%llu,\"step_us\":[%.1f,%.1f,%.1f],\"jitter_us_max\":%.1f,\"hist\":[",
              g.cfg.rate_hz, (unsigned long long)sn.st.ticks, (unsigned long long)sn.st.overruns,
              (unsigned long long)sn.st.missed, (unsigned long long)sn.st.rejected,
              (unsigned long long)sn.st.safe_engaged, (unsigned long long)sn.st.watchdog_kills,
              sn.st.ticks ? sn.st.step_us_min : 0.0, avg, sn.st.step_us_max, sn.st.jitter_us_max);
    for (int i = 0; i < MJRT_HIST_BINS; i++) {
        sb_printf(&s, "%s%llu", i ? "," : "", (unsigned long long)sn.st.hist[i]);
    }
    sb_printf(&s, "]},\"xpos\":");
    sb_vec(&s, sn.xpos, 3 * g.nbody, "%.4f");
    sb_printf(&s, ",\"xquat\":");
    sb_vec(&s, sn.xquat, 4 * g.nbody, "%.5f");
    sb_printf(&s, ",\"qpos\":");
    sb_vec(&s, sn.qpos, g.nq, "%.4f");
    sb_printf(&s, ",\"ctrl\":");
    sb_vec(&s, sn.ctrl, g.nu, "%.3f");
    sb_printf(&s, ",\"sensor\":");
    sb_vec(&s, sn.sensor, g.nsensordata, "%.3f");
    const mjrt_env_t *e = &sn.env;
    sb_printf(&s, ",\"env\":{\"payload\":%d,\"load\":%.2f,\"ramp\":%.2f,\"wind\":%.1f,\"wind_deg\":%.0f,"
                  "\"gust\":%.2f,\"wind_now\":%.1f,\"floor\":\"%s\",\"terrain\":\"%s\",\"ambient\":%.0f,\"up\":%d,\"down\":%d,\"motor_c\":",
              e->body, e->load, e->ramp, e->wind, e->wind_deg, e->gust, e->wind_now,
              env_floor_name(e->floor), env_terrain_name(e->terrain), e->ambient, e->up, e->down);
    sb_vec(&s, e->temp, g.nu, "%.0f");
    sb_printf(&s, ",\"motor_scale\":");
    sb_vec(&s, e->scale, g.nu, "%.2f");
    sb_printf(&s, "}");
    events_json(ev, sizeof ev, 8);
    sb_printf(&s, ",\"events\":%s}\n", ev);
    snapshot_free(&sn);
    *len = s.len;
    return s.p;
}

char *export_vector_text(int which, size_t *len)
{
    snap_t sn;
    sbuf_t s = {0};
    if (snapshot_alloc(&sn) != 0) {
        snapshot_free(&sn);
        return NULL;
    }
    take_snapshot(&sn);
    const double *v = which == 0 ? sn.qpos : which == 1 ? sn.qvel : which == 2 ? sn.ctrl : sn.sensor;
    int n = which == 0 ? g.nq : which == 1 ? g.nv : which == 2 ? g.nu : g.nsensordata;
    for (int i = 0; i < n; i++) {
        sb_printf(&s, "%s%.6g", i ? " " : "", v[i]);
    }
    sb_printf(&s, "\n");
    snapshot_free(&sn);
    *len = s.len;
    return s.p;
}

char *export_info_text(size_t *len)
{
    sbuf_t s = {0};
    static const char *safe_names[] = {"damp", "zero", "hold"};
    sb_printf(&s, "scene        %s\n", g.cfg.scene);
    sb_printf(&s, "model        %s (%s)\n", (g.m->names[0] ? g.m->names : "model"), g.cfg.model_path);
    sb_printf(&s, "mujoco       %s\n", mj_versionString());
    sb_printf(&s, "dims         nq=%d nv=%d nu=%d nbody=%d nsensordata=%d\n", g.nq, g.nv, g.nu, g.nbody, g.nsensordata);
    sb_printf(&s, "timestep     %g s\n", g.m->opt.timestep);
    sb_printf(&s, "rate         %.1f Hz (QNX timer pulse)\n", g.cfg.rate_hz);
    sb_printf(&s, "physics      SCHED_FIFO priority %d, cpu %d\n", g.cfg.prio, g.cfg.cpu);
    sb_printf(&s, "safe action  %s gain %g after %d missed ticks; watchdog %d ms\n",
              safe_names[g.cfg.safe], g.cfg.safe_gain, g.cfg.max_missed, g.cfg.watchdog_ms);
    sb_printf(&s, "clock        %llu cycles/s\n", (unsigned long long)SYSPAGE_ENTRY(qtime)->cycles_per_sec);
    *len = s.len;
    return s.p;
}

char *export_stats_text(size_t *len)
{
    static const char *bins[MJRT_HIST_BINS] = {
        "<5us", "5-10us", "10-20us", "20-50us", "50-100us", "100-200us", "200-500us", "0.5-1ms", ">1ms"};
    snap_t sn;
    sbuf_t s = {0};
    if (snapshot_alloc(&sn) != 0) {
        snapshot_free(&sn);
        return NULL;
    }
    take_snapshot(&sn);
    double avg = sn.st.ticks ? sn.st.step_us_sum / (double)sn.st.ticks : 0.0;
    sb_printf(&s, "ticks            %llu  (sim time %.3f s)\n", (unsigned long long)sn.st.ticks, sn.time);
    sb_printf(&s, "step time        min %.1f  avg %.1f  max %.1f us\n",
              sn.st.ticks ? sn.st.step_us_min : 0.0, avg, sn.st.step_us_max);
    sb_printf(&s, "overruns         %llu  (tick work longer than the period)\n", (unsigned long long)sn.st.overruns);
    sb_printf(&s, "missed commands  %llu\n", (unsigned long long)sn.st.missed);
    sb_printf(&s, "rejected (NaN)   %llu\n", (unsigned long long)sn.st.rejected);
    sb_printf(&s, "safe engaged     %llu times\n", (unsigned long long)sn.st.safe_engaged);
    sb_printf(&s, "watchdog kills   %llu\n", (unsigned long long)sn.st.watchdog_kills);
    sb_printf(&s, "controller       %s pid %d, restarts %u\n",
              sn.ctl_open ? "connected" : "absent", (int)sn.ctl_pid, sn.ctl_restarts);
    sb_printf(&s, "tick jitter      |actual period - nominal period|, max %.1f us\n", sn.st.jitter_us_max);
    for (int i = 0; i < MJRT_HIST_BINS; i++) {
        sb_printf(&s, "  %-10s %llu\n", bins[i], (unsigned long long)sn.st.hist[i]);
    }
    snapshot_free(&sn);
    *len = s.len;
    return s.p;
}

char *export_bodies_text(size_t *len)
{
    snap_t sn;
    sbuf_t s = {0};
    char tmp[32];
    if (snapshot_alloc(&sn) != 0) {
        snapshot_free(&sn);
        return NULL;
    }
    take_snapshot(&sn);
    for (int b = 1; b < g.nbody; b++) {
        snprintf(tmp, sizeof tmp, "body%d", b);
        sb_printf(&s, "%2d %-14s %8.4f %8.4f %8.4f\n", b, name_or(g.m, mjOBJ_BODY, b, tmp),
                  sn.xpos[3 * b], sn.xpos[3 * b + 1], sn.xpos[3 * b + 2]);
    }
    snapshot_free(&sn);
    *len = s.len;
    return s.p;
}

char *export_env_text(size_t *len)
{
    snap_t sn;
    sbuf_t s = {0};
    if (snapshot_alloc(&sn) != 0) {
        snapshot_free(&sn);
        return NULL;
    }
    take_snapshot(&sn);
    const mjrt_env_t *e = &sn.env;
    if (e->body > 0) {
        sb_printf(&s, "load     %.2f kg on %s%s\n", e->load, name_or(g.m, mjOBJ_BODY, e->body, "?"),
                  e->ramp > 0.0 ? " (ramp running)" : "");
        sb_printf(&s, "robot    %s\n", e->down ? "DOWN" : e->up ? "standing" : "not standing yet");
    }
    sb_printf(&s, "wind     %.1f m/s towards %.0f deg, gust %.2f (now %.1f m/s)\n",
              e->wind, e->wind_deg, e->gust, e->wind_now);
    sb_printf(&s, "floor    %s\n", env_floor_name(e->floor));
    sb_printf(&s, "terrain  %s\n", env_terrain_name(e->terrain));
    sb_printf(&s, "ambient  %.0f C\n", e->ambient);
    for (int i = 0; i < g.nu; i++) {
        sb_printf(&s, "motor    %-16s %5.1f C  %3.0f%%\n", name_or(g.m, mjOBJ_ACTUATOR, i, "?"),
                  e->temp[i], 100.0 * e->scale[i]);
    }
    snapshot_free(&sn);
    *len = s.len;
    return s.p;
}
