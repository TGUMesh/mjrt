/*
 * mjrt stress test: weight on the robot, wind, a wet or icy floor, rough ground, motor heat.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 *   echo "load 10"         > /dev/mujoco/quadruped/cmd     10 kg of steel plates on its back
 *   echo "load ramp 0.5"   > /dev/mujoco/quadruped/cmd     add 0.5 kg/s until it goes down
 *   echo "wind 15 90 0.5"  > /dev/mujoco/quadruped/cmd     15 m/s towards +y, gusting
 *   echo "floor ice"       > /dev/mujoco/quadruped/cmd     dry, wet or ice
 *   echo "terrain ramp"    > /dev/mujoco/quadruped/cmd     a ramp in front of it; or bumps, or flat
 *   echo "heat 45"         > /dev/mujoco/quadruped/cmd     ambient temperature in C
 *   echo "motor FL_knee 0.3" > /dev/mujoco/quadruped/cmd   that motor gives 30% of its torque
 *   echo "storm"           > /dev/mujoco/quadruped/cmd     a gale and a wet floor
 *   echo "env clear"       > /dev/mujoco/quadruped/cmd
 *   cat /dev/mujoco/quadruped/env
 *
 * The controller is never told about any of this: like a real robot's, it only sees the
 * joints and the torso move. What gives way, and when, follows from the simulation.
 *
 * How far the models go: the load is real mass and inertia on the payload body. Wind is
 * drag (F = 1/2 rho Cd A v^2) on that body and its load; the legs' drag is left out. A wet
 * or icy floor is only a lower friction coefficient. Terrain is geometry in the model: bodies
 * named terrain_<name>, parked below the floor until they are wanted. Motor heat is a first-order
 * temperature model with a torque limit that falls when the motor is hot; its constants
 * are illustrative, not a datasheet's. host/mjrt_ref/env.py is the same in Python.
 *
 * Every function is called with g.lock held, except env_init().
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "mjrt.h"

#define LOAD_MAX      60.0              /* kg */
#define PLATE_HX      0.15              /* half footprint of the plates, m */
#define PLATE_HY      0.09
#define PLATE_RHO     (7850.0 * 0.5)    /* steel, loosely stacked, kg/m^3 */
#define RAMP_DT       0.25              /* s between the load steps of a ramp */
#define RAMP_MAX      5.0               /* kg/s */
#define WIND_MAX      30.0              /* m/s at WIND_REF height */
#define WIND_REF      0.32              /* m; the wind is weaker near the ground (log profile) */
#define WIND_Z0       0.01
#define RHO_CD        (1.2 * 1.1)       /* air density * drag coefficient of a box */
#define GUST_TAU      1.0               /* s */
#define GUST_SIGMA    0.5               /* relative speed */
#define AMBIENT       25.0
#define T_RISE        585.0             /* K at full torque for ever (so a third of it: +65 K) */
#define T_TAU         60.0              /* s */
#define T_WARN        90.0              /* full torque below, */
#define T_CUT         130.0             /* none above */
#define UP_SECONDS    0.5               /* standing this long counts as up */
#define DOWN_SECONDS  0.3               /* not standing this long counts as down */
#define TERRAIN       "terrain_"        /* bodies with this prefix, and mocap="true" */
#define TERRAIN_AHEAD 0.6               /* m in front of the robot's middle */
#define HELD_SECONDS  1.0               /* "held": the load this long before going down */

static const char  *floor_names[] = {"dry", "wet", "ice"};
static const double floor_mu[] = {-1.0, 0.5, 0.1};

static mjData *scratch;                 /* mj_setConst() works in here, not in the live state */
static double *orig_mu;                 /* the model's sliding friction, per geom */
static struct {                         /* the payload body as the model has it */
    double mass, ipos[3], iquat[4], inertia[3];
    mjtByte sameframe;
} orig;
static double half[3], seat;            /* the body's first geom: half sizes, top surface */
static int    is_motor[MJRT_MAX_U];     /* a torque motor with a limit: what heat applies to */
static uint32_t rng = 0x9E3779B9u;      /* fixed seed: the same gusts on every run */

#define HISTORY 16
static struct { double at, kg; } history[HISTORY];   /* load before each ramp step */
static int nhistory;
static double up_for, down_for, ramp_wait, env_time;

static void clear_values(void)
{
    mjrt_env_t *e = &g.env;
    e->ramp = e->wind = e->wind_deg = e->gust = e->wind_now = e->gust_x = 0.0;
    ramp_wait = 0.0;
    nhistory = 0;
    e->floor = 0;
    e->ambient = AMBIENT;
    for (int i = 0; i < g.nu; i++) {
        e->temp[i] = AMBIENT;
        e->scale[i] = 1.0;
        e->hot[i] = 0;
    }
}

int env_init(void)
{
    const mjModel *m = g.m;
    mjrt_env_t *e = &g.env;

    e->body = -1;
    if (g.cfg.payload_body) {
        e->body = mj_name2id(m, mjOBJ_BODY, g.cfg.payload_body);
        if (e->body <= 0) {
            fprintf(stderr, "mjrt: -B: no body named '%s'\n", g.cfg.payload_body);
            return -1;
        }
        int b = e->body;
        orig.mass = m->body_mass[b];
        memcpy(orig.ipos, m->body_ipos + 3 * b, sizeof orig.ipos);
        memcpy(orig.iquat, m->body_iquat + 4 * b, sizeof orig.iquat);
        memcpy(orig.inertia, m->body_inertia + 3 * b, sizeof orig.inertia);
        orig.sameframe = m->body_sameframe[b];
    }
    e->wind_body = e->body > 0 ? e->body : (g.nbody > 1 ? 1 : 0);
    if (m->body_geomnum[e->wind_body] > 0) {
        int k = m->body_geomadr[e->wind_body];
        memcpy(half, m->geom_aabb + 6 * k + 3, sizeof half);
        seat = m->geom_pos[3 * k + 2] + m->geom_aabb[6 * k + 2] + m->geom_aabb[6 * k + 5];
    }
    for (int i = 0; i < g.nu; i++) {
        is_motor[i] = m->actuator_gaintype[i] == mjGAIN_FIXED && m->actuator_biastype[i] == mjBIAS_NONE &&
                      m->actuator_ctrlrange[2 * i] < m->actuator_ctrlrange[2 * i + 1];
    }
    orig_mu = malloc(sizeof(double) * (size_t)(m->ngeom ? m->ngeom : 1));
    scratch = mj_makeData(m);
    if (!orig_mu || !scratch) {
        fprintf(stderr, "mjrt: out of memory\n");
        return -1;
    }
    for (int i = 0; i < (int)m->ngeom; i++) {
        orig_mu[i] = m->geom_friction[3 * i];
    }
    clear_values();
    return 0;
}

/* ---------------------------------------------------------------- changes to the model */

static double load_height(void)
{
    return g.env.load / (PLATE_RHO * 4.0 * PLATE_HX * PLATE_HY);
}

/* Adds the inertia of mass mm at offset d (parallel axes) to the 3x3 matrix I. */
static void shift_inertia(double *I, double mm, const double *d)
{
    double dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            I[3 * r + c] += mm * ((r == c ? dd : 0.0) - d[r] * d[c]);
        }
    }
}

static void set_load(double kg)
{
    mjModel *m = g.m;
    int b = g.env.body;

    g.env.load = kg;
    if (kg <= 0.0) {
        m->body_mass[b] = orig.mass;
        m->body_sameframe[b] = orig.sameframe;
        memcpy(m->body_ipos + 3 * b, orig.ipos, sizeof orig.ipos);
        memcpy(m->body_iquat + 4 * b, orig.iquat, sizeof orig.iquat);
        memcpy(m->body_inertia + 3 * b, orig.inertia, sizeof orig.inertia);
    } else {
        double h = load_height(), w = 2 * PLATE_HX, d = 2 * PLATE_HY;
        double p[3] = {0, 0, seat + h / 2}, com[3], r1[3], r2[3];
        double total = orig.mass + kg, rot[9], I[9], val[3], vec[9], quat[4];
        for (int k = 0; k < 3; k++) {
            com[k] = (orig.mass * orig.ipos[k] + kg * p[k]) / total;
            r1[k] = orig.ipos[k] - com[k];
            r2[k] = p[k] - com[k];
        }
        mju_quat2Mat(rot, orig.iquat);             /* the body's own inertia, in the body frame */
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                I[3 * r + c] = 0.0;
                for (int k = 0; k < 3; k++) {
                    I[3 * r + c] += rot[3 * r + k] * orig.inertia[k] * rot[3 * c + k];
                }
            }
        }
        shift_inertia(I, orig.mass, r1);
        I[0] += kg / 12.0 * (d * d + h * h);       /* the plates: a solid box */
        I[4] += kg / 12.0 * (w * w + h * h);
        I[8] += kg / 12.0 * (w * w + d * d);
        shift_inertia(I, kg, r2);
        mju_eig3(val, vec, quat, I);
        m->body_mass[b] = total;
        m->body_sameframe[b] = mjSAMEFRAME_NONE;
        memcpy(m->body_ipos + 3 * b, com, sizeof com);
        memcpy(m->body_iquat + 4 * b, quat, sizeof quat);
        memcpy(m->body_inertia + 3 * b, val, sizeof val);
    }
    mj_setConst(m, scratch);                       /* subtree masses, inverse weights */
}

static void set_floor(int kind)
{
    g.env.floor = kind;
    /* A contact uses the larger friction of its two geoms, so lower all of them. */
    for (int i = 0; i < (int)g.m->ngeom; i++) {
        double mu = orig_mu[i];
        g.m->geom_friction[3 * i] = kind && mu > floor_mu[kind] ? floor_mu[kind] : mu;
    }
}

/* Put a terrain body somewhere. Its xpos is set too, so that it shows while the simulation
 * is paused; mj_step() works it out again. */
static void move_terrain(int b, const double *pos, double yaw)
{
    double quat[4] = {cos(yaw / 2), 0.0, 0.0, sin(yaw / 2)};
    int k = g.m->body_mocapid[b];
    memcpy(g.d->mocap_pos + 3 * k, pos, 3 * sizeof(double));
    memcpy(g.d->mocap_quat + 4 * k, quat, sizeof quat);
    memcpy(g.d->xpos + 3 * b, pos, 3 * sizeof(double));
    memcpy(g.d->xquat + 4 * b, quat, sizeof quat);
}

/* Body b (0: none) comes in front of the robot, whichever way it faces; the old one leaves. */
static void set_terrain(int b)
{
    mjrt_env_t *e = &g.env;
    if (e->terrain) {
        move_terrain(e->terrain, g.m->body_pos + 3 * e->terrain, 0.0);
    }
    e->terrain = b;
    if (b) {
        const double *p = g.d->xpos + 3 * e->wind_body, *r = g.d->xmat + 9 * e->wind_body;
        double yaw = atan2(r[3], r[0]);
        double pos[3] = {p[0] + TERRAIN_AHEAD * cos(yaw), p[1] + TERRAIN_AHEAD * sin(yaw), 0.0};
        move_terrain(b, pos, yaw);
    }
}

/* A terrain's body id, 0 for "flat", -1 if the model has no such terrain. */
static int find_terrain(const char *name)
{
    if (!strcasecmp(name, "flat")) {
        return 0;
    }
    for (int b = 1; b < g.nbody; b++) {
        const char *n = mj_id2name(g.m, mjOBJ_BODY, b);
        if (g.m->body_mocapid[b] >= 0 && n && !strncmp(n, TERRAIN, strlen(TERRAIN)) &&
            !strcasecmp(n + strlen(TERRAIN), name)) {
            return b;
        }
    }
    return -1;
}

/* How high the terrain is under body b: the mean of four points, at its corners. */
static double ground_under(const mjData *d, int b)
{
    static const double down[3] = {0.0, 0.0, -1.0};
    const mjModel *m = g.m;
    const double *p = d->xpos + 3 * b, *r = d->xmat + 9 * b;
    double sum = 0.0;
    if (!g.env.terrain) {
        return 0.0;
    }
    for (int c = 0; c < 4; c++) {
        double x = c & 1 ? half[0] : -half[0], y = c & 2 ? half[1] : -half[1], top = 0.0;
        double from[3] = {p[0] + r[0] * x + r[1] * y, p[1] + r[3] * x + r[4] * y, 10.0};
        for (int k = 0; k < m->body_geomnum[g.env.terrain]; k++) {
            int i = m->body_geomadr[g.env.terrain] + k;
            double dist = mju_rayGeom(d->geom_xpos + 3 * i, d->geom_xmat + 9 * i, m->geom_size + 3 * i,
                                      from, down, m->geom_type[i], NULL);
            if (dist >= 0.0) {
                top = fmax(top, from[2] - dist);
            }
        }
        sum += top;
    }
    return sum / 4.0;
}

/* ---------------------------------------------------------------- commands */

static int number(const char *s, double lo, double hi, double *out)
{
    char *end;
    if (!s) {
        return -1;
    }
    double v = strtod(s, &end);
    if (end == s || *end || !(v >= lo && v <= hi)) {      /* also refuses NaN */
        return -1;
    }
    *out = v;
    return 0;
}

int env_command(const char *verb, char *const *arg, int narg)
{
    mjrt_env_t *e = &g.env;
    double a, b = e->wind_deg, c = e->gust;

    if (!strcasecmp(verb, "load")) {
        if (e->body < 0) {
            return ENOTSUP;                        /* no -B: nothing to put it on */
        }
        if (narg == 2 && !strcasecmp(arg[0], "ramp")) {
            if (number(arg[1], 0.0, RAMP_MAX, &a) != 0) {
                return EINVAL;
            }
            if (a > 0.0 && !e->up) {
                return EBUSY;                      /* the robot is down: reset first */
            }
            e->ramp = a;
            ramp_wait = 0.0;
            nhistory = 0;
            return EOK;
        }
        if (narg != 1 || number(arg[0], 0.0, LOAD_MAX, &a) != 0) {
            return EINVAL;
        }
        e->ramp = 0.0;
        set_load(a);
    } else if (!strcasecmp(verb, "wind")) {
        if (narg < 1 || narg > 3 || number(arg[0], 0.0, WIND_MAX, &a) != 0 ||
            (narg > 1 && number(arg[1], -360.0, 360.0, &b) != 0) ||
            (narg > 2 && number(arg[2], 0.0, 1.0, &c) != 0)) {
            return EINVAL;
        }
        e->wind = a;
        e->wind_deg = b;
        e->gust = c;
    } else if (!strcasecmp(verb, "floor")) {
        for (int k = 0; narg == 1 && k < 3; k++) {
            if (!strcasecmp(arg[0], floor_names[k])) {
                set_floor(k);
                return EOK;
            }
        }
        return EINVAL;
    } else if (!strcasecmp(verb, "terrain")) {
        int body = narg == 1 ? find_terrain(arg[0]) : -1;
        if (body < 0) {
            return EINVAL;
        }
        set_terrain(body);
    } else if (!strcasecmp(verb, "heat")) {
        if (narg != 1 || number(arg[0], -40.0, 80.0, &a) != 0) {
            return EINVAL;
        }
        e->ambient = a;
    } else if (!strcasecmp(verb, "motor")) {
        int i = narg == 2 ? mj_name2id(g.m, mjOBJ_ACTUATOR, arg[0]) : -1;
        if (i < 0 || !is_motor[i] || number(arg[1], 0.0, 1.0, &a) != 0) {
            return EINVAL;
        }
        e->scale[i] = a;
    } else if (!strcasecmp(verb, "storm") && narg == 0) {
        e->wind = 15.0;
        e->wind_deg = 90.0;
        e->gust = 0.5;
        set_floor(1);
    } else if (!strcasecmp(verb, "env") && narg == 1 && !strcasecmp(arg[0], "clear")) {
        clear_values();
        if (e->body >= 0) {
            set_load(0.0);
        }
        set_floor(0);
        set_terrain(0);
    } else {
        return EINVAL;
    }
    return EOK;
}

/* ---------------------------------------------------------------- once per tick */

/* Weak and hot motors: the command in d->ctrl becomes what the motor delivers. */
void env_limit_motors(mjData *d, double dt)
{
    const mjModel *m = g.m;
    mjrt_env_t *e = &g.env;
    for (int i = 0; i < g.nu; i++) {
        if (!is_motor[i]) {
            continue;
        }
        double umax = fmax(fabs(m->actuator_ctrlrange[2 * i]), fabs(m->actuator_ctrlrange[2 * i + 1]));
        double cap = umax * fmin(fmax((T_CUT - e->temp[i]) / (T_CUT - T_WARN), 0.0), 1.0);
        double u = fmin(fmax(d->ctrl[i], -cap), cap) * e->scale[i];
        double r = u / umax;
        d->ctrl[i] = u;
        e->temp[i] += dt / T_TAU * (T_RISE * r * r - (e->temp[i] - e->ambient));
        int level = e->temp[i] >= T_CUT - 5.0 ? 2 : e->temp[i] >= T_WARN ? 1 : 0;
        if (level > e->hot[i]) {
            e->hot[i] = level;
            event("motor %s %s: %.0f C", mj_id2name(m, mjOBJ_ACTUATOR, i) ? mj_id2name(m, mjOBJ_ACTUATOR, i) : "?",
                  level == 2 ? "nearly cut out" : "hot, torque limited", e->temp[i]);
        } else if (e->hot[i] && e->temp[i] < T_WARN - 5.0) {
            e->hot[i] = 0;
        }
    }
}

/* Roughly normal, from xorshift32 and twelve uniform numbers. */
static double normal(void)
{
    double s = 0.0;
    for (int i = 0; i < 12; i++) {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        s += (double)rng / 4294967296.0;
    }
    return s - 6.0;
}

/* Adds the wind's force to xfrc_applied of the payload body (or body 1). */
void env_apply_wind(mjData *d, double dt)
{
    mjrt_env_t *e = &g.env;
    int b = e->wind_body;
    if (e->wind <= 0.0) {
        e->wind_now = 0.0;
        return;
    }
    e->gust_x += -e->gust_x * dt / GUST_TAU + GUST_SIGMA * sqrt(2 * dt / GUST_TAU) * normal();
    e->wind_now = fmax(0.0, e->wind * (1.0 + e->gust * e->gust_x));
    double a = e->wind_deg * mjPI / 180.0, c = cos(a), s = sin(a);
    double z = fmax(d->xpos[3 * b + 2], WIND_Z0);
    double profile = fmin(log(z / WIND_Z0) / log(WIND_REF / WIND_Z0), 1.0);
    /* drag follows the air speed past the body, so a moving body feels less of it */
    double v = e->wind_now * profile - (d->cvel[6 * b + 3] * c + d->cvel[6 * b + 4] * s);
    /* the area facing the wind: the body's box and the load on it */
    const double *r = d->xmat + 9 * b;
    double fx = fabs(r[0] * c + r[3] * s), fy = fabs(r[1] * c + r[4] * s), fz = fabs(r[2] * c + r[5] * s);
    double area = 4.0 * (fx * half[1] * half[2] + fy * half[0] * half[2] + fz * half[0] * half[1]) +
                  2.0 * load_height() * (fx * PLATE_HY + fy * PLATE_HX);
    double mag = 0.5 * RHO_CD * area * v * fabs(v);
    d->xfrc_applied[6 * b] += mag * c;
    d->xfrc_applied[6 * b + 1] += mag * s;
}

static const char *with_load(void)
{
    static char text[40];                          /* under g.lock */
    text[0] = '\0';
    if (g.env.load > 0.0) {
        snprintf(text, sizeof text, " with %.1f kg on top", g.env.load);
    }
    return text;
}

/* After the step: is the robot still up, and the next step of a load ramp. */
void env_after_step(const mjData *d, double dt)
{
    mjrt_env_t *e = &g.env;
    int b = e->body;
    if (b < 0) {
        return;
    }
    env_time += dt;
    if (d->xmat[9 * b + 8] > 0.9 && d->xpos[3 * b + 2] - ground_under(d, b) > g.cfg.payload_min_z) {
        up_for += dt;
        down_for = 0.0;
        if (!e->up && up_for >= UP_SECONDS) {
            e->up = 1;
            if (e->down) {
                e->down = 0;
                event("UP: standing again%s", with_load());
            }
        }
    } else {
        up_for = 0.0;
        down_for += dt;
        if (g.safe_active || drive_low()) {        /* mjrt lets it sink, or it was told to: not a collapse */
            e->up = 0;
            e->ramp = 0.0;
        }
        if (e->up && down_for >= DOWN_SECONDS) {
            e->up = 0;
            e->down = 1;
            event("DOWN: the robot went down%s", with_load());
            if (e->ramp > 0.0) {
                double held = e->load;
                for (int i = 0; i < nhistory; i++) {
                    if (history[i].at >= env_time - HELD_SECONDS) {
                        held = history[i].kg;
                        break;
                    }
                }
                e->ramp = 0.0;
                event("breaking point: held %.1f kg, down at %.1f kg", held, e->load);
            }
        }
    }
    if (e->ramp > 0.0 && e->up) {
        ramp_wait += dt;
        if (ramp_wait >= RAMP_DT - 1e-9) {
            ramp_wait = 0.0;
            if (nhistory == HISTORY) {
                memmove(history, history + 1, sizeof history[0] * (HISTORY - 1));
                nhistory--;
            }
            history[nhistory].at = env_time;
            history[nhistory++].kg = e->load;
            set_load(fmin(e->load + e->ramp * RAMP_DT, LOAD_MAX));
            if (e->load >= LOAD_MAX) {
                e->ramp = 0.0;
                event("ramp done: still standing with %.1f kg on top", e->load);
            }
        }
    }
}

/* After a simulation reset: the conditions stay, the robot starts afresh and cool, with
 * the terrain in front of it again. */
void env_on_reset(void)
{
    mjrt_env_t *e = &g.env;
    e->up = e->down = 0;
    e->ramp = 0.0;
    set_terrain(e->terrain);
    up_for = down_for = 0.0;
    for (int i = 0; i < g.nu; i++) {
        e->temp[i] = e->ambient;
        e->hot[i] = 0;
    }
}

const char *env_terrain_name(int body)
{
    return body ? mj_id2name(g.m, mjOBJ_BODY, body) + strlen(TERRAIN) : "flat";
}

const char *env_floor_name(int kind)
{
    return floor_names[kind];
}
