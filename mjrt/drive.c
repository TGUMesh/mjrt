/*
 * Driving a robot: what the operator asks it to do, passed on to its controller.
 *
 *   walk <m/s> [sideways m/s] [turn rad/s] [seconds]   forward, left and counterclockwise are
 *                                                      positive; for ever without the seconds
 *   stop | jump | sit | lie | stand | wave
 *
 * mjrt moves nothing itself. The commands reach the controller with the next state
 * (mjrt_proto.h), and the controller decides how, and whether, it can do them. They are
 * refused (ENOTSUP) unless the connected controller has said that it can be driven.
 *
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "mjrt.h"

#define GETTING_UP 3.0          /* s: after a pose or a jump, being low is not a collapse yet */

static const double limit[3] = {MJRT_DRIVE_VX, MJRT_DRIVE_VY, MJRT_DRIVE_TURN};

static const struct { const char *name; int action; } verbs[] = {
    {"jump", MJRT_ACT_JUMP}, {"sit", MJRT_ACT_SIT}, {"lie", MJRT_ACT_LIE},
    {"stand", MJRT_ACT_STAND}, {"wave", MJRT_ACT_WAVE},
};

/* Read a number from lo to hi. strtod("1.2") is not exactly the compiler's 1.2 on every system
 * (on QNX it is one bit more), so the limits themselves need some slack. */
static int parse(const char *s, double lo, double hi, double *out)
{
    char *end;
    double v = strtod(s, &end);
    if (end == s || *end != '\0' || !isfinite(v) || v < lo - 1e-9 || v > hi + 1e-9) {
        return -1;
    }
    *out = fmin(fmax(v, lo), hi);
    return 0;
}

/* EOK, DRIVE_QUIET (done, but not worth a line in the event log), an errno value, or
 * DRIVE_UNKNOWN if the verb is not one of ours. With g.lock held. */
int drive_command(const char *verb, char *const *arg, int narg)
{
    mjrt_drive_t *r = &g.drive;
    int walk = !strcasecmp(verb, "walk"), stop = !strcasecmp(verb, "stop"), action = MJRT_ACT_NONE;

    for (size_t i = 0; i < sizeof verbs / sizeof verbs[0]; i++) {
        if (!strcasecmp(verb, verbs[i].name)) {
            action = verbs[i].action;
        }
    }
    if (!walk && !stop && action == MJRT_ACT_NONE) {
        return DRIVE_UNKNOWN;
    }
    if (!g.ctl_open) {
        return ESRCH;
    }
    if (!g.ctl_drives) {
        return ENOTSUP;
    }
    if (walk) {
        double v[3] = {0.0, 0.0, 0.0}, seconds = 0.0;
        if (narg < 1 || narg > 4) {
            return EINVAL;
        }
        for (int k = 0; k < 3 && k < narg; k++) {
            if (parse(arg[k], -limit[k], limit[k], &v[k]) != 0) {
                return EINVAL;
            }
        }
        if (narg == 4 && parse(arg[3], 0.05, 3600.0, &seconds) != 0) {
            return EINVAL;
        }
        int same = !memcmp(v, r->v, sizeof v);      /* the viewer repeats it while a key is down */
        memcpy(r->v, v, sizeof v);
        r->left = narg == 4 ? seconds : HUGE_VAL;
        if (r->low == HUGE_VAL) {
            r->low = GETTING_UP;
        }
        return same ? DRIVE_QUIET : EOK;
    }
    if (narg != 0) {
        return EINVAL;
    }
    if (action != MJRT_ACT_JUMP) {                  /* a jump keeps the speed: it leaps */
        memset(r->v, 0, sizeof r->v);
        r->left = 0.0;
    }
    if (stop) {
        return EOK;
    }
    r->action = (uint32_t)action;
    int pose = action == MJRT_ACT_SIT || action == MJRT_ACT_LIE || action == MJRT_ACT_WAVE;
    r->low = pose ? HUGE_VAL : GETTING_UP;
    return EOK;
}

/* Every tick: a walk command with a time limit runs out, so a viewer that goes away
 * in the middle of a walk does not leave the robot walking. */
void drive_tick(double dt)
{
    mjrt_drive_t *r = &g.drive;
    if (r->left > 0.0 && (r->left -= dt) <= 0.0) {
        memset(r->v, 0, sizeof r->v);
        r->left = 0.0;
    }
    if (r->low > 0.0) {
        r->low -= dt;                               /* stays HUGE_VAL while in a pose */
    }
}

/* The robot was told to be low (or is getting up from it): not a collapse. */
int drive_low(void)
{
    return g.drive.low > 0.0;
}

/* A reset, or the controller went away: nothing is asked of the next one. */
void drive_clear(void)
{
    memset(&g.drive, 0, sizeof g.drive);
}
