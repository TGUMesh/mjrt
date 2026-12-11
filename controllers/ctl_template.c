/*
 * ctl_template: a starting point for your own mjrt controller in C.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * Copy this file, change control(), and run it next to your own model:
 *
 *   scripts/run-own.sh --model my_robot.xml --controller my_ctl.c --name mine
 *
 * As written it holds every joint at a target angle with PD control, assuming
 * actuator i drives joint i (true for chains of hinges with one motor each, such
 * as models/play/arm.xml). With that arm, PD alone sags about 0.1 rad under gravity:
 * adding the gravity torque, as models/play/arm.lua does, is a good first change.
 * It needs nothing but ctl_common.c: mjrt sends the state every physics tick in a
 * QNX message and blocks until this process answers with the command, so control()
 * runs at the model's rate (500 Hz for dt = 2 ms).
 *
 * The rules mjrt holds you to, whatever this code does: answer within the tick
 * (after -M missed ticks mjrt applies the scene's safe action), never send NaN
 * (rejected), and keep talking (silent for -W ms and the watchdog kills you).
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ctl_common.h"

#define KP 40.0                           /* N m per rad */
#define KD 4.0                            /* N m per rad/s */

static const double target[] = {0.6, -1.2};  /* rad; joints past the end hold 0 */

/* One tick: the state is in s (tick, time, epoch, qpos[nq], qvel[nv],
 * sensordata[nsensordata]); write nu commands to u. */
static void control(const mjrt_step_rep_t *s, double *u, int nu)
{
    for (int i = 0; i < nu; i++) {
        double want = i < (int)(sizeof target / sizeof target[0]) ? target[i] : 0.0;
        double q = i < (int)s->nq ? s->qpos[i] : 0.0;
        double v = i < (int)s->nv ? s->qvel[i] : 0.0;
        u[i] = KP * (want - q) - KD * v;
    }
}

int main(int argc, char **argv)
{
    const char *scene = "mine";
    int prio = 35, cpu = -1, wait_ms = 500, opt;

    while ((opt = getopt(argc, argv, "n:p:c:w:")) != -1) {
        switch (opt) {
        case 'n': scene = optarg; break;
        case 'p': prio = atoi(optarg); break;
        case 'c': cpu = atoi(optarg); break;
        case 'w': wait_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: ctl_template [-n scene] [-p prio] [-c cpu] [-w settle_ms]\n");
            return EXIT_FAILURE;
        }
    }

    ctl_rt_setup("ctl_template", prio, cpu);   /* SCHED_FIFO, optional CPU, locked memory */
    ctl_settle("ctl_template", wait_ms);       /* let mjrt's safe action bring the robot to rest */

    mjrt_client_t c;
    if (ctl_open(&c, scene) != 0) {            /* /dev/mujoco/<scene>/ctl, then the first tick */
        return EXIT_FAILURE;
    }
    int nu = (int)c.rep.nu;
    ctl_note(&c, "ctl_template up: PD on %d joint%s (kp %g, kd %g)", nu, nu == 1 ? "" : "s", KP, KD);

    double u[MJRT_MAX_U];
    for (;;) {
        ctl_handle_faults(&c, "ctl_template");  /* the viewer's Kill / Hang / NaN / Crash / Escape */
        ctl_compute_begin(&c);
        control(&c.rep, u, nu);
        ctl_compute_end(&c);                    /* reported to mjrt's event log every few seconds */
        if (ctl_step(&c, u, nu) != 0) {         /* send u, block until the next tick's state */
            fprintf(stderr, "ctl_template: step failed: %s\n", strerror(errno));
            return EXIT_FAILURE;
        }
    }
}
