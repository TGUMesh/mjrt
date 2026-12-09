/*
 * ctl_quadruped: model-based stance controller for models/quadruped.xml.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * This process links MuJoCo itself: it keeps its own internal copy of the
 * robot model and, every tick, evaluates the robot's dynamics at the measured
 * state to compute feedforward torques:
 *
 *     tau_ff = qfrc_bias (gravity + Coriolis)  -  sum_stance_feet  J_foot^T * f_foot
 *
 * where f_foot is each stance foot's share of the robot's weight. A PD term
 * tracks a posture ramped from wherever the robot is to the standing pose, so
 * the robot stands up smoothly after start-up, resets and safe stops.
 * Mirrors host/mjrt_ref/quadruped.py.
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <mujoco/mujoco.h>

#include "ctl_common.h"

#define NJ 12
static const double STAND[NJ] = {0, 0.8, -1.6, 0, 0.8, -1.6, 0, 0.8, -1.6, 0, 0.8, -1.6};
static const double KP[3] = {60.0, 70.0, 80.0};
static const double KD[3] = {2.0, 2.0, 2.5};
static const char *FEET[4] = {"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
#define STANDUP_SECONDS 1.5
#define STANCE_HEIGHT   0.04

static double smoothstep(double s)
{
    s = s < 0 ? 0 : (s > 1 ? 1 : s);
    return s * s * (3.0 - 2.0 * s);
}

int main(int argc, char **argv)
{
    const char *scene = "quadruped";
    const char *model_path = "/data/mjrt/models/quadruped.xml";
    int prio = 30, cpu = -1, wait_ms = 0, opt;
    char err[1024] = "";

    while ((opt = getopt(argc, argv, "n:m:p:c:w:")) != -1) {
        switch (opt) {
        case 'n': scene = optarg; break;
        case 'm': model_path = optarg; break;
        case 'p': prio = atoi(optarg); break;
        case 'c': cpu = atoi(optarg); break;
        case 'w': wait_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: ctl_quadruped [-n scene] [-m model.xml] [-p prio] [-c cpu] [-w settle_ms]\n");
            return EXIT_FAILURE;
        }
    }

    /* MuJoCo warnings go to stderr (SLM's log for this component) only. By default
     * MuJoCo also appends them to MUJOCO_LOG.TXT, a new file open that the
     * security policy refuses once the controller has locked itself down. */
    mjLogConfig log_cfg = mju_getLogConfig();
    log_cfg.logto_file = 0;
    mju_setLogConfig(log_cfg);

    /* The controller's own internal model of the robot. */
    mjModel *m = mj_loadXML(model_path, NULL, err, sizeof err);
    if (!m) {
        fprintf(stderr, "ctl_quadruped: cannot load %s: %s\n", model_path, err);
        return EXIT_FAILURE;
    }
    mjData *d = mj_makeData(m);
    int nq = (int)m->nq, nv = (int)m->nv, nu = (int)m->nu;
    if (nu != NJ || nv != NJ + 6) {
        fprintf(stderr, "ctl_quadruped: unexpected model dimensions\n");
        return EXIT_FAILURE;
    }
    int foot[4];
    for (int k = 0; k < 4; k++) {
        foot[k] = mj_name2id(m, mjOBJ_SITE, FEET[k]);
        if (foot[k] < 0) {
            fprintf(stderr, "ctl_quadruped: site %s missing\n", FEET[k]);
            return EXIT_FAILURE;
        }
    }
    double mass = 0.0;
    for (int b = 0; b < (int)m->nbody; b++) {
        mass += m->body_mass[b];
    }
    double weight = mass * -m->opt.gravity[2];
    double *jacp = calloc(3 * (size_t)nv, sizeof(double));

    ctl_rt_setup("ctl_quadruped", prio, cpu);
    ctl_settle("ctl_quadruped", wait_ms);

    mjrt_client_t c;
    if (ctl_open(&c, scene) != 0) {
        return EXIT_FAILURE;
    }
    if (c.rep.nq != (uint32_t)nq || c.rep.nv != (uint32_t)nv || c.rep.nu != (uint32_t)nu) {
        fprintf(stderr, "ctl_quadruped: mjrt serves a different model\n");
        return EXIT_FAILURE;
    }
    ctl_note(&c, "ctl_quadruped up: model-based stance control (MuJoCo %s inside the controller)", mj_versionString());

    double q0[NJ], tau[NJ], t0 = c.rep.time;
    uint32_t epoch = c.rep.epoch;
    memcpy(q0, c.rep.qpos + 7, sizeof q0);

    for (;;) {
        ctl_handle_faults(&c, "ctl_quadruped");
        ctl_compute_begin(&c);

        const double *qpos = c.rep.qpos, *qvel = c.rep.qvel;
        const double *q = qpos + 7, *dq = qvel + 6;

        /* Re-anchor the stand-up ramp after a reset, and for as long as mjrt
         * is overriding us with its safe action: we resume from where it left the robot. */
        if (c.rep.epoch != epoch || (c.rep.status & MJRT_ST_SAFE)) {
            epoch = c.rep.epoch;
            t0 = c.rep.time;
            memcpy(q0, q, sizeof q0);
        }
        double s = smoothstep((c.rep.time - t0) / STANDUP_SECONDS);

        /* Internal model: the robot's equations evaluated at the measured state. */
        mju_copy(d->qpos, qpos, nq);
        mju_copy(d->qvel, qvel, nv);
        mj_fwdPosition(m, d);
        mj_fwdVelocity(m, d);

        double ff[NJ];
        for (int j = 0; j < NJ; j++) {
            ff[j] = d->qfrc_bias[6 + j];
        }
        int stance[4], n = 0;
        for (int k = 0; k < 4; k++) {
            stance[k] = d->site_xpos[3 * foot[k] + 2] < STANCE_HEIGHT;
            n += stance[k];
        }
        if (n) {
            double fz = weight / n;
            for (int k = 0; k < 4; k++) {
                if (!stance[k]) {
                    continue;
                }
                mj_jacSite(m, d, jacp, NULL, foot[k]);
                for (int j = 0; j < NJ; j++) {
                    ff[j] -= jacp[2 * nv + 6 + j] * fz;     /* (J^T f)_j with f = (0, 0, fz) */
                }
            }
        }

        for (int j = 0; j < NJ; j++) {
            double q_des = (1.0 - s) * q0[j] + s * STAND[j];
            double u = KP[j % 3] * (q_des - q[j]) - KD[j % 3] * dq[j] + s * ff[j];
            double lo = m->actuator_ctrlrange[2 * j], hi = m->actuator_ctrlrange[2 * j + 1];
            tau[j] = u < lo ? lo : (u > hi ? hi : u);
        }

        ctl_compute_end(&c);
        if (ctl_step(&c, tau, NJ) != 0) {
            fprintf(stderr, "ctl_quadruped: step failed: %s\n", strerror(errno));
            return EXIT_FAILURE;
        }
    }
}
