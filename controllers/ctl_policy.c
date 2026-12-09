/*
 * ctl_policy: neural swing-up policy for models/cartpole.xml.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * A small tanh network trained on a laptop with MuJoCo (host/train_policy.py)
 * and compiled into this process. It needs no files, no network and no
 * physics engine at run time: it receives the state from mjrt every tick,
 * evaluates the network every POLICY_DECIMATION ticks (50 Hz), and holds the
 * output in between, exactly as during training. Mirrors host/mjrt_ref/cartpole.py.
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ctl_common.h"
#include "policy_weights.h"

static double policy(const double obs[POLICY_OBS])
{
    double z = policy_b2;
    for (int i = 0; i < POLICY_HIDDEN; i++) {
        double a = policy_b1[i];
        for (int k = 0; k < POLICY_OBS; k++) {
            a += policy_w1[i][k] * obs[k];
        }
        z += policy_w2[i] * tanh(a);
    }
    return tanh(z);
}

static void observe(const double *qpos, const double *qvel, double obs[POLICY_OBS])
{
    const double raw[POLICY_OBS] = {qpos[0], cos(qpos[1]), sin(qpos[1]), qvel[0], qvel[1]};
    for (int k = 0; k < POLICY_OBS; k++) {
        obs[k] = raw[k] * policy_obs_scale[k];
    }
}

int main(int argc, char **argv)
{
    const char *scene = "cartpole";
    int prio = 30, cpu = -1, wait_ms = 0, opt;

    while ((opt = getopt(argc, argv, "n:p:c:w:")) != -1) {
        switch (opt) {
        case 'n': scene = optarg; break;
        case 'p': prio = atoi(optarg); break;
        case 'c': cpu = atoi(optarg); break;
        case 'w': wait_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: ctl_policy [-n scene] [-p prio] [-c cpu] [-w settle_ms]\n");
            return EXIT_FAILURE;
        }
    }

    /* Self-test: the compiled network must reproduce the training code's outputs. */
    double max_err = 0.0;
    for (int t = 0; t < POLICY_NTESTS; t++) {
        double e = fabs(policy(policy_test_obs[t]) - policy_test_act[t]);
        if (e > max_err) {
            max_err = e;
        }
    }
    int self_test_ok = max_err < 1e-9;
    fprintf(stderr, "ctl_policy: self-test %s (max error %.2e)\n", self_test_ok ? "passed" : "FAILED", max_err);
    if (!self_test_ok) {
        return EXIT_FAILURE;
    }

    ctl_rt_setup("ctl_policy", prio, cpu);
    ctl_settle("ctl_policy", wait_ms);

    mjrt_client_t c;
    if (ctl_open(&c, scene) != 0) {
        return EXIT_FAILURE;
    }
    if (c.rep.nq != 2 || c.rep.nv != 2 || c.rep.nu != 1) {
        fprintf(stderr, "ctl_policy: mjrt serves a different model\n");
        return EXIT_FAILURE;
    }
    ctl_note(&c, "ctl_policy up: %d-unit neural network, self-test passed (max error %.1e)", POLICY_HIDDEN, max_err);

    double u = 0.0, obs[POLICY_OBS];
    uint64_t since = POLICY_DECIMATION;      /* evaluate on the first tick */
    for (;;) {
        ctl_handle_faults(&c, "ctl_policy");
        ctl_compute_begin(&c);
        if (++since >= POLICY_DECIMATION) {
            since = 0;
            observe(c.rep.qpos, c.rep.qvel, obs);
            u = policy(obs);
        }
        ctl_compute_end(&c);
        if (ctl_step(&c, &u, 1) != 0) {
            fprintf(stderr, "ctl_policy: step failed: %s\n", strerror(errno));
            return EXIT_FAILURE;
        }
    }
}
