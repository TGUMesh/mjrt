/*
 * mjrt: MuJoCo physics as a real-time QNX service.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 *   mjrt -m /data/mjrt/models/quadruped.xml -k stand -s damp:4 -c 1
 *   mjrt -m /data/mjrt/models/cartpole.xml  -k down  -s damp:5 -c 1
 */
#include <errno.h>
#include <libgen.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/mman.h>

#include "mjrt.h"

mjrt_state_t g;

static void usage(void)
{
    fprintf(stderr,
            "usage: mjrt -m model.xml [-n scene] [-k keyframe] [-r rate_hz] [-p prio] [-c cpu]\n"
            "            [-s damp:<gain>|zero|hold] [-M max_missed_ticks] [-W watchdog_ms] [-v]\n"
            "Serves the simulation at " MJRT_ROOT "/<scene> (default scene: model file name).\n");
    exit(EXIT_FAILURE);
}

static int parse_safe(const char *spec)
{
    if (!strncmp(spec, "damp", 4)) {
        g.cfg.safe = SAFE_DAMP;
        g.cfg.safe_gain = spec[4] == ':' ? strtod(spec + 5, NULL) : 4.0;
        return 0;
    }
    if (!strcmp(spec, "zero")) {
        g.cfg.safe = SAFE_ZERO;
        return 0;
    }
    if (!strcmp(spec, "hold")) {
        g.cfg.safe = SAFE_HOLD;
        return 0;
    }
    return -1;
}

static char *scene_from_path(const char *path)
{
    char *copy = strdup(path);
    char *base = strdup(basename(copy));
    free(copy);
    char *dot = strrchr(base, '.');
    if (dot) {
        *dot = '\0';
    }
    return base;
}

int main(int argc, char **argv)
{
    char err[1024] = "";
    int opt;

    g.cfg.prio = 50;
    g.cfg.cpu = -1;
    g.cfg.max_missed = 3;
    g.cfg.watchdog_ms = 250;
    g.cfg.safe = SAFE_DAMP;
    g.cfg.safe_gain = 4.0;

    while ((opt = getopt(argc, argv, "m:n:k:r:p:c:s:M:W:v")) != -1) {
        switch (opt) {
        case 'm': g.cfg.model_path = optarg; break;
        case 'n': g.cfg.scene = optarg; break;
        case 'k': g.cfg.init_key = optarg; break;
        case 'r': g.cfg.rate_hz = strtod(optarg, NULL); break;
        case 'p': g.cfg.prio = atoi(optarg); break;
        case 'c': g.cfg.cpu = atoi(optarg); break;
        case 's': if (parse_safe(optarg) != 0) usage(); break;
        case 'M': g.cfg.max_missed = atoi(optarg); break;
        case 'W': g.cfg.watchdog_ms = atoi(optarg); break;
        case 'v': g.cfg.verbose = 1; break;
        default:  usage();
        }
    }
    if (!g.cfg.model_path) {
        usage();
    }
    if (!g.cfg.scene) {
        g.cfg.scene = scene_from_path(g.cfg.model_path);
    }

    /* MuJoCo warnings go to stderr (SLM's log for this component), not to a
     * MUJOCO_LOG.TXT in whatever directory SLM started us in. */
    mjLogConfig log_cfg = mju_getLogConfig();
    log_cfg.logto_file = 0;
    mju_setLogConfig(log_cfg);

    /* Load and compile the model with MuJoCo, exactly as on any other OS. */
    g.m = mj_loadXML(g.cfg.model_path, NULL, err, sizeof err);
    if (!g.m) {
        fprintf(stderr, "mjrt: cannot load %s: %s\n", g.cfg.model_path, err);
        return EXIT_FAILURE;
    }
    g.d = mj_makeData(g.m);
    g.nq = (int)g.m->nq;
    g.nv = (int)g.m->nv;
    g.nu = (int)g.m->nu;
    g.nbody = (int)g.m->nbody;
    g.nsensordata = (int)g.m->nsensordata;
    if (g.nq > MJRT_MAX_Q || g.nv > MJRT_MAX_V || g.nu > MJRT_MAX_U || g.nsensordata > MJRT_MAX_S) {
        fprintf(stderr, "mjrt: model too large for the controller protocol (nq %d nv %d nu %d nsensordata %d)\n",
                g.nq, g.nv, g.nu, g.nsensordata);
        return EXIT_FAILURE;
    }
    if (g.cfg.rate_hz <= 0.0) {
        g.cfg.rate_hz = 1.0 / g.m->opt.timestep;
    }
    if (!(g.cfg.rate_hz >= 1.0 && g.cfg.rate_hz <= 10000.0)) {
        fprintf(stderr, "mjrt: rate %g Hz is outside 1..10000 Hz\n", g.cfg.rate_hz);
        return EXIT_FAILURE;
    }
    g.init_key = g.cfg.init_key ? mj_name2id(g.m, mjOBJ_KEY, g.cfg.init_key) : -1;
    if (g.cfg.init_key && g.init_key < 0) {
        fprintf(stderr, "mjrt: no keyframe named '%s'\n", g.cfg.init_key);
        return EXIT_FAILURE;
    }
    if (g.init_key >= 0) {
        mj_resetDataKeyframe(g.m, g.d, g.init_key);
    }
    mj_forward(g.m, g.d);
    g.reset_key = -1;

    g.s_qpos = calloc((size_t)g.nq, sizeof(double));
    g.s_qvel = calloc((size_t)g.nv, sizeof(double));
    g.s_ctrl = calloc((size_t)(g.nu ? g.nu : 1), sizeof(double));
    g.s_sensor = calloc((size_t)(g.nsensordata ? g.nsensordata : 1), sizeof(double));
    g.s_xpos = calloc(3 * (size_t)g.nbody, sizeof(double));
    g.s_xquat = calloc(4 * (size_t)g.nbody, sizeof(double));
    g_model_json = export_model_json(g.m, &g_model_json_len);
    if (!g.s_qpos || !g.s_qvel || !g.s_ctrl || !g.s_sensor || !g.s_xpos || !g.s_xquat || !g_model_json) {
        fprintf(stderr, "mjrt: out of memory\n");
        return EXIT_FAILURE;
    }
    memcpy(g.s_xpos, g.d->xpos, sizeof(double) * 3 * (size_t)g.nbody);
    memcpy(g.s_xquat, g.d->xquat, sizeof(double) * 4 * (size_t)g.nbody);
    memcpy(g.s_qpos, g.d->qpos, sizeof(double) * (size_t)g.nq);

    /* Priority-inheriting mutex shared by the physics and resource-manager threads. */
    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&g.lock, &ma);
    pthread_mutexattr_destroy(&ma);

    events_init(g.cfg.scene);
    event("mjrt started: MuJoCo %s, model %s (nq %d, nv %d, nu %d)",
          mj_versionString(), g.m->names, g.nq, g.nv, g.nu);

    /* No page faults on the real-time path. */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        event("warning: mlockall failed: %s", strerror(errno));
    }

    if (resmgr_start() != 0) {
        return EXIT_FAILURE;
    }
    if (physics_start() != 0) {
        return EXIT_FAILURE;
    }
    for (;;) {
        pause();
    }
}
