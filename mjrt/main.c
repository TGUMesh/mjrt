/*
 * mjrt: MuJoCo physics as a real-time QNX service.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 *   mjrt -m /data/mjrt/models/quadruped.xml -k stand -s damp:4 -c 1 -B torso:0.27
 *   mjrt -m /data/mjrt/models/cartpole.xml  -k down  -s damp:5 -c 1
 *   mjrt -m /data/mjrt/play/model.xml -n playground -R /data/mjrt/play/model.next.xml
 *
 * -R makes the scene a playground: "echo reload > /dev/mujoco/<scene>/cmd" checks
 * the model waiting at the -R path and, if MuJoCo compiles it and it fits, makes
 * it the model and restarts mjrt (through SLM) to run it. A playground starts, and
 * resets, to the model's first keyframe if it has one.
 *
 * -B names the body that carries the weight of the stress test ("load 10", see env.c),
 * and the height below which that body means the robot is down.
 */
#include <errno.h>
#include <fcntl.h>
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
            "            [-s damp:<gain>|zero|hold] [-M max_missed_ticks] [-W watchdog_ms]\n"
            "            [-R next_model.xml] [-B payload_body[:min_height_m]] [-v]\n"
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

/* Whether a compiled model fits mjrt: the fixed-size controller messages, and for a
 * playground (-R) a timestep of 1 to 20 ms, so a typo can make the physics thread run
 * neither at 100 kHz nor at 0.2 Hz. Returns 0, or -1 with the reason in why. */
static int model_fits(const mjModel *m, char *why, size_t n)
{
    if (m->nq > MJRT_MAX_Q || m->nv > MJRT_MAX_V || m->nu > MJRT_MAX_U || m->nsensordata > MJRT_MAX_S) {
        snprintf(why, n, "too large for the controller protocol: nq %d nv %d nu %d nsensordata %d "
                 "(limits %d %d %d %d)", (int)m->nq, (int)m->nv, (int)m->nu, (int)m->nsensordata,
                 MJRT_MAX_Q, MJRT_MAX_V, MJRT_MAX_U, MJRT_MAX_S);
        return -1;
    }
    /* written so that NaN fails too */
    if (g.cfg.next_path && !(m->opt.timestep >= 0.001 - 1e-12 && m->opt.timestep <= 0.02 + 1e-12)) {
        snprintf(why, n, "timestep %g s is outside the playground's 1 .. 20 ms (1000 .. 50 Hz)",
                 m->opt.timestep);
        return -1;
    }
    return 0;
}

/* A playground model must not name other files: mjrt runs as root, and the model
 * text comes from the viewer. Rejects <include> and any attribute whose name starts
 * with "file" (file=, and a cube texture's fileright= ... fileback=). */
static int names_files(const char *text)
{
    for (const char *p = text; (p = strstr(p, "file")) != NULL; p += 4) {
        const char *q = p + 4;
        while (*q >= 'a' && *q <= 'z') q++;
        while (*q == ' ' || *q == '\t' || *q == '\r' || *q == '\n') q++;
        if (*q == '=') return 1;
    }
    return strstr(text, "<include") != NULL;
}

static void one_line(char *s)
{
    for (char *p = s; *p; p++) {
        if (*p == '\n' || *p == '\r' || *p == '\t') *p = ' ';
    }
    size_t n = strlen(s);
    while (n && s[n - 1] == ' ') s[--n] = '\0';
}

int mjrt_reload(void)
{
    enum { TEXT_MAX = 64 * 1024 };
    char err[1024] = "";
    if (!g.cfg.next_path) {
        event("reload: this scene is not a playground (no -R)");
        return EPERM;
    }
    char *text = malloc(TEXT_MAX + 1);
    int fd = open(g.cfg.next_path, O_RDONLY);
    ssize_t n = fd == -1 || !text ? -1 : read(fd, text, TEXT_MAX + 1);
    int e = !text ? ENOMEM : errno;
    if (fd != -1) close(fd);
    if (n < 0 || n > TEXT_MAX) {
        free(text);
        if (n > TEXT_MAX) {
            event("model error: larger than 64 KB");
            return EFBIG;
        }
        event("model error: cannot read %s: %s", g.cfg.next_path, strerror(e));
        return e;
    }
    text[n] = '\0';
    int refs = names_files(text);
    free(text);
    if (refs) {
        event("model error: playground models must be self-contained (no file= attributes, no <include>)");
        return EINVAL;
    }
    mjModel *m = mj_loadXML(g.cfg.next_path, NULL, err, sizeof err);
    if (!m) {
        one_line(err);
        event("model error: %s", err);
        return EINVAL;
    }
    int fits = model_fits(m, err, sizeof err);
    int nq = (int)m->nq, nv = (int)m->nv, nu = (int)m->nu;
    char name[64];
    snprintf(name, sizeof name, "%s", m->names);
    mj_deleteModel(m);
    if (fits != 0) {
        event("model error: %s", err);
        return EINVAL;
    }
    if (rename(g.cfg.next_path, g.cfg.model_path) == -1) {
        e = errno;
        event("model error: cannot replace %s: %s", g.cfg.model_path, strerror(e));
        return e;
    }
    event("model ok: %s (nq %d, nv %d, nu %d); mjrt restarts to run it", name, nq, nv, nu);
    pthread_mutex_lock(&g.lock);
    g.exit_tick = g.tick + (uint64_t)(g.cfg.rate_hz / 10.0) + 1;     /* ~0.1 s: let readers see it */
    pthread_mutex_unlock(&g.lock);
    return EOK;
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

    while ((opt = getopt(argc, argv, "m:n:k:r:p:c:s:M:W:R:B:v")) != -1) {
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
        case 'R': g.cfg.next_path = optarg; break;
        case 'B': {
            char *colon = strchr(optarg, ':');
            if (colon) {
                *colon = '\0';
                g.cfg.payload_min_z = strtod(colon + 1, NULL);
            }
            g.cfg.payload_body = optarg;
            break;
        }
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
    if (model_fits(g.m, err, sizeof err) != 0) {
        fprintf(stderr, "mjrt: %s: %s\n", g.cfg.model_path, err);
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
    if (!g.cfg.init_key && g.cfg.next_path && g.m->nkey > 0) {
        g.init_key = 0;                       /* playground: the model's first keyframe */
    }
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
    if (env_init() != 0) {
        return EXIT_FAILURE;
    }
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
