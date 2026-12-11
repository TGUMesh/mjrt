/*
 * mjrt internal interfaces.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#ifndef MJRT_H
#define MJRT_H

#include <pthread.h>
#include <stdint.h>
#include <stddef.h>
#include <sys/types.h>
#include <sys/neutrino.h>
#include <mujoco/mujoco.h>

#include "mjrt_proto.h"
#include "mjrt_trace.h"

#define MJRT_HIST_BINS   9          /* tick period-jitter histogram, see physics.c */
#define MJRT_EVENTS      64
#define MJRT_EVENT_LEN   160

enum safe_kind { SAFE_DAMP, SAFE_ZERO, SAFE_HOLD };

typedef struct {
    const char *model_path;
    const char *scene;          /* /dev/mujoco/<scene> */
    const char *init_key;       /* keyframe applied at start and on reset (may be NULL) */
    double      rate_hz;        /* physics rate; default 1 / timestep */
    int         prio;           /* SCHED_FIFO priority of the physics thread */
    int         cpu;            /* pin physics thread to this CPU (-1: no pinning) */
    int         max_missed;     /* ticks a controller may miss before the safe action engages */
    int         watchdog_ms;    /* kill a controller that stays silent this long (0: off) */
    enum safe_kind safe;
    double      safe_gain;      /* SAFE_DAMP: generalized force = -gain * joint velocity */
    int         verbose;
    const char *next_path;      /* -R: where the playground's next model waits for "reload" */
} mjrt_config_t;

typedef struct {
    uint64_t ticks, overruns, missed, rejected, safe_engaged, ctl_connects, watchdog_kills;
    double   step_us_min, step_us_max, step_us_sum;
    double   jitter_us_max;
    uint64_t hist[MJRT_HIST_BINS];
} mjrt_stats_t;

/* Everything below is shared between the physics thread and the resource
 * manager threads and is protected by g.lock (a priority-inheriting mutex). */
typedef struct {
    pthread_mutex_t lock;
    mjrt_config_t   cfg;
    mjModel        *m;
    mjData         *d;
    int             nq, nv, nu, nbody, nsensordata;
    int             init_key;     /* keyframe id or -1 */

    /* controller connection */
    int      ctl_open;            /* a process has ctl open */
    pid_t    ctl_pid;
    rcvid_t  ctl_rcvid;           /* waiting MsgSend (deferred reply), 0 if none */
    int      ctl_fresh;           /* a new command arrived since the last tick */
    int      ctl_bad;             /* the newest command was rejected (NaN/Inf) */
    int      ctl_hold;            /* the controller asked for the safe action (MJRT_REQ_HOLD) */
    int      ctl_missed;          /* consecutive ticks without a fresh command */
    int      ctl_heard;           /* any step message arrived since the last tick */
    int      ctl_silent;          /* consecutive ticks without any message (watchdog) */
    double   ctl_cmd[MJRT_MAX_U];
    uint32_t ctl_restarts;        /* connections after the first one */
    uint32_t fault_pending;       /* enum mjrt_fault to deliver with the next reply */

    /* simulation control */
    int      paused;
    int      force_safe;          /* "safe on" from the command file */
    int      safe_active;
    uint32_t epoch;
    int      reset_pending;
    int      reset_key;
    uint64_t exit_tick;           /* "reload" accepted: exit at this tick so SLM restarts us (0: no) */

    /* pushes from /dev/mujoco/<scene>/push/<body> */
    struct { int body; double f[3]; int ticks_left; } push[8];

    /* published state, copied by the physics thread after every step */
    uint64_t tick;
    double   time;
    double  *s_qpos, *s_qvel, *s_ctrl, *s_sensor, *s_xpos, *s_xquat;

    mjrt_stats_t stats;
} mjrt_state_t;

extern mjrt_state_t g;

/* main.c: the playground's "reload" command (-R); returns an errno value */
#define MJRT_EXIT_RELOAD 75
int  mjrt_reload(void);

/* physics.c */
int  physics_start(void);
void physics_apply_safe_action(void);

/* resmgr.c */
int  resmgr_start(void);

/* export.c: text and JSON views of the model and the published state */
char *export_model_json(const mjModel *m, size_t *len);
char *export_state_json(size_t *len);
char *export_vector_text(int which, size_t *len);   /* 0 qpos, 1 qvel, 2 ctrl, 3 sensordata */
char *export_info_text(size_t *len);
char *export_stats_text(size_t *len);
char *export_bodies_text(size_t *len);
extern char  *g_model_json;
extern size_t g_model_json_len;

/* events.c: in-memory ring + slog2 */
void  events_init(const char *scene);
void  event(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
char *events_text(size_t *len);
int   events_json(char *buf, size_t cap, int max);   /* last <max> events as a JSON array */

/* growable string used by export.c */
typedef struct { char *p; size_t len, cap; } sbuf_t;
void sb_printf(sbuf_t *s, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void sb_vec(sbuf_t *s, const double *v, int n, const char *fmt);

#endif /* MJRT_H */
