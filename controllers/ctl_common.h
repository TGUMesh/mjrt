/*
 * Shared plumbing for mjrt controllers: connect to /dev/mujoco/<scene>/ctl,
 * exchange one message per physics tick, real-time setup, fault hooks.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#ifndef CTL_COMMON_H
#define CTL_COMMON_H

#include <stdint.h>
#include "../mjrt/mjrt_proto.h"

typedef struct {
    int             fd;
    mjrt_step_req_t req;
    mjrt_step_rep_t rep;
    char            note[MJRT_NOTE_LEN];
    int             has_note;
    int             drives;          /* set after ctl_open(): it follows rep.drive and rep.action */
    int             nan_ticks;       /* > 0 while the NaN fault is active */
    uint64_t        cps;             /* ClockCycles() per second */
    /* our own compute-time statistics, reported to mjrt every few seconds */
    uint64_t        c_start;
    double          us_sum, us_max;
    uint64_t        n;
} mjrt_client_t;

/* SCHED_FIFO priority, optional CPU pinning, locked memory. */
void ctl_rt_setup(const char *who, int prio, int cpu);

/* Wait before taking control (-w): after a restart, mjrt keeps the robot in its
 * safe state while it settles; the controller then takes over from rest. */
void ctl_settle(const char *who, int ms);

/* Open the controller endpoint and wait for the first tick. Waits up to 10 s for
 * the scene to appear (mjrt may be restarting, as the playground does on reload). */
int  ctl_open(mjrt_client_t *c, const char *scene);

/* Send this tick's command and block until the physics thread replies with the next state. */
int  ctl_step(mjrt_client_t *c, const double *ctrl, int nu);

/* Send no command this tick and ask mjrt for the scene's safe action instead
 * (MJRT_REQ_HOLD); blocks until the next tick like ctl_step(). */
int  ctl_hold(mjrt_client_t *c);

/* Queue a line for mjrt's event log (sent with the next step). */
void ctl_note(mjrt_client_t *c, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* Act on fault-injection requests in the latest reply. Returns 1 while the
 * controller should send NaN instead of its command. */
int  ctl_handle_faults(mjrt_client_t *c, const char *who);

/* Bracket the controller's own computation to report its timing. */
void ctl_compute_begin(mjrt_client_t *c);
void ctl_compute_end(mjrt_client_t *c);

#endif
