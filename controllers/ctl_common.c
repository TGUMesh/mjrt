/*
 * Shared plumbing for mjrt controllers.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/socket.h>
#include <sys/syspage.h>

#ifdef MJRT_USE_SECPOL
#include <secpol/secpol.h>
#endif

#include "ctl_common.h"
#include "../mjrt/mjrt_trace.h"

void ctl_rt_setup(const char *who, int prio, int cpu)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != EOK) {
        fprintf(stderr, "%s: SCHED_FIFO %d: %s\n", who, prio, strerror(rc));
    }
    if (cpu >= 0 && ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)(1u << cpu)) == -1) {
        fprintf(stderr, "%s: cannot pin to cpu %d: %s\n", who, cpu, strerror(errno));
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        fprintf(stderr, "%s: mlockall: %s\n", who, strerror(errno));
    }
}

void ctl_settle(const char *who, int ms)
{
    if (ms <= 0) {
        return;
    }
    fprintf(stderr, "%s: waiting %d ms for the robot to settle\n", who, ms);
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000L};
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) {
    }
}

/* Called once, when the controller has loaded its libraries and model, set its
 * priority and locked its memory, and holds its connection to mjrt. The call
 * switches the process to the type the security policy derives from ctl_t for
 * "run" (secpolgenerate names it ctl_t__run when it records the policy). That type
 * has no rules: the open connection to mjrt keeps working, but connecting to any
 * service that is not public is refused, the network stack included. Files are not
 * covered: QNX's filesystems serve every process on a public channel, so the file
 * modes and the controller's user ID still decide what it can read. Without a policy
 * in force the call fails and the controller relies on its user ID alone
 * (docs/SECURITY.md). */
static void ctl_lockdown(mjrt_client_t *c)
{
#ifdef MJRT_USE_SECPOL
    if (secpol_transition_type(NULL, NULL, 0) == 0) {
        ctl_note(c, "security policy: now in run type, no network, no private services");
    } else {
        ctl_note(c, "security policy: no type change (%s), isolated by user ID only", strerror(errno));
    }
#else
    ctl_note(c, "built without security policies, isolated by user ID only");
#endif
}

int ctl_open(mjrt_client_t *c, const char *scene)
{
    char path[256];
    memset(c, 0, sizeof *c);
    c->cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
    snprintf(path, sizeof path, MJRT_ROOT "/%s/ctl", scene);
    for (int tries = 0; (c->fd = open(path, O_RDWR)) == -1 && errno == ENOENT && tries < 100; tries++) {
        struct timespec ts = {0, 100000000L};          /* mjrt not (yet) there: 0.1 s */
        nanosleep(&ts, NULL);
    }
    if (c->fd == -1) {
        fprintf(stderr, "cannot open %s: %s\n", path, strerror(errno));
        return -1;
    }
    ctl_lockdown(c);           /* no new connections from here on */

    /* first exchange carries no command: it just synchronises with the physics clock
     * (and delivers the lockdown note to mjrt's event log) */
    c->req.hdr.type = _IO_MSG;
    c->req.hdr.combine_len = sizeof(struct _io_msg);
    c->req.hdr.mgrid = MJRT_MGRID;
    c->req.hdr.subtype = MJRT_MSG_STEP;
    c->req.flags = MJRT_REQ_NO_CTRL;
    if (c->has_note) {
        c->req.flags |= MJRT_REQ_HAS_NOTE;
        memcpy(c->req.note, c->note, sizeof c->req.note);
        c->has_note = 0;
    }
    if (MsgSend(c->fd, &c->req, sizeof c->req, &c->rep, sizeof c->rep) == -1) {
        fprintf(stderr, "first step failed: %s\n", strerror(errno));
        return -1;
    }
    return 0;
}

void ctl_note(mjrt_client_t *c, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(c->note, sizeof c->note, fmt, ap);
    va_end(ap);
    c->has_note = 1;
}

int ctl_step(mjrt_client_t *c, const double *ctrl, int nu)
{
    if (nu > MJRT_MAX_U) {
        nu = MJRT_MAX_U;
    }
    c->req.flags = c->drives ? MJRT_REQ_DRIVES : 0;
    c->req.nu = (uint32_t)nu;
    for (int i = 0; i < nu; i++) {
        c->req.ctrl[i] = c->nan_ticks > 0 ? NAN : ctrl[i];
    }
    if (c->nan_ticks > 0) {
        c->nan_ticks--;
    }
    if (c->has_note) {
        c->req.flags |= MJRT_REQ_HAS_NOTE;
        memcpy(c->req.note, c->note, sizeof c->req.note);
        c->has_note = 0;
    }
    if (MsgSend(c->fd, &c->req, sizeof c->req, &c->rep, sizeof c->rep) == -1) {
        return -1;
    }
    return 0;
}

int ctl_hold(mjrt_client_t *c)
{
    c->req.flags = MJRT_REQ_HOLD;
    c->req.nu = 0;
    if (c->has_note) {
        c->req.flags |= MJRT_REQ_HAS_NOTE;
        memcpy(c->req.note, c->note, sizeof c->req.note);
        c->has_note = 0;
    }
    if (MsgSend(c->fd, &c->req, sizeof c->req, &c->rep, sizeof c->rep) == -1) {
        return -1;
    }
    return 0;
}

static void try_escape(mjrt_client_t *c)
{
    /* A compromised or buggy controller tries to reach things it should not.
     * Under the mjrt security policy every attempt must fail. */
    int e1 = 0, e2 = 0, e3 = 0;
    int fd = open("/data/mjrt/secret.txt", O_RDONLY);
    if (fd == -1) e1 = errno; else close(fd);
    fd = open("/etc/passwd", O_RDONLY);
    if (fd == -1) e2 = errno; else close(fd);
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == -1) {
        e3 = errno;
    } else {
        struct sockaddr_in sa;
        memset(&sa, 0, sizeof sa);
        sa.sin_family = AF_INET;
        sa.sin_port = htons(80);
        sa.sin_addr.s_addr = htonl(0x01010101);          /* 1.1.1.1 */
        /* Non-blocking, so a permitted attempt cannot stall the control loop:
         * EINPROGRESS means the system let the connection start. */
        fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK);
        if (connect(s, (struct sockaddr *)&sa, sizeof sa) == -1 && errno != EINPROGRESS) e3 = errno;
        close(s);
    }
    ctl_note(c, "escape attempt: open(secret)=%s open(/etc/passwd)=%s connect(net)=%s",
             e1 ? strerror(e1) : "ALLOWED", e2 ? strerror(e2) : "ALLOWED", e3 ? strerror(e3) : "ALLOWED");
}

int ctl_handle_faults(mjrt_client_t *c, const char *who)
{
    switch (c->rep.fault) {
    case MJRT_FAULT_HANG:
        fprintf(stderr, "%s: fault injection: hanging\n", who);
        for (volatile unsigned long spin = 0;; spin++) {
        }
        break;
    case MJRT_FAULT_NAN:
        fprintf(stderr, "%s: fault injection: sending NaN for 0.5 s\n", who);
        c->nan_ticks = 250;
        break;
    case MJRT_FAULT_CRASH:
        fprintf(stderr, "%s: fault injection: crashing\n", who);
        raise(SIGSEGV);
        break;
    case MJRT_FAULT_ESCAPE:
        try_escape(c);
        break;
    default:
        break;
    }
    return c->nan_ticks > 0;
}

void ctl_compute_begin(mjrt_client_t *c)
{
    trace_logi(MJRT_TR_CTL_BEGIN, (unsigned)c->rep.tick, 0);
    c->c_start = ClockCycles();
}

void ctl_compute_end(mjrt_client_t *c)
{
    double us = (double)(ClockCycles() - c->c_start) * 1e6 / (double)c->cps;
    trace_logi(MJRT_TR_CTL_END, (unsigned)c->rep.tick, (unsigned)(us * 1000.0));
    c->us_sum += us;
    if (us > c->us_max) {
        c->us_max = us;
    }
    if (++c->n >= 2500 && !c->has_note) {     /* every ~5 s at 500 Hz */
        ctl_note(c, "compute time per tick: avg %.1f us, max %.1f us", c->us_sum / (double)c->n, c->us_max);
        c->n = 0;
        c->us_sum = 0.0;
        c->us_max = 0.0;
    }
}
