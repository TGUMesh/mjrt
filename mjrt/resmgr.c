/*
 * /dev/mujoco/<scene>: the simulation as a QNX resource manager.
 *
 *   ls  /dev/mujoco/quadruped
 *   cat /dev/mujoco/quadruped/qpos            joint positions, one line
 *   cat /dev/mujoco/quadruped/state           everything the viewer needs (JSON)
 *   cat /dev/mujoco/quadruped/stats           our loop timing
 *   echo "0 80 0 100" > /dev/mujoco/quadruped/push/torso   80 N sideways for 100 ms
 *   echo "fault kill"  > /dev/mujoco/quadruped/cmd
 *   echo "walk 0.5"    > /dev/mujoco/quadruped/cmd         walk, jump, sit: see drive.c
 *   echo "load 10"     > /dev/mujoco/quadruped/cmd         the stress test, see env.c
 *
 * Controllers open "ctl" read/write and exchange one message per tick with
 * MsgSend(); see mjrt_proto.h. Requests are answered from the physics thread
 * (deferred reply), which is what ties the controller to the physics clock.
 *
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <errno.h>
#include <math.h>
#include <limits.h>
#include <signal.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>

struct mj_ocb;
#define IOFUNC_OCB_T        struct mj_ocb
#define THREAD_POOL_PARAM_T dispatch_context_t
#include <sys/iofunc.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#ifdef MJRT_USE_SECPOL
#include <secpol/secpol.h>
#endif

#include "mjrt.h"

#ifndef _IO_READ_GET_NBYTES
#define _IO_READ_GET_NBYTES(m)  ((m)->i.nbytes)
#endif
#ifndef _IO_WRITE_GET_NBYTES
#define _IO_WRITE_GET_NBYTES(m) ((m)->i.nbytes)
#endif

enum node {
    N_ROOT, N_INFO, N_MODEL, N_STATE, N_QPOS, N_QVEL, N_CTRL, N_SENSOR,
    N_STATS, N_EVENTS, N_BODIES, N_ENV, N_CMD, N_CTL, N_PUSHDIR, N_PUSH,
};

static const struct {
    const char *name;
    enum node   node;
    mode_t      mode;
} files[] = {
    {"info",       N_INFO,    S_IFREG | 0444},
    {"model.json", N_MODEL,   S_IFREG | 0444},
    {"state",      N_STATE,   S_IFREG | 0444},
    {"qpos",       N_QPOS,    S_IFREG | 0444},
    {"qvel",       N_QVEL,    S_IFREG | 0444},
    {"ctrl",       N_CTRL,    S_IFREG | 0444},
    {"sensordata", N_SENSOR,  S_IFREG | 0444},
    {"stats",      N_STATS,   S_IFREG | 0444},
    {"events",     N_EVENTS,  S_IFREG | 0444},
    {"bodies",     N_BODIES,  S_IFREG | 0444},
    {"env",        N_ENV,     S_IFREG | 0444},
    {"cmd",        N_CMD,     S_IFREG | 0222},
    {"ctl",        N_CTL,     S_IFCHR | 0666},
    {"push",       N_PUSHDIR, S_IFDIR | 0555},
};
#define NFILES ((int)(sizeof files / sizeof files[0]))

struct mj_ocb {
    iofunc_ocb_t hdr;            /* must be first */
    enum node    node;
    int          body;           /* N_PUSH */
    int          is_controller;  /* this open is the scene's controller */
    char        *buf;            /* text snapshot served by read() */
    size_t       len;
};

static iofunc_attr_t root_attr;
static iofunc_attr_t file_attr[NFILES];
static iofunc_attr_t *push_attr;     /* one per body */
static int ctl_claimed;              /* a controller open is in progress (under g.lock) */

/* ---------------------------------------------------------------- open */

static int mj_open(resmgr_context_t *ctp, io_open_t *msg, iofunc_attr_t *handle, void *extra)
{
    (void)handle;
    (void)extra;
    const char *path = msg->connect.path;
    iofunc_attr_t *attr = NULL;
    enum node node = N_ROOT;
    int body = -1;

    if (path[0] == '\0') {
        attr = &root_attr;
        node = N_ROOT;
    } else if (strncmp(path, "push/", 5) == 0) {
        body = mj_name2id(g.m, mjOBJ_BODY, path + 5);
        if (body <= 0) {
            return ENOENT;
        }
        attr = &push_attr[body];
        node = N_PUSH;
    } else {
        for (int i = 0; i < NFILES; i++) {
            if (strcmp(path, files[i].name) == 0) {
                attr = &file_attr[i];
                node = files[i].node;
                break;
            }
        }
    }
    if (!attr) {
        return ENOENT;
    }

    /* A real read/write open of "ctl" makes the caller this scene's controller.
     * (stat() and friends arrive as combine messages without write access.) */
    int as_controller = node == N_CTL && msg->connect.subtype == _IO_CONNECT_OPEN &&
                        (msg->connect.ioflag & _IO_FLAG_WR);
    if (as_controller) {
        /* Claim the slot first so two controllers opening at the same moment
         * cannot both get it (the pool runs several threads). */
        pthread_mutex_lock(&g.lock);
        int busy = g.ctl_open || ctl_claimed;
        if (!busy) {
            ctl_claimed = 1;
        }
        pthread_mutex_unlock(&g.lock);
        if (busy) {
            return EBUSY;
        }
    }

    struct mj_ocb *ocb = NULL;
    int status = iofunc_open(ctp, msg, attr, NULL, NULL);
    if (status == EOK) {
        ocb = calloc(1, sizeof *ocb);
        status = ocb ? EOK : ENOMEM;
    }
    if (status == EOK) {
        ocb->node = node;
        ocb->body = body;
        status = iofunc_ocb_attach(ctp, msg, ocb, attr, NULL);
    }
    if (status != EOK) {
        free(ocb);
        if (as_controller) {
            pthread_mutex_lock(&g.lock);
            ctl_claimed = 0;
            pthread_mutex_unlock(&g.lock);
        }
        return status;
    }

    if (as_controller) {
        pthread_mutex_lock(&g.lock);
        ctl_claimed = 0;
        ocb->is_controller = 1;
        g.ctl_open = 1;
        g.ctl_pid = ctp->info.pid;
        g.ctl_fresh = 0;
        g.ctl_bad = 0;
        g.ctl_hold = 0;
        g.ctl_missed = 0;
        g.ctl_heard = 0;
        g.ctl_silent = 0;
        g.ctl_rcvid = 0;
        g.ctl_drives = 0;
        drive_clear();
        if (g.stats.ctl_connects++ > 0) {
            g.ctl_restarts++;
        }
        uint32_t restarts = g.ctl_restarts;
        pthread_mutex_unlock(&g.lock);
        event("controller connected: pid %d%s", (int)ctp->info.pid, restarts ? " (restarted)" : "");
    }
    return EOK;
}

/* ---------------------------------------------------------------- read */

static const char *dir_entry(const struct mj_ocb *ocb, int index)
{
    if (ocb->node == N_ROOT) {
        return index < NFILES ? files[index].name : NULL;
    }
    /* push/: every body except the world */
    int b = index + 1;
    return b < g.nbody ? mj_id2name(g.m, mjOBJ_BODY, b) : NULL;
}

static int read_dir(resmgr_context_t *ctp, io_read_t *msg, struct mj_ocb *ocb)
{
    size_t cap = _IO_READ_GET_NBYTES(msg);
    if (cap > 16384) {
        cap = 16384;
    }
    char *buf = malloc(cap ? cap : 1);
    size_t used = 0;
    if (!buf) {
        return ENOMEM;
    }
    for (;;) {
        const char *name = dir_entry(ocb, (int)ocb->hdr.offset);
        if (!name) {
            break;
        }
        size_t namelen = strlen(name);
        size_t reclen = (offsetof(struct dirent, d_name) + namelen + 1 + 7) & ~(size_t)7;
        if (used + reclen > cap) {
            break;
        }
        struct dirent *dp = (struct dirent *)(void *)(buf + used);
        memset(dp, 0, reclen);
        dp->d_ino = (ino_t)(ocb->hdr.offset + 2);
        dp->d_offset = (off_t)ocb->hdr.offset;
        dp->d_reclen = (int16_t)reclen;
        dp->d_namelen = (int16_t)namelen;
        memcpy(dp->d_name, name, namelen + 1);
        used += reclen;
        ocb->hdr.offset++;
    }
    MsgReply(ctp->rcvid, (long)used, buf, used);
    free(buf);
    return _RESMGR_NOREPLY;
}

static char *generate(struct mj_ocb *ocb, size_t *len)
{
    sbuf_t s = {0};
    switch (ocb->node) {
    case N_INFO:   return export_info_text(len);
    case N_MODEL: {
        char *p = malloc(g_model_json_len + 1);
        if (p) {
            memcpy(p, g_model_json, g_model_json_len + 1);
            *len = g_model_json_len;
        }
        return p;
    }
    case N_STATE:  return export_state_json(len);
    case N_QPOS:   return export_vector_text(0, len);
    case N_QVEL:   return export_vector_text(1, len);
    case N_CTRL:   return export_vector_text(2, len);
    case N_SENSOR: return export_vector_text(3, len);
    case N_STATS:  return export_stats_text(len);
    case N_EVENTS: return events_text(len);
    case N_BODIES: return export_bodies_text(len);
    case N_ENV:    return export_env_text(len);
    case N_CTL:
        pthread_mutex_lock(&g.lock);
        sb_printf(&s, "controller %s, pid %d, restarts %u\n", g.ctl_open ? "connected" : "absent",
                  (int)g.ctl_pid, g.ctl_restarts);
        pthread_mutex_unlock(&g.lock);
        *len = s.len;
        return s.p;
    default:
        *len = 0;
        return calloc(1, 1);
    }
}

static int mj_read(resmgr_context_t *ctp, io_read_t *msg, struct mj_ocb *ocb)
{
    int status = iofunc_read_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    unsigned xtype = msg->i.xtype & _IO_XTYPE_MASK;
    if (ocb->node == N_ROOT || ocb->node == N_PUSHDIR) {
        /* QNX 8.0's readdir() sends _IO_XTYPE_READDIR; plain reads send _IO_XTYPE_NONE. */
        if (xtype != _IO_XTYPE_NONE && xtype != _IO_XTYPE_READDIR) {
            return ENOSYS;
        }
        return read_dir(ctp, msg, ocb);
    }
    if (xtype != _IO_XTYPE_NONE) {
        return ENOSYS;
    }
    /* Reading from offset 0 takes a fresh snapshot; continuing reads (cat with a
     * small buffer) keep serving the same one, so a reader never sees a torn state. */
    if (ocb->hdr.offset == 0 || !ocb->buf) {
        free(ocb->buf);
        ocb->buf = generate(ocb, &ocb->len);
        if (!ocb->buf) {
            ocb->len = 0;
            return ENOMEM;
        }
    }
    size_t off = (size_t)ocb->hdr.offset;
    size_t nbytes = off < ocb->len ? ocb->len - off : 0;
    if (nbytes > _IO_READ_GET_NBYTES(msg)) {
        nbytes = _IO_READ_GET_NBYTES(msg);
    }
    _IO_SET_READ_NBYTES(ctp, nbytes);
    if (nbytes == 0) {
        return _RESMGR_NPARTS(0);
    }
    SETIOV(ctp->iov, ocb->buf + off, nbytes);
    ocb->hdr.offset += (off_t)nbytes;
    return _RESMGR_NPARTS(1);
}

/* ---------------------------------------------------------------- write */

static int do_command(char *line)
{
    char *save = NULL, *args[4], said[64] = "";
    int nargs = 0;
    char *verb = strtok_r(line, " \t\r\n", &save);
    while (verb && nargs < 4 && (args[nargs] = strtok_r(NULL, " \t\r\n", &save)) != NULL) {
        size_t n = strlen(said);
        snprintf(said + n, sizeof said - n, " %s", args[nargs++]);
    }
    char *arg = nargs ? args[0] : NULL;
    int status = EOK;

    if (!verb) {
        return EOK;
    }
    pthread_mutex_lock(&g.lock);
    if (!strcasecmp(verb, "reset")) {
        int key = arg ? mj_name2id(g.m, mjOBJ_KEY, arg) : -1;
        if (arg && key < 0) {
            status = EINVAL;
        } else {
            g.reset_key = key;
            g.reset_pending = 1;
        }
    } else if (!strcasecmp(verb, "pause")) {
        g.paused = 1;
    } else if (!strcasecmp(verb, "resume")) {
        g.paused = 0;
    } else if (!strcasecmp(verb, "safe")) {
        g.force_safe = arg && !strcasecmp(arg, "on");
    } else if (!strcasecmp(verb, "reload")) {
        /* playground only (-R): mjrt_reload() logs what happened itself */
        pthread_mutex_unlock(&g.lock);
        return mjrt_reload();
    } else if (!strcasecmp(verb, "stats") && arg && !strcasecmp(arg, "reset")) {
        memset(&g.stats, 0, sizeof g.stats);
    } else if (!strcasecmp(verb, "fault") && arg) {
        if (!strcasecmp(arg, "kill")) {
            if (g.ctl_open && g.ctl_pid > 0) {
                pid_t pid = g.ctl_pid;
                pthread_mutex_unlock(&g.lock);
                event("fault injection: SIGKILL to controller pid %d", (int)pid);
                kill(pid, SIGKILL);
                return EOK;
            }
            status = ESRCH;
        } else if (!strcasecmp(arg, "hang"))   g.fault_pending = MJRT_FAULT_HANG;
        else if (!strcasecmp(arg, "nan"))      g.fault_pending = MJRT_FAULT_NAN;
        else if (!strcasecmp(arg, "crash"))    g.fault_pending = MJRT_FAULT_CRASH;
        else if (!strcasecmp(arg, "escape"))   g.fault_pending = MJRT_FAULT_ESCAPE;
        else if (!strcasecmp(arg, "clear"))    g.fault_pending = MJRT_FAULT_NONE;
        else status = EINVAL;
    } else {
        status = drive_command(verb, args, nargs);     /* walk, stop, jump, sit, lie, stand, wave */
        if (status == DRIVE_UNKNOWN) {
            status = env_command(verb, args, nargs);   /* load, wind, floor, heat, motor, storm, env */
        }
    }
    pthread_mutex_unlock(&g.lock);
    if (status == DRIVE_QUIET) {
        return EOK;
    }

    if (status == EOK) {
        event("command: %s%s", verb, said);
    }
    return status;
}

static int do_push(int body, const char *text)
{
    double f[3] = {0, 0, 0}, ms = 100.0;
    int n = sscanf(text, "%lf %lf %lf %lf", &f[0], &f[1], &f[2], &ms);
    if (n < 3 || !isfinite(f[0]) || !isfinite(f[1]) || !isfinite(f[2]) || !isfinite(ms)) {
        return EINVAL;
    }
    double mag = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
    if (mag > 2000.0) {                        /* operator pushes are capped at 2 kN */
        for (int k = 0; k < 3; k++) f[k] *= 2000.0 / mag;
    }
    if (ms < 1.0) ms = 1.0;
    if (ms > 2000.0) ms = 2000.0;
    int ticks = (int)(ms * g.cfg.rate_hz / 1000.0 + 0.5);
    if (ticks < 1) ticks = 1;

    pthread_mutex_lock(&g.lock);
    int slot = -1;
    for (int i = 0; i < (int)(sizeof g.push / sizeof g.push[0]); i++) {
        if (g.push[i].ticks_left == 0 || g.push[i].body == body) {
            slot = i;
            break;
        }
    }
    if (slot >= 0) {
        g.push[slot].body = body;
        memcpy(g.push[slot].f, f, sizeof f);
        g.push[slot].ticks_left = ticks;
    }
    pthread_mutex_unlock(&g.lock);
    if (slot < 0) {
        return EAGAIN;
    }
    event("push %s: (%.0f, %.0f, %.0f) N for %.0f ms", mj_id2name(g.m, mjOBJ_BODY, body), f[0], f[1], f[2], ms);
    return EOK;
}

static int mj_write(resmgr_context_t *ctp, io_write_t *msg, struct mj_ocb *ocb)
{
    char buf[256];
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) {
        return status;
    }
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) {
        return ENOSYS;
    }
    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    size_t n = nbytes < sizeof buf - 1 ? nbytes : sizeof buf - 1;
    if (resmgr_msgget(ctp, buf, n, sizeof msg->i) == -1) {
        return errno;
    }
    buf[n] = '\0';

    switch (ocb->node) {
    case N_CMD:  status = do_command(buf); break;
    case N_PUSH: status = do_push(ocb->body, buf); break;
    default:     status = EBADF; break;
    }
    if (status != EOK) {
        return status;
    }
    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return _RESMGR_NPARTS(0);
}

/* ---------------------------------------------------------------- controller messages */

static int mj_msg(resmgr_context_t *ctp, io_msg_t *msg, struct mj_ocb *ocb)
{
    static uint64_t reject_logged;
    mjrt_step_req_t req;

    if (msg->i.mgrid != MJRT_MGRID || msg->i.subtype != MJRT_MSG_STEP) {
        return ENOSYS;
    }
    if (!ocb->is_controller) {
        return EPERM;
    }
    memset(&req, 0, sizeof req);
    ssize_t got = resmgr_msgget(ctp, &req, sizeof req, 0);
    if (got < (ssize_t)offsetof(mjrt_step_req_t, ctrl)) {
        return EBADMSG;
    }
    if (req.flags & MJRT_REQ_HAS_NOTE) {
        req.note[MJRT_NOTE_LEN - 1] = '\0';
        event("controller says: %s", req.note);
    }

    int ok = 1;
    pthread_mutex_lock(&g.lock);
    if (g.ctl_rcvid) {
        pthread_mutex_unlock(&g.lock);
        return EBUSY;                      /* one outstanding step per controller */
    }
    g.ctl_drives = (req.flags & MJRT_REQ_DRIVES) != 0;
    if (req.flags & MJRT_REQ_HOLD) {
        g.ctl_hold = 1;                    /* alive, but no command: safe action */
        g.ctl_fresh = 0;
        g.ctl_bad = 0;
    } else if (!(req.flags & MJRT_REQ_NO_CTRL)) {
        g.ctl_hold = 0;
        ok = (int)req.nu == g.nu;
        for (int i = 0; ok && i < g.nu; i++) {
            ok = isfinite(req.ctrl[i]);
        }
        if (ok) {
            memcpy(g.ctl_cmd, req.ctrl, sizeof(double) * (size_t)g.nu);
            g.ctl_fresh = 1;
            g.ctl_bad = 0;
        } else {
            g.ctl_fresh = 0;
            g.ctl_bad = 1;
            g.stats.rejected++;
        }
    }
    uint64_t rejected = g.stats.rejected;
    g.ctl_heard = 1;                       /* alive, even if the command was bad */
    g.ctl_rcvid = ctp->rcvid;              /* answered by the physics thread */
    pthread_mutex_unlock(&g.lock);
    trace_logi(MJRT_TR_CMD_RECV, (unsigned)ctp->info.pid, (unsigned)ok);

    if (rejected != reject_logged && (rejected == 1 || rejected % 100 == 0)) {
        reject_logged = rejected;
        event("rejected invalid controller command (NaN/Inf or wrong size), %llu so far",
              (unsigned long long)rejected);
    }
    return _RESMGR_NOREPLY;
}

/* A controller REPLY-blocked on its step message was interrupted (a signal, or a
 * timeout it set). If the physics thread still holds that rcvid, take it back and
 * answer with EINTR, so the tick never replies to a stale receive ID. */
static int mj_unblock(resmgr_context_t *ctp, io_pulse_t *msg, struct mj_ocb *ocb)
{
    pthread_mutex_lock(&g.lock);
    int ours = ocb->is_controller && g.ctl_rcvid != 0 && g.ctl_rcvid == ctp->rcvid;
    if (ours) {
        g.ctl_rcvid = 0;
    }
    pthread_mutex_unlock(&g.lock);
    if (ours) {
        MsgError(ctp->rcvid, EINTR);
        return _RESMGR_NOREPLY;
    }
    return iofunc_unblock_default(ctp, msg, (void *)ocb);
}

/* ---------------------------------------------------------------- close */

static int mj_close_ocb(resmgr_context_t *ctp, void *reserved, struct mj_ocb *ocb)
{
    (void)reserved;
    if (ocb->is_controller) {
        pthread_mutex_lock(&g.lock);
        pid_t pid = g.ctl_pid;
        g.ctl_open = 0;
        g.ctl_pid = 0;
        g.ctl_fresh = 0;
        g.ctl_bad = 0;
        g.ctl_hold = 0;
        g.ctl_missed = 0;
        g.ctl_rcvid = 0;
        drive_clear();
        pthread_mutex_unlock(&g.lock);
        event("controller disconnected: pid %d", (int)pid);
    }
    free(ocb->buf);
    iofunc_ocb_detach(ctp, ocb);
    free(ocb);
    return EOK;
}

/* ---------------------------------------------------------------- start */

int resmgr_start(void)
{
    static resmgr_connect_funcs_t connect_funcs;
    static resmgr_io_funcs_t io_funcs;
    resmgr_attr_t rattr;
    thread_pool_attr_t pool_attr;
    char path[PATH_MAX];

    dispatch_t *dpp = dispatch_create_channel(-1, DISPATCH_FLAG_NOLOCK);
    if (!dpp) {
        perror("mjrt: dispatch_create_channel");
        return -1;
    }
    memset(&rattr, 0, sizeof rattr);
    rattr.nparts_max = 2;
    rattr.msg_max_size = 4096;

    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    connect_funcs.open = mj_open;
    io_funcs.read = mj_read;
    io_funcs.write = mj_write;
    io_funcs.msg = mj_msg;
    io_funcs.unblock = mj_unblock;
    io_funcs.close_ocb = mj_close_ocb;

    iofunc_attr_init(&root_attr, S_IFDIR | 0555, NULL, NULL);
    for (int i = 0; i < NFILES; i++) {
        iofunc_attr_init(&file_attr[i], files[i].mode, NULL, NULL);
    }
    push_attr = calloc((size_t)g.nbody, sizeof *push_attr);
    if (!push_attr) {
        return -1;
    }
    for (int b = 0; b < g.nbody; b++) {
        iofunc_attr_init(&push_attr[b], S_IFREG | 0222, NULL, NULL);
    }

    snprintf(path, sizeof path, MJRT_ROOT "/%s", g.cfg.scene);
#ifdef MJRT_USE_SECPOL
    /* Path permissions may be overridden by the system security policy. */
    int id = secpol_resmgr_attach(NULL, dpp, &rattr, path, _FTYPE_ANY, _RESMGR_FLAG_DIR,
                                  &connect_funcs, &io_funcs, &root_attr, NULL);
    if (id == -1) {
        /* e.g. libsecpol without a loaded policy. A policy that forbids the attach
         * forbids the plain call as well, so this fallback grants nothing extra. */
        fprintf(stderr, "mjrt: secpol_resmgr_attach(%s): %s; using resmgr_attach()\n", path, strerror(errno));
        id = resmgr_attach(dpp, &rattr, path, _FTYPE_ANY, _RESMGR_FLAG_DIR,
                           &connect_funcs, &io_funcs, &root_attr);
    }
#else
    int id = resmgr_attach(dpp, &rattr, path, _FTYPE_ANY, _RESMGR_FLAG_DIR,
                           &connect_funcs, &io_funcs, &root_attr);
#endif
    if (id == -1) {
        fprintf(stderr, "mjrt: cannot attach %s: %s\n", path, strerror(errno));
        return -1;
    }

    memset(&pool_attr, 0, sizeof pool_attr);
    pool_attr.handle = dpp;
    pool_attr.context_alloc = dispatch_context_alloc;
    pool_attr.block_func = dispatch_block;
    pool_attr.unblock_func = dispatch_unblock;
    pool_attr.handler_func = dispatch_handler;
    pool_attr.context_free = dispatch_context_free;
    pool_attr.lo_water = 2;
    pool_attr.hi_water = 4;
    pool_attr.increment = 1;
    pool_attr.maximum = 8;
    thread_pool_t *tpp = thread_pool_create(&pool_attr, 0);
    if (!tpp || thread_pool_start(tpp) == -1) {
        perror("mjrt: thread pool");
        return -1;
    }
    event("serving %s", path);
    return 0;
}
