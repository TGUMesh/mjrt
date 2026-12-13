/*
 * mjrt controller protocol (shared by mjrt and every controller process).
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * A controller opens /dev/mujoco/<scene>/ctl and then loops on MsgSend():
 *
 *     controller                          mjrt
 *     ----------                          ----
 *     MsgSend(STEP, ctrl_k)  ---------->  resource-manager thread stores ctrl_k
 *         (reply-blocked)                 and the rcvid, returns _RESMGR_NOREPLY
 *                                         physics thread, next timer pulse:
 *                                           apply ctrl_k, mj_step(),
 *     <----------------------------------  MsgReply(rcvid, state_k+1)
 *     compute ctrl_k+1 ...
 *
 * The controller therefore runs exactly once per physics tick and must answer
 * before the next tick. If it is late, sends NaN/Inf, or disconnects, mjrt
 * applies the scene's safe action instead of its command.
 */
#ifndef MJRT_PROTO_H
#define MJRT_PROTO_H

#include <stdint.h>
#include <sys/iomsg.h>

#define MJRT_ROOT        "/dev/mujoco"
#define MJRT_MGRID       (_IOMGR_PRIVATE_BASE + 0x4D)   /* 'M' */
#define MJRT_MSG_STEP    1

#define MJRT_MAX_Q       64
#define MJRT_MAX_V       64
#define MJRT_MAX_U       32
#define MJRT_MAX_S       64
#define MJRT_NOTE_LEN    120

/* request flags */
#define MJRT_REQ_NO_CTRL   0x1u   /* first message: just wait for the next tick */
#define MJRT_REQ_HAS_NOTE  0x2u   /* note[] holds a message for mjrt's event log */
#define MJRT_REQ_HOLD      0x4u   /* no valid command: the controller asks for the safe action
                                     (ctl_lua does this while its Lua code has an error) */
#define MJRT_REQ_DRIVES    0x8u   /* this controller follows drive[] and action below */

/* reply status bits */
#define MJRT_ST_SAFE       0x1u   /* mjrt is applying the safe action */
#define MJRT_ST_PAUSED     0x2u

/* fault injection requests delivered to the controller (one-shot) */
enum mjrt_fault {
    MJRT_FAULT_NONE = 0,
    MJRT_FAULT_HANG,      /* spin forever: mjrt's watchdog must catch it */
    MJRT_FAULT_NAN,       /* send NaN commands for a while: mjrt must reject them */
    MJRT_FAULT_CRASH,     /* segfault: SLM must restart the process */
    MJRT_FAULT_ESCAPE,    /* try to open files / sockets: security policy must deny it */
};

/* what the operator asks for ("jump" on the cmd file, mjrt/drive.c); one-shot, like the faults */
enum mjrt_action {
    MJRT_ACT_NONE = 0,
    MJRT_ACT_JUMP,
    MJRT_ACT_SIT,
    MJRT_ACT_LIE,
    MJRT_ACT_STAND,
    MJRT_ACT_WAVE,
};

/* the most a "walk" command can ask for: m/s forward, m/s sideways, rad/s */
#define MJRT_DRIVE_VX    1.2
#define MJRT_DRIVE_VY    0.4
#define MJRT_DRIVE_TURN  1.5

typedef struct {
    struct _io_msg hdr;               /* type=_IO_MSG, mgrid=MJRT_MGRID, subtype=MJRT_MSG_STEP */
    uint32_t nu;                      /* number of valid entries in ctrl[] */
    uint32_t flags;                   /* MJRT_REQ_* */
    double   ctrl[MJRT_MAX_U];
    char     note[MJRT_NOTE_LEN];
} mjrt_step_req_t;

typedef struct {
    uint64_t tick;                    /* physics ticks since start */
    double   time;                    /* simulation time (s) */
    uint32_t epoch;                   /* increments on every reset */
    uint32_t status;                  /* MJRT_ST_* */
    uint32_t fault;                   /* enum mjrt_fault, one-shot */
    uint32_t nq, nv, nu, nsensordata;
    uint32_t action;                  /* enum mjrt_action, one-shot */
    double   drive[3];                /* speed asked for: forward, left (m/s), turn (rad/s) */
    double   qpos[MJRT_MAX_Q];
    double   qvel[MJRT_MAX_V];
    double   sensordata[MJRT_MAX_S];
} mjrt_step_rep_t;

#endif /* MJRT_PROTO_H */
