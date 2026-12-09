/*
 * mjrt tracelogger user events.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * mjrt and the controllers mark each stage of a physics tick with QNX user
 * trace events. Capture a few seconds with tracelogger and the markers appear on
 * the same timeline as the kernel's own events (the timer pulse, MsgSend,
 * MsgReply, thread state changes):
 *
 *     tracelogger -s 2 -f /tmp/mjrt.kev        # QNX target, 2 s capture
 *     traceprinter -f /tmp/mjrt.kev | grep -i usr
 *
 * or open mjrt.kev in the QNX System Profiler (Momentics IDE / VS Code toolkit).
 * When no capture is running, each marker costs one short kernel call.
 *
 * One tick, in time order:
 *
 *   physics  TICK_BEGIN ........ STEP_DONE .. REPLY .. TICK_END
 *   ctl                                        (unblocks) CTL_BEGIN .. CTL_END, MsgSend
 *   resmgr                                                              CMD_RECV
 */
#ifndef MJRT_TRACE_H
#define MJRT_TRACE_H

#include <sys/neutrino.h>
#include <sys/trace.h>

enum mjrt_trace_code {
    /* mjrt physics thread (d1 = tick number, low 32 bits) */
    MJRT_TR_TICK_BEGIN = _NTO_TRACE_USERFIRST + 10,   /* d2 = reset epoch */
    MJRT_TR_STEP_DONE  = _NTO_TRACE_USERFIRST + 11,   /* d2 = mj_step() duration, ns */
    MJRT_TR_REPLY      = _NTO_TRACE_USERFIRST + 12,   /* d2 = 1 if a controller was released */
    MJRT_TR_TICK_END   = _NTO_TRACE_USERFIRST + 13,   /* d2 = whole tick, ns */
    /* mjrt resource-manager thread */
    MJRT_TR_CMD_RECV   = _NTO_TRACE_USERFIRST + 14,   /* d1 = controller pid, d2 = 1 if the command was valid */
    MJRT_TR_EVENT      = _NTO_TRACE_USERFIRST + 15,   /* string: every line of mjrt's event log */
    /* controllers (d1 = tick of the state they act on) */
    MJRT_TR_CTL_BEGIN  = _NTO_TRACE_USERFIRST + 20,
    MJRT_TR_CTL_END    = _NTO_TRACE_USERFIRST + 21,   /* d2 = compute time, ns */
};

#endif /* MJRT_TRACE_H */
