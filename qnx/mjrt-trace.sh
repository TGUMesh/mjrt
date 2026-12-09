#!/bin/sh
# Record a kernel trace of running mjrt and list its user events, tick by tick.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   mjrt-trace.sh [seconds]      default 2 s, written to /data/mjrt/log/mjrt.kev
#
# The .kev file opens in the QNX System Profiler (Momentics IDE or the VS Code
# toolkit), where mjrt's markers (mjrt/mjrt_trace.h: TICK_BEGIN 10, STEP_DONE 11,
# REPLY 12, TICK_END 13, CMD_RECV 14, EVENT 15, CTL_BEGIN 20, CTL_END 21) line up
# with the kernel's own events: the timer pulse, MsgSend, MsgReply and the
# thread state changes between the physics thread and the controller.

ROOT=${MJRT_ROOT:-/data/mjrt}
SECS=${1:-2}
OUT="$ROOT/log/mjrt.kev"

mkdir -p "$ROOT/log"
# -n 0: no buffer-count limit, so -s alone decides the length; -w: wide mode, full event data
tracelogger -w -n 0 -s "$SECS" -f "$OUT" || exit 1
echo "trace written to $OUT"
if command -v traceprinter >/dev/null 2>&1; then
    echo "first mjrt user events:"
    traceprinter -f "$OUT" | grep -i "usr" | head -30
fi
