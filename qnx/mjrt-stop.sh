#!/bin/sh
# Stop mjrt: terminating its SLM instance stops every component it started.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.

ROOT=${MJRT_ROOT:-/data/mjrt}
PIDFILE="$ROOT/log/slm.pid"

if [ -f "$PIDFILE" ]; then
    kill "$(cat "$PIDFILE")" 2>/dev/null
    rm -f "$PIDFILE"
fi
i=0
while [ -e /dev/mujoco/quadruped ] || [ -e /dev/mujoco/cartpole ] || [ -e /dev/mujoco/playground ]; do
    i=$((i + 1))
    if [ $i -gt 50 ]; then
        # SLM gone but processes left over: stop them by name (these names are ours alone)
        slay -f -s SIGKILL ctl_quadruped ctl_policy ctl_lua mjweb mjrt 2>/dev/null
        break
    fi
    sleep 0.1
done
echo "mjrt stopped"
