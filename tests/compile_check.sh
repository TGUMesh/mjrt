#!/bin/sh
# Compile-check mjrt, the controllers and mjweb on a Linux host with GCC, without the
# QNX SDP. The QNX APIs come from tests/qnx-stubs: declarations only, written from the
# QNX 8.0 documentation, never linked or run. This catches C errors on every push; the
# real build uses SDP 8.0 (scripts/build-all.sh).
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   MUJOCO_INCLUDE=<mujoco 4.1.0 source>/include [LUA_INCLUDE=<lua 5.4.7 source>] tests/compile_check.sh
#
# controllers/ctl_lua.c is checked when LUA_INCLUDE is set.
set -u
cd "$(dirname "$0")/.." || exit 2
: "${MUJOCO_INCLUDE:?set MUJOCO_INCLUDE to the include directory of MuJoCo 4.1.0}"
CC=${CC:-gcc}
rc=0
FILES="mjrt/main.c mjrt/physics.c mjrt/env.c mjrt/drive.c mjrt/resmgr.c mjrt/export.c mjrt/events.c
       controllers/ctl_common.c controllers/ctl_quadruped.c controllers/ctl_policy.c
       controllers/ctl_template.c mjweb/mjweb.c"
LUA_FLAG=""
if [ -n "${LUA_INCLUDE:-}" ]; then
    FILES="$FILES controllers/ctl_lua.c"
    LUA_FLAG="-I$LUA_INCLUDE"
fi
for f in $FILES; do
    out=$($CC -std=c11 -O2 -D_GNU_SOURCE -D_QNX_SOURCE -DMJRT_USE_SECPOL \
          -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -Wshadow \
          -Itests/qnx-stubs -I"$MUJOCO_INCLUDE" -Imjrt -Icontrollers $LUA_FLAG \
          -include tests/qnx-stubs/qnx_force.h -c "$f" -o /dev/null 2>&1)
    if [ -n "$out" ]; then
        echo "=== $f"
        echo "$out"
        rc=1
    else
        echo "ok  $f"
    fi
done
exit $rc
