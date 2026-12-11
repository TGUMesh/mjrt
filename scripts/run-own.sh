#!/usr/bin/env bash
# Run your own MuJoCo model and C controller on the QNX target, next to the built-in scenes.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   scripts/run-own.sh --model my_robot.xml --controller my_ctl.c [--name mine] [--key home]
#                      [--ip A | --image-dir D] [--cpu N]
#   scripts/run-own.sh --stop [--name mine] [--ip A | --image-dir D]
#
# Compiles the controller with qcc against controllers/ctl_common.c (start from
# controllers/ctl_template.c), copies it and the model to /data/mjrt/own/<name> on the
# target, and starts an mjrt for the model (SCHED_FIFO 40, safe action damp:2) and the
# controller (SCHED_FIFO 35, as user1). The scene appears in the viewer as a new tab and
# at /dev/mujoco/<name>. Run it again to replace both; --stop ends them.
#
# Needs the QNX SDP environment (source ~/qnx800/qnxsdp-env.sh) and an image with mjrt
# deployed (scripts/deploy-qemu.sh). This is a development path for the plain image:
# these processes are started from the shell, not by SLM, so nothing restarts them,
# and on a security-policy image they run without the policy's types.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
ARCH=${ARCH:-x86_64}
MODEL="" CTL="" NAME=mine KEY="" IP="" IMAGE_DIR="" CPU="" STOP=0
usage() { sed -n '2,18p' "$0" >&2; exit 2; }
while [ $# -gt 0 ]; do
    case "$1" in
        --model) MODEL=$2; shift 2 ;;
        --controller) CTL=$2; shift 2 ;;
        --name) NAME=$2; shift 2 ;;
        --key) KEY=$2; shift 2 ;;
        --ip) IP=$2; shift 2 ;;
        --image-dir) IMAGE_DIR=$2; shift 2 ;;
        --cpu) CPU=$2; shift 2 ;;
        --stop) STOP=1; shift ;;
        *) usage ;;
    esac
done
[[ "$NAME" =~ ^[a-z][a-z0-9_]{0,23}$ ]] || { echo "--name: lower-case letters, digits and _, at most 24" >&2; exit 2; }
case "$NAME" in quadruped|cartpole|playground) echo "--name $NAME is a built-in scene" >&2; exit 2 ;; esac
[[ -z "$KEY" || "$KEY" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "--key: a keyframe name" >&2; exit 2; }
[[ -z "$CPU" || "$CPU" =~ ^[0-9]+$ ]] || { echo "--cpu: a CPU number" >&2; exit 2; }
if [ "$STOP" = 0 ]; then
    [ -f "$MODEL" ] && [ -f "$CTL" ] || usage
    command -v qcc >/dev/null || { echo "qcc not found: source ~/qnx800/qnxsdp-env.sh first" >&2; exit 1; }
fi

if [ -z "$IP" ]; then
    [ -n "$IMAGE_DIR" ] || { echo "give --ip or --image-dir" >&2; exit 2; }
    IP=$(cd "$IMAGE_DIR" && mkqnximage --getip)
fi
SSH_OPTS=(-o StrictHostKeyChecking=accept-new -o ConnectTimeout=10)
if ssh "${SSH_OPTS[@]}" -o BatchMode=yes "root@$IP" true 2>/dev/null; then
    SSH=(ssh "${SSH_OPTS[@]}") SCP=(scp "${SSH_OPTS[@]}")
else
    command -v sshpass >/dev/null || { echo "key login failed and sshpass is missing" >&2; exit 1; }
    export SSHPASS=${QNX_ROOT_PASSWORD:-root}
    SSH=(sshpass -e ssh "${SSH_OPTS[@]}") SCP=(sshpass -e scp "${SSH_OPTS[@]}")
fi
on_target() { "${SSH[@]}" "root@$IP" "$@"; }

D=/data/mjrt/own/$NAME
BIN=ctl_own_$NAME                      # its own name, so slay finds exactly this controller
# Stops what an earlier run started: the controller by name, mjrt by the pid it saved.
STOP_CMD="slay -f -Q $BIN >/dev/null 2>&1; [ -f $D/mjrt.pid ] && kill \$(cat $D/mjrt.pid) 2>/dev/null; rm -f $D/mjrt.pid
          i=0; while [ -e /dev/mujoco/$NAME ] && [ \$i -lt 30 ]; do sleep 0.1; i=\$((i+1)); done"
if [ "$STOP" = 1 ]; then
    on_target "$STOP_CMD"
    echo "stopped $NAME on $IP"
    exit 0
fi

OUT=$REPO/build/own-$ARCH/$NAME
mkdir -p "$OUT"
echo "compiling $CTL for QNX $ARCH"
qcc -Vgcc_nto"$ARCH" -O2 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter -DMJRT_USE_SECPOL \
    -I"$REPO/controllers" -I"$REPO/mjrt" "$REPO/controllers/ctl_common.c" "$CTL" \
    -o "$OUT/$BIN" -lm -lsocket -lsecpol

echo "copying to $IP:$D"
on_target "$STOP_CMD; mkdir -p $D"
"${SCP[@]}" "$MODEL" "root@$IP:$D/model.xml"
"${SCP[@]}" "$OUT/$BIN" "root@$IP:$D/$BIN"
on_target "chmod 755 $D $D/$BIN; chmod 644 $D/model.xml"

echo "starting mjrt -n $NAME and $BIN"
MJRT_ARGS="-m $D/model.xml -n $NAME -s damp:2 -M 3 -W 250 -p 40${KEY:+ -k $KEY}${CPU:+ -c $CPU}"
CTL_ARGS="-n $NAME -p 35 -w 500${CPU:+ -c $CPU}"
on_target "cd $D && export LD_LIBRARY_PATH=/data/mjrt/lib
    nohup /data/mjrt/bin/mjrt $MJRT_ARGS </dev/null >mjrt.log 2>&1 &
    echo \$! > mjrt.pid
    i=0; while [ ! -e /dev/mujoco/$NAME ] && [ \$i -lt 50 ]; do sleep 0.1; i=\$((i+1)); done
    if [ ! -e /dev/mujoco/$NAME ]; then echo 'mjrt did not start:'; cat mjrt.log; exit 1; fi
    nohup on -u user1 $D/$BIN $CTL_ARGS </dev/null >ctl.log 2>&1 &
    sleep 1.5
    cat /dev/mujoco/$NAME/info; echo; cat /dev/mujoco/$NAME/events | tail -6"
echo
echo "running: /dev/mujoco/$NAME on $IP. In the viewer (http://localhost:8080 through the tunnel) it is the '$NAME' tab."
echo "logs: $D/mjrt.log and $D/ctl.log on the target.  Stop: scripts/run-own.sh --stop --name $NAME --ip $IP"
