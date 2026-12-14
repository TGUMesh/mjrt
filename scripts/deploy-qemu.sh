#!/usr/bin/env bash
# Copy the stage (scripts/build-all.sh) to a running QNX 8.0 image, start mjrt, and
# forward the viewer to this host.
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   scripts/deploy-qemu.sh --image-dir ~/qnx-vm [--secpol] [--no-start] [--tests] [--loopback] [--tunnel]
#   scripts/deploy-qemu.sh --ip 192.168.122.50 ...
#
#   --image-dir D   directory of an image made with mkqnximage (its IP is found with --getip)
#   --ip A          target address, instead of --image-dir
#   --secpol        start with security types (image built with mkqnximage --secpol=...)
#   --no-start      copy only
#   --tests         also copy build/mujoco-tests-<arch> to /data/mujoco-tests (run qnxtests.sh there)
#   --loopback      run the controllers' loopback tests on the target against the Python reference
#                   here (tests/test_loopback.py), and ctl_lua's Playground and Blocks tests on
#                   the target (tests/test_playground.py, tests/test_blocks.py), with the .venv
#                   from scripts/setup-wsl.sh; results in build/loopback-qnx-<arch>.txt
#   --tunnel        finally forward localhost:8080 to the target's mjweb (Ctrl-C to stop).
#                   On WSL, http://localhost:8080 then works in the Windows browser too.
#
# Logs in as root: with your SSH key if the image accepts it, otherwise with the image's
# default password through sshpass (mkqnximage images: root/root; override with QNX_ROOT_PASSWORD).
set -euo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
ARCH=${ARCH:-x86_64}
IP="" IMAGE_DIR="" MODE=plain START=1 TESTS=0 LOOPBACK=0 TUNNEL=0
while [ $# -gt 0 ]; do
    case "$1" in
        --image-dir) IMAGE_DIR=$2; shift 2 ;;
        --ip) IP=$2; shift 2 ;;
        --secpol) MODE=secpol; shift ;;
        --no-start) START=0; shift ;;
        --tests) TESTS=1; shift ;;
        --loopback) LOOPBACK=1; shift ;;
        --tunnel) TUNNEL=1; shift ;;
        *) sed -n '2,20p' "$0" >&2; exit 2 ;;
    esac
done
STAGE=$REPO/build/stage-$ARCH
[ -d "$STAGE/bin" ] || { echo "no stage at $STAGE: run scripts/build-all.sh first" >&2; exit 1; }
if [ -z "$IP" ]; then
    [ -n "$IMAGE_DIR" ] || { echo "give --image-dir or --ip" >&2; exit 2; }
    IP=$(cd "$IMAGE_DIR" && mkqnximage --getip)
fi
echo "target: $IP"

SSH_OPTS=(-o StrictHostKeyChecking=accept-new -o ConnectTimeout=10)
if ssh "${SSH_OPTS[@]}" -o BatchMode=yes "root@$IP" true 2>/dev/null; then
    SSH=(ssh "${SSH_OPTS[@]}") SCP=(scp "${SSH_OPTS[@]}")
else
    command -v sshpass >/dev/null || { echo "key login failed and sshpass is missing (apt install sshpass)" >&2; exit 1; }
    export SSHPASS=${QNX_ROOT_PASSWORD:-root}
    SSH=(sshpass -e ssh "${SSH_OPTS[@]}") SCP=(sshpass -e scp "${SSH_OPTS[@]}")
fi
on_target() { "${SSH[@]}" "root@$IP" "$@"; }

on_target "uname -a"
on_target "[ -x /data/mjrt/bin/mjrt-stop.sh ] && /data/mjrt/bin/mjrt-stop.sh || true"
# Remove the old libraries first: QNX refuses to overwrite a shared library that a process
# still has mapped (one still exiting after mjrt-stop.sh), but unlinking it is fine.
on_target "rm -rf /data/mjrt/lib; mkdir -p /data/mjrt"
"${SCP[@]}" -r "$STAGE"/. "root@$IP:/data/mjrt/"
on_target "chmod 755 /data/mjrt/bin/* /data/mjrt/tests/*"

# QNX utilities the demo uses; copy them from the SDP if this image does not include them.
for tool in slm slmctl tracelogger traceprinter; do
    if ! on_target "command -v $tool >/dev/null 2>&1 || [ -x /data/mjrt/bin/$tool ]"; then
        src=$(find "$QNX_TARGET/$ARCH" -type f -name "$tool" 2>/dev/null | head -1)
        if [ -n "$src" ]; then
            echo "copying $tool from the SDP ($src)"
            "${SCP[@]}" "$src" "root@$IP:/data/mjrt/bin/$tool"
            on_target "chmod 755 /data/mjrt/bin/$tool"
        else
            echo "warning: $tool is neither on the target nor in \$QNX_TARGET/$ARCH" >&2
        fi
    fi
done

if [ "$TESTS" = 1 ]; then
    T=$REPO/build/mujoco-tests-$ARCH
    [ -d "$T" ] || { echo "no $T: run scripts/build-all.sh --tests" >&2; exit 1; }
    on_target "rm -rf /data/mujoco-tests && mkdir -p /data/mujoco-tests"
    "${SCP[@]}" -r "$T"/. "root@$IP:/data/mujoco-tests/"
    on_target "chmod 755 /data/mujoco-tests/qnxtests.sh /data/mujoco-tests/bin/*"
    echo "MuJoCo tests copied. Run them with:  ssh root@$IP 'cd /data/mujoco-tests && ./qnxtests.sh'"
fi

if [ "$LOOPBACK" = 1 ]; then
    PY=$REPO/.venv/bin/python
    [ -x "$PY" ] || PY=python3
    OUT=$REPO/build/loopback-qnx-$ARCH.txt
    echo "loopback tests: controllers on $IP, Python reference here -> $OUT"
    if ! LOOPBACK_SSH="${SSH[*]} root@$IP" LOOPBACK_BIN=/data/mjrt/tests \
            "$PY" -m pytest -v -p no:cacheprovider "$REPO/tests/test_loopback.py" \
            "$REPO/tests/test_playground.py" "$REPO/tests/test_blocks.py" 2>&1 | tee "$OUT"; then
        echo "warning: loopback tests failed on the target (see $OUT)" >&2
    fi
fi

if [ "$START" = 1 ]; then
    on_target "PATH=/data/mjrt/bin:\$PATH /data/mjrt/bin/mjrt-start.sh $MODE"
    if [ "$LOOPBACK" = 1 ]; then
        echo "stress tests: the running quadruped on $IP"
        if ! MJRT_URL=http://$IP:8080 "$PY" -m pytest -v -p no:cacheprovider \
                "$REPO/tests/test_stress.py" "$REPO/tests/test_drive.py" 2>&1 | tee -a "$OUT"; then
            echo "warning: stress tests failed on the target (see $OUT)" >&2
        fi
    fi
fi
if [ "$TUNNEL" = 1 ]; then
    echo "viewer: http://localhost:8080  (forwarded to $IP:8080; Ctrl-C to stop)"
    "${SSH[@]}" -N -L 8080:127.0.0.1:8080 "root@$IP"
fi
