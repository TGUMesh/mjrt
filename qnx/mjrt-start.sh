#!/bin/sh
# Start mjrt on QNX: both physics servers, their controllers and the web bridge,
# supervised by a separate instance of the System Launch and Monitor (SLM).
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   mjrt-start.sh          processes isolated by user ID
#   mjrt-start.sh secpol   also with security types (image built with
#                          mkqnximage --secpol=open or --secpol=secure, docs/SECURITY.md)
#
# Run as root. Logs: /data/mjrt/log. Stop with mjrt-stop.sh.

ROOT=${MJRT_ROOT:-/data/mjrt}
SLM_PATH=/dev/slm-mjrt
MODE=${1:-plain}

case "$MODE" in
    plain|secpol) ;;
    *) echo "usage: $0 [plain|secpol]" >&2; exit 2 ;;
esac
if [ -e "$SLM_PATH" ] || [ -e /dev/mujoco/quadruped ] || [ -e /dev/mujoco/playground ]; then
    echo "mjrt is already running; stop it first with $ROOT/bin/mjrt-stop.sh" >&2
    exit 1
fi
if ! command -v slm >/dev/null 2>&1; then
    echo "slm (System Launch and Monitor) is not on this target; scripts/deploy-qemu.sh copies it from the SDP" >&2
    exit 1
fi

mkdir -p "$ROOT/log"
# SLM opens each component's stderr log after switching to the component's user, and the
# log directory belongs to root. Give each unprivileged component its own log file, so it
# can write that file and nothing else in the directory.
for f in ctl-quadruped:user1 ctl-cartpole:user1 ctl-playground:user1 mjweb:qnxuser; do
    log="$ROOT/log/${f%%:*}.log"
    touch "$log"
    chown "${f#*:}" "$log"
    chmod 640 "$log"
done
# The Playground: mjweb (qnxuser) saves the viewer's model and code here; mjrt (root)
# and ctl_lua (user1) read them. Starts with the pendulum example.
PLAY="$ROOT/play"
mkdir -p "$PLAY"
if [ ! -f "$PLAY/model.xml" ] || [ ! -f "$PLAY/controller.lua" ]; then
    cp "$ROOT/models/play/pendulum.xml" "$PLAY/model.xml"
    cp "$ROOT/models/play/pendulum.lua" "$PLAY/controller.lua"
fi
rm -f "$PLAY/model.next.xml" "$PLAY"/.*.tmp
chown -R qnxuser "$PLAY"
chmod 755 "$PLAY"
chmod 644 "$PLAY"/*

# The file a compromised controller tries to read when the viewer injects "Escape".
if [ ! -f "$ROOT/secret.txt" ]; then
    echo "mjrt demo secret: no controller may ever read this file" > "$ROOT/secret.txt"
fi
chown root "$ROOT/secret.txt"
chmod 600 "$ROOT/secret.txt"

CONF="$ROOT/etc/slm-mjrt.xml"
if [ "$MODE" = secpol ]; then
    CONF="$ROOT/log/slm-mjrt-secpol.xml"
    sed -e 's|<!-- secpol: \(.*\) -->|\1|' "$ROOT/etc/slm-mjrt.xml" > "$CONF"
fi

# -R: the demo kills controllers on purpose, so allow frequent restarts (default is 2/min).
# -b 0: restart at once; the controller's own -w 1500 gives the robot time to settle.
nohup slm -n "$SLM_PATH" -R 60/min -b 0 -v "$CONF" > "$ROOT/log/slm.out" 2>&1 &
echo $! > "$ROOT/log/slm.pid"

if ! waitfor /dev/mujoco/quadruped 20 || ! waitfor /dev/mujoco/cartpole 20; then
    echo "mjrt did not come up; see $ROOT/log/*.log and slog2info" >&2
    exit 1
fi
if ! waitfor /dev/mujoco/playground 20; then
    echo "warning: the Playground did not come up; see $ROOT/log/mjrt-playground.log" >&2
fi
sleep 2
slmctl -n "$SLM_PATH" "listall"
echo
echo "mjrt is running ($MODE). Viewer: http://<this target>:8080/   Shell: ls /dev/mujoco"
