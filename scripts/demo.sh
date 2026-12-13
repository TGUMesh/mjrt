#!/usr/bin/env bash
# Drive the whole demo through mjweb's HTTP API: pushes and every fault, on the built-in
# scenes, driving the quadruped, the stress test (weight until the quadruped goes down, storm, ice, heat), and the
# Playground's uploads (good and broken Lua, a model swap, a rejected model), then print
# each scene's counters and event log. Works against QNX
# (http://localhost:8080 through scripts/deploy-qemu.sh --tunnel) and against the
# host mock (host/mock_mjrt.py, http://localhost:8091).
# Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
#
#   scripts/demo.sh [base_url] [--learn] [--fast]
#
#   --learn   skip the "escape" fault: use this while secpolgenerate records the
#             security policy, so the recording never allows what escape tries
#   --fast    shorter pauses (smoke test)
set -euo pipefail

BASE=http://localhost:8080 LEARN=0 PACE=1
for a in "$@"; do
    case "$a" in
        --learn) LEARN=1 ;;
        --fast) PACE=0.4 ;;
        http*) BASE=${a%/} ;;
        *) sed -n '2,16p' "$0" >&2; exit 2 ;;
    esac
done

wait_s() { sleep "$(awk -v a="$1" -v p="$PACE" 'BEGIN { print a * p }')"; }
cmd() { echo "  $1: $2"; curl -fsS -X POST --data "$2" "$BASE/api/s/$1/cmd" >/dev/null; }
push() { echo "  $1: push $2 ($3)"; curl -fsS -X POST --data "$3" "$BASE/api/s/$1/push/$2" >/dev/null; }
REPO=$(cd "$(dirname "$0")/.." && pwd)
# Playground: upload a file (model.xml goes to model.next.xml until "reload" accepts it).
put() { echo "  playground: upload $1 ($2)"; curl -fsS -X PUT --data-binary "@$3" "$BASE/api/play/$1" >/dev/null; }
put_text() { echo "  playground: upload $1 ($2)"; printf '%s\n' "$3" | curl -fsS -X PUT --data-binary @- "$BASE/api/play/$1" >/dev/null; }
said() {       # the latest event that matches $1, of the playground or of scene $2
    curl -fsS "$BASE/api/s/${2:-playground}/events" | grep -a -E "$1" | tail -n 1 | sed 's/^/    -> /' | cut -c1-200
}
reload() {     # expected HTTP code; a model mjrt accepts restarts the scene through SLM
    echo "  playground: reload (expect $1)"
    local code; code=$(curl -sS -o /dev/null -w '%{http_code}' -X POST --data reload "$BASE/api/s/playground/cmd")
    [ "$code" = "$1" ] || { echo "reload answered $code, expected $1" >&2; exit 1; }
    if [ "$1" = 204 ]; then
        wait_s 1
        for _ in $(seq 1 50); do curl -fsS -o /dev/null "$BASE/api/s/playground/info" 2>/dev/null && return; sleep 0.2; done
        echo "the playground did not come back" >&2; exit 1
    fi
}

curl -fsS "$BASE/api/system" >/dev/null 2>&1 || curl -fsS "$BASE/api/s/quadruped/info" >/dev/null || {
    echo "no mjweb at $BASE" >&2; exit 1; }

scenario() {   # scene body push_force
    local s=$1 body=$2 force=$3
    echo "== $s"
    cmd "$s" reset;               wait_s 4      # starts from its initial keyframe; controller takes over
    push "$s" "$body" "$force";   wait_s 3      # disturbance: the controller rejects it
    cmd "$s" "fault kill";        wait_s 5      # SIGKILL: safe action, SLM restart, settle, take over
    cmd "$s" "fault hang";        wait_s 5      # missed deadlines: safe action, watchdog SIGKILL, restart
    cmd "$s" "fault nan";         wait_s 3      # invalid commands rejected for 0.5 s
    cmd "$s" "fault crash";       wait_s 5      # SIGSEGV: SLM restart
    if [ "$LEARN" = 0 ]; then
        cmd "$s" "fault escape";  wait_s 2      # files and network: all denied under the policy
    fi
    cmd "$s" "safe on";           wait_s 2
    cmd "$s" "safe off";          wait_s 3
    cmd "$s" pause;               wait_s 1
    cmd "$s" resume;              wait_s 2
}

echo "== quadruped: driving (real pauses, also with --fast)"
Q=quadruped
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q "walk 0.8";                      sleep 3    # a trot
cmd $Q jump;                            sleep 4    # out of the walk: a leap, then it walks on
said "jumped" $Q
cmd $Q "walk 0.4 0 1";                  sleep 3    # a curve
cmd $Q stop;                            sleep 2
cmd $Q sit;                             sleep 2
cmd $Q wave;                            sleep 5
cmd $Q stand;                           sleep 3
cmd $Q reset;                           sleep 4
cmd $Q "terrain ramp"; cmd $Q "walk 0.8"; sleep 3  # 25 cm up: it feels the slope with its feet
echo "    -> torso is now at $(curl -fsS "$BASE/api/s/$Q/bodies" | awk '$2 == "torso" { print "x " $3 " m, z " $5 " m" }')"
sleep 4                                            # and down again
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q "terrain bumps"; cmd $Q "walk 1.2"; sleep 5 # across the bumps at full speed

echo "== quadruped: stress test (real pauses, also with --fast)"
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q "load 10";                       sleep 3    # it sags and holds
cmd $Q "load ramp 1";                   sleep 14   # the controller is not told: at about 20 kg it goes down
said "breaking point" $Q
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q storm;                           sleep 5    # 15 m/s gusts, wet floor: it stands
cmd $Q "floor ice"; cmd $Q "wind 25 90 0.5"; sleep 5    # it slides away, upright
echo "    -> torso is now at $(curl -fsS "$BASE/api/s/$Q/bodies" | awk '$2 == "torso" { print "x " $3 " m, y " $4 " m, z " $5 " m" }')"
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q "heat 60"; cmd $Q "load 25";     sleep 20   # down, and the hind motors overheat
said "torque limited" $Q
cmd $Q "env clear"; cmd $Q reset;       sleep 4
cmd $Q "motor FL_knee 0";               sleep 3    # one dead motor
said "DOWN" $Q
cmd $Q "env clear"; cmd $Q reset;       sleep 4

scenario quadruped torso "50 0 0 100"
scenario cartpole pole "1.5 0 0 100"

SCENES="quadruped cartpole"
if curl -fsS -o /dev/null "$BASE/api/s/playground/info" 2>/dev/null; then
    SCENES="$SCENES playground"
    P=$REPO/models/play
    echo "== playground: uploads"
    put model.xml "the pendulum" "$P/pendulum.xml"
    put controller.lua "its swing-up" "$P/pendulum.lua"
    reload 204;                             wait_s 4   # new mjrt with the pendulum; ctl_lua reconnects
    put_text controller.lua "a syntax error" 'function control(s) return { 0 } en'
    wait_s 2                                           # reported, the previous code keeps running
    said "lua error"
    put_text controller.lua "a runtime error" 'function control(s) return { s.nothing.x } end'
    wait_s 2                                           # every tick fails: mjrt's safe action
    said "lua error|SAFE ACTION"
    put controller.lua "the swing-up again" "$P/pendulum.lua"
    wait_s 3                                           # back in control
    said "new code loaded|safe action released"
    printf '<mujoco><worldbody><body><joint/><geom size="0.1"/></body><oops' > "${TMPDIR:-/tmp}/bad.xml"
    put model.xml "a broken model" "${TMPDIR:-/tmp}/bad.xml"
    reload 400;                             wait_s 1   # MuJoCo's error; the pendulum keeps running
    said "model error"
    put model.xml "the arm" "$P/arm.xml"
    put controller.lua "its circle" "$P/arm.lua"
    reload 204;                             wait_s 4
    if curl -fsS "$BASE/api/system" 2>/dev/null | grep -q '"mock": *true'; then
        echo "  (MOCK: no Lua controller runs on the host, so no faults to inject in the playground)"
    else
        scenario playground fore "0 0 20 100"
    fi
    put model.xml "the pendulum" "$P/pendulum.xml"
    put controller.lua "its swing-up" "$P/pendulum.lua"
    reload 204;                             wait_s 2
fi

for s in $SCENES; do
    echo
    echo "== $s: stats"
    curl -fsS "$BASE/api/s/$s/stats"
    echo "== $s: last events"
    curl -fsS "$BASE/api/s/$s/events" | tail -n 25
done
