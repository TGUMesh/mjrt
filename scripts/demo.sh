#!/usr/bin/env bash
# Drive the whole demo through mjweb's HTTP API: pushes and every fault, on both
# scenes, then print each scene's counters and event log. Works against QNX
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
        *) sed -n '2,14p' "$0" >&2; exit 2 ;;
    esac
done

wait_s() { sleep "$(awk -v a="$1" -v p="$PACE" 'BEGIN { print a * p }')"; }
cmd() { echo "  $1: $2"; curl -fsS -X POST --data "$2" "$BASE/api/s/$1/cmd" >/dev/null; }
push() { echo "  $1: push $2 ($3)"; curl -fsS -X POST --data "$3" "$BASE/api/s/$1/push/$2" >/dev/null; }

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

scenario quadruped torso "50 0 0 100"
scenario cartpole pole "1.5 0 0 100"

for s in quadruped cartpole; do
    echo
    echo "== $s: stats"
    curl -fsS "$BASE/api/s/$s/stats"
    echo "== $s: last events"
    curl -fsS "$BASE/api/s/$s/events" | tail -n 25
done
