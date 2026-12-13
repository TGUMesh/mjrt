"""The stress test (mjrt/env.c) on a running system: weight, wind, ice and motor heat.

    MJRT_URL=http://192.168.122.65:8080 python -m pytest -v tests/test_stress.py

Drives the quadruped scene through mjweb, as the viewer does, and compares what the robot
does with host/stress_map.py, the Python reference. Takes about two minutes. Works against
host/mock_mjrt.py too, which then only tests the reference. scripts/deploy-qemu.sh
--loopback runs it on the target. Restores the scene at the end.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import json
import os
import re
import time
import urllib.error
import urllib.request

import pytest

URL = os.environ.get("MJRT_URL", "").rstrip("/")
pytestmark = pytest.mark.skipif(not URL, reason="needs a running mjrt: set MJRT_URL")
BASE = URL + "/api/s/quadruped"

# host/stress_map.py: load added at 0.5 kg/s, the robot goes down at
BREAK_DRY_KG = 19.1
# torso height with 10 kg on top (stands at 0.313 m without)
HEIGHT_10KG = 0.300


def state():
    with urllib.request.urlopen(BASE + "/state", timeout=5) as r:
        return json.load(r)


def cmd(line):
    """Writes one line to /dev/mujoco/quadruped/cmd; returns the HTTP status."""
    req = urllib.request.Request(BASE + "/cmd", data=(line + "\n").encode(), method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def wait(cond, sim_seconds, what):
    """Polls the state until cond(state), for at most so much simulated time."""
    s = state()
    end, limit = s["t"] + sim_seconds, time.monotonic() + 5 * sim_seconds + 10
    while not cond(s):
        assert s["t"] < end and time.monotonic() < limit, f"not within {sim_seconds} s: {what}; env {s['env']}"
        time.sleep(0.05)
        s = state()
    return s


def run_for(sim_seconds):
    end = state()["t"] + sim_seconds
    return wait(lambda s: s["t"] >= end, sim_seconds + 1, "time passing")


def new_events(since):
    with urllib.request.urlopen(BASE + "/events", timeout=5) as r:
        lines = r.read().decode().splitlines()
    found = [re.match(r"#(\d+)\s.*?wall\s+\S+ s\s+(.*)", line) for line in lines]
    return [m.group(2) for m in found if m and int(m.group(1)) > since]


def last_event():
    return max((e["seq"] for e in state()["events"]), default=0)


def height(s):
    return s["qpos"][2]


@pytest.fixture(autouse=True)
def standing():
    """Every test starts with a cool robot standing in normal conditions."""
    epoch = state()["epoch"]
    assert cmd("env clear") in (200, 204)
    assert cmd("reset stand") in (200, 204)
    wait(lambda s: s["epoch"] != epoch and s["env"]["up"], 10, "standing after a reset")
    yield
    cmd("env clear")
    cmd("reset")


@pytest.mark.parametrize("line", ["load -1", "load 61", "load nan", "load ten", "load", "load ramp", "load ramp 99",
                                  "wind 31", "wind 5 x", "wind 5 0 2", "floor lava", "heat 500",
                                  "motor nope 0.5", "motor FL_knee 2", "env", "storm 3"])
def test_bad_commands_are_refused(line):
    before = state()["env"]
    assert cmd(line) >= 400
    after = state()["env"]
    for key in ("load", "ramp", "wind", "floor", "ambient", "motor_scale"):
        assert after[key] == before[key]


def test_ten_kilograms_hold_with_the_sag_of_the_reference():
    free = height(run_for(3))                     # it is still rising when it first counts as up
    cmd("load 10")
    s = run_for(8)
    assert s["env"]["up"] and not s["env"]["down"]
    assert height(s) == pytest.approx(HEIGHT_10KG, abs=0.004)
    cmd("load 0")
    assert height(run_for(3)) == pytest.approx(free, abs=0.002)


def test_breaking_point_matches_the_reference():
    seq = last_event()
    overruns = state()["stats"]["overruns"]
    cmd("load 12")
    run_for(1)
    assert cmd("load ramp 0.5") in (200, 204)
    s = wait(lambda s: s["env"]["down"], 30, "going down")
    assert s["env"]["load"] == pytest.approx(BREAK_DRY_KG, abs=1.5)
    time.sleep(0.2)
    text = "\n".join(new_events(seq))
    m = re.search(r"breaking point: held ([\d.]+) kg, down at ([\d.]+) kg", text)
    assert m and float(m.group(1)) < float(m.group(2))
    s = state()
    assert s["env"]["ramp"] == 0
    assert cmd("load ramp 0.5") >= 400            # it is down: refused
    print(f"\nheld {m.group(1)} kg, down at {m.group(2)} kg (reference {BREAK_DRY_KG}); "
          f"overruns during the ramp: {s['stats']['overruns'] - overruns}")


def test_it_stands_up_again_without_the_load():
    cmd("load 25")
    wait(lambda s: s["env"]["down"], 10, "going down under 25 kg")
    cmd("env clear")
    cmd("reset")                                  # from lying down, like after a start
    s = wait(lambda s: s["env"]["up"], 10, "standing again")
    assert s["env"]["load"] == 0
    assert height(run_for(2)) > 0.30


def test_storm_is_survived_and_a_side_gale_is_not():
    cmd("storm")
    s = run_for(10)
    assert s["env"]["up"] and s["env"]["floor"] == "wet" and s["env"]["wind"] == 15
    cmd("floor dry")
    cmd("wind 30 90 0.5")
    wait(lambda s: s["env"]["down"], 10, "blown over by 30 m/s from the side")


def test_on_ice_the_gale_slides_it_away():
    y = state()["qpos"][1]
    cmd("floor ice")
    cmd("wind 25 90 0.5")
    s = run_for(6)
    assert s["qpos"][1] - y > 1.0
    assert s["env"]["up"]


def test_heavy_load_heats_the_knees_until_torque_is_limited():
    seq = last_event()
    cmd("heat 60")
    cmd("load 25")                                # it sits down, and the hind motors work hard
    wait(lambda s: max(s["env"]["motor_c"]) >= 90, 60, "a motor at 90 C")
    time.sleep(0.3)
    assert any("hot, torque limited" in e for e in new_events(seq))
    cmd("load 0")
    cmd("heat 25")
    hot = max(state()["env"]["motor_c"])
    assert max(run_for(10)["env"]["motor_c"]) < hot - 5


def test_a_dead_knee_brings_it_down():
    cmd("motor FL_knee 0")
    s = wait(lambda s: s["env"]["down"], 10, "going down with a dead knee")
    assert s["ctrl"][2] == 0
    cmd("env clear")
    assert state()["env"]["motor_scale"] == [1.0] * 12
