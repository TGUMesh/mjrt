"""Driving the robot dog (mjrt/drive.c) on a running system: walk, turn, jump, sit, lie, wave.

    MJRT_URL=http://192.168.122.65:8080 python -m pytest -v tests/test_drive.py

Drives the quadruped scene through mjweb, as the viewer does. Takes about two minutes. Works
against host/mock_mjrt.py too, which then only tests the reference. scripts/deploy-qemu.sh
--loopback runs it on the target. Restores the scene at the end.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import math
import urllib.error
import urllib.request

import pytest

from test_stress import URL, cmd, height, last_event, new_events, run_for, state, wait

pytestmark = pytest.mark.skipif(not URL, reason="needs a running mjrt: set MJRT_URL")
OK = (200, 204)


def upright(s):
    w, x, y, z = s["qpos"][3:7]
    return 1.0 - 2.0 * (x * x + y * y) > 0.9 and height(s) > 0.25


def heading(s):
    w, x, y, z = s["qpos"][3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@pytest.fixture(autouse=True)
def standing():
    """Every test starts with the robot standing at the origin in normal conditions."""
    epoch = state()["epoch"]
    assert cmd("env clear") in OK and cmd("reset stand") in OK
    wait(lambda s: s["epoch"] != epoch and s["env"]["up"] and s["ctl"]["drives"], 10, "standing after a reset")
    run_for(1.5)                         # the controller's own stand-up ramp
    yield
    cmd("env clear")
    cmd("reset")


@pytest.mark.parametrize("line", ["walk", "walk fast", "walk 1.3", "walk 0 0.5", "walk 0 0 1.6", "walk nan",
                                  "walk 0.5 0 0 0", "jump 2", "stop now", "sit down"])
def test_bad_commands_are_refused(line):
    before = last_event()
    assert cmd(line) == 400
    # (A busy VM can miss a deadline at any time, and the log says so: that is not what this is about.)
    assert not [e for e in new_events(before) if e.startswith(("command:", "controller says: walking", "controller says: jumped"))]


@pytest.mark.parametrize("line", ["walk 1.2", "walk -1.2", "walk 0 0.4", "walk 0 -0.4", "walk 0 0 1.5", "walk 0 0 -1.5",
                                  "walk 1.2 0.4 1.5 1"])
def test_the_limits_themselves_are_allowed(line):
    assert cmd(line) in OK
    cmd("stop")


def test_walks_at_full_speed():
    assert cmd("walk 1.2") in OK
    s = run_for(4.0)
    assert upright(s) and s["qpos"][0] > 3.3, s["qpos"][:3]


def test_only_for_controllers_that_can_be_driven():
    req = urllib.request.Request(URL + "/api/s/cartpole/cmd", data=b"walk 0.5\n", method="POST")
    with pytest.raises(urllib.error.HTTPError) as e:
        urllib.request.urlopen(req, timeout=5)
    assert e.value.code == 501


def test_walks_forward_and_stops():
    before = last_event()
    assert cmd("walk 0.8") in OK
    s = run_for(4.0)
    assert upright(s) and 2.3 < s["qpos"][0] < 3.6 and abs(s["qpos"][1]) < 0.2, s["qpos"][:3]
    assert cmd("stop") in OK
    wait(lambda s: any("standing" in e for e in new_events(before)), 4, "the robot stopping")
    a = run_for(0.5)["qpos"]
    b = run_for(1.0)["qpos"]
    assert math.hypot(b[0] - a[0], b[1] - a[1]) < 0.03


def test_walks_backwards_sideways_and_turns():
    assert cmd("walk -0.5") in OK
    s = run_for(3.0)
    assert s["qpos"][0] < -0.8, s["qpos"][:3]
    assert cmd("walk 0 0.4") in OK
    t = run_for(3.0)
    assert t["qpos"][1] - s["qpos"][1] > 0.7, t["qpos"][:3]
    assert cmd("walk 0 0 1.0") in OK
    u = run_for(2.0)
    assert 1.2 < heading(u) - heading(t) < 2.4
    assert upright(u)


def test_a_timed_walk_ends_by_itself():
    """What the viewer sends while a key is held: without a refresh the robot stops."""
    before = last_event()
    for _ in range(3):
        assert cmd("walk 0.6 0 0 1") in OK
    wait(lambda s: any("standing" in e for e in new_events(before)), 5, "the walk running out")
    said = [e for e in new_events(before) if e.startswith("command:")]
    assert said == ["command: walk 0.6 0 0 1"], "repeats are not logged"


def test_jumps():
    before = last_event()
    assert cmd("jump") in OK
    s = wait(lambda s: height(s) > 0.42, 4, "leaving the ground")
    wait(lambda s: any("jumped" in e for e in new_events(before)), 2, "landing")
    s = run_for(2.0)
    assert upright(s) and s["env"]["up"]
    assert not any(e.startswith("DOWN") for e in new_events(before))


def test_jumps_out_of_a_walk():
    before = last_event()
    assert cmd("walk 1") in OK
    run_for(2.0)
    assert cmd("jump") in OK
    wait(lambda s: any("jumped" in e for e in new_events(before)), 5, "the leap")
    x = run_for(1.0)["qpos"][0]
    s = run_for(1.5)
    assert upright(s) and s["qpos"][0] - x > 0.6, "it should walk on"


def test_poses_are_not_a_collapse():
    before = last_event()
    for pose, low, high in (("sit", 0.15, 0.24), ("lie", 0.05, 0.15), ("wave", 0.15, 0.24)):
        assert cmd(pose) in OK
        s = run_for(3.0)
        assert low < height(s) < high, (pose, height(s))
    assert cmd("stand") in OK
    s = run_for(3.5)
    assert upright(s) and s["env"]["up"]
    assert not any(e.startswith("DOWN") for e in new_events(before))


def test_walks_with_a_load_and_on_a_wet_floor():
    assert cmd("load 8") in OK and cmd("floor wet") in OK
    run_for(1.0)
    assert cmd("walk 0.5") in OK
    s = run_for(4.0)
    assert upright(s) and s["qpos"][0] > 1.2, s["qpos"][:3]


def test_a_controller_crash_while_walking():
    """The safe action lets the robot sink; the new controller stands it up and waits for orders."""
    before = last_event()
    assert cmd("walk 0.6") in OK
    run_for(2.0)
    assert cmd("fault kill") in OK
    wait(lambda s: s["safe"], 2, "the safe action")
    wait(lambda s: not s["safe"] and upright(s), 15, "standing again")
    a = run_for(3.0)["qpos"]
    b = run_for(1.0)["qpos"]
    assert math.hypot(b[0] - a[0], b[1] - a[1]) < 0.03, "nobody told the new controller to walk"
    assert any("SAFE ACTION" in e for e in new_events(before))


def test_the_safe_action_stops_a_walk():
    """While mjrt holds the safe action the robot sinks; afterwards it gets up and goes on."""
    before = last_event()
    assert cmd("walk 0.6") in OK
    run_for(2.0)
    assert cmd("safe on") in OK
    s = run_for(2.0)
    assert height(s) < 0.2, "it should have sunk down"
    assert cmd("safe off") in OK
    x = wait(lambda s: upright(s), 5, "getting up")["qpos"][0]
    assert run_for(4.0)["qpos"][0] - x > 0.6, "the order to walk still stands"
    assert not any(e.startswith("DOWN") for e in new_events(before))


def test_a_fallen_robot_says_so():
    before = last_event()
    req = urllib.request.Request(URL + "/api/s/quadruped/push/torso", data=b"0 900 600 250\n", method="POST")
    urllib.request.urlopen(req, timeout=5)
    s = run_for(4.0)
    if upright(s):
        pytest.skip("the push did not turn it over")
    cmd("walk 0.5")
    cmd("jump")
    wait(lambda s: any("I have fallen over" in e for e in new_events(before)), 3, "the note")


# ------------------------------------------------------------------ rough ground (mjrt/env.c: terrain)

def terrain_at(s, name):
    """Where the body terrain_<name> is: the two terrain bodies are the model's last ones."""
    n = len(s["xpos"]) // 3
    b = n - 2 if name == "ramp" else n - 1
    return s["xpos"][3 * b:3 * b + 3]


@pytest.mark.parametrize("line", ["terrain", "terrain stairs", "terrain ramp 2"])
def test_unknown_terrain_is_refused(line):
    assert cmd(line) == 400
    assert state()["env"]["terrain"] == "flat"


def test_terrain_comes_in_front_of_the_robot_and_leaves():
    assert cmd("walk 0 0 1.2") in OK
    run_for(1.5)
    cmd("stop")
    run_for(1.5)
    assert cmd("terrain bumps") in OK
    s = run_for(0.2)
    x, y, z = terrain_at(s, "bumps")
    ahead = (x - s["qpos"][0], y - s["qpos"][1])
    assert s["env"]["terrain"] == "bumps" and z == 0.0
    assert abs(math.hypot(*ahead) - 0.6) < 0.05 and abs(math.atan2(ahead[1], ahead[0]) - heading(s)) < 0.1
    assert cmd("terrain ramp") in OK
    s = run_for(0.2)
    assert terrain_at(s, "bumps")[2] < -5 and terrain_at(s, "ramp")[2] == 0.0, "one at a time"
    epoch = s["epoch"]
    cmd("reset stand")
    s = wait(lambda s: s["epoch"] != epoch, 5, "the reset")
    assert s["env"]["terrain"] == "ramp" and abs(terrain_at(s, "ramp")[0] - 0.6) < 0.05, "in front of it again"
    assert cmd("env clear") in OK
    s = run_for(0.2)
    assert s["env"]["terrain"] == "flat" and terrain_at(s, "ramp")[2] < -5


def test_walks_up_the_ramp_and_down_again():
    before = last_event()
    assert cmd("terrain ramp") in OK and cmd("walk 0.6") in OK
    s = wait(lambda s: s["qpos"][0] > 2.2, 8, "reaching the top")
    assert 0.5 < height(s) < 0.6 and upright(s), s["qpos"][:3]
    s = wait(lambda s: s["qpos"][0] > 4.2, 8, "coming down")
    assert 0.25 < height(s) < 0.36 and upright(s), s["qpos"][:3]
    assert not any(e.startswith("DOWN") for e in new_events(before))


def test_stops_on_the_slope_survives_a_crash_there_and_walks_on():
    assert cmd("terrain ramp") in OK and cmd("walk 0.6") in OK
    wait(lambda s: s["qpos"][0] > 1.2, 8, "being on the slope")
    cmd("stop")
    s = run_for(3.0)
    assert upright(s) and 0.38 < height(s) < 0.5, s["qpos"][:3]
    assert cmd("fault kill") in OK
    wait(lambda s: s["safe"], 2, "the safe action")
    wait(lambda s: not s["safe"] and upright(s), 15, "standing again")
    run_for(2.0)
    assert cmd("walk 0.6") in OK
    s = wait(lambda s: s["qpos"][0] > 2.2, 8, "reaching the top")
    assert upright(s) and height(s) > 0.5, s["qpos"][:3]


def test_crosses_the_bumps_fast():
    before = last_event()
    assert cmd("terrain bumps") in OK and cmd("walk 1.2") in OK
    s = wait(lambda s: s["qpos"][0] > 4.0, 8, "getting across")
    assert upright(s) and abs(s["qpos"][1]) < 0.5, s["qpos"][:3]
    assert not any(e.startswith("DOWN") for e in new_events(before))


def test_jumps_on_top_of_the_ramp():
    assert cmd("terrain ramp") in OK and cmd("walk 0.6") in OK
    wait(lambda s: s["qpos"][0] > 2.0, 8, "reaching the top")
    cmd("stop")
    run_for(2.0)
    before = last_event()
    assert cmd("jump") in OK
    wait(lambda s: height(s) > 0.67, 4, "leaving the ground")
    s = run_for(2.0)
    assert upright(s) and 0.5 < height(s) < 0.6
    assert any("jumped" in e for e in new_events(before))


def test_a_collapse_on_top_of_the_ramp_is_seen():
    """The torso is then still higher than it stands on the floor: mjrt measures from the ground."""
    assert cmd("terrain ramp") in OK and cmd("walk 0.6") in OK
    wait(lambda s: s["qpos"][0] > 2.2, 8, "reaching the top")
    cmd("stop")
    run_for(2.0)
    before = last_event()
    assert cmd("load 35") in OK
    wait(lambda s: s["env"]["down"], 6, "going down")
    assert any(e.startswith("DOWN") for e in new_events(before))
