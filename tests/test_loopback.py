"""Loopback tests for the C controllers.

controllers/ctl_quadruped.c and controllers/ctl_policy.c are compiled unchanged
against an in-process MuJoCo simulation (tests/loopback/ctl_loopback.c) and
checked against the Python reference controllers in host/mjrt_ref, which run on
MuJoCo's Python bindings. Same scenarios, same pass criteria as the push-survival
table in docs/TEST_RESULTS.md.

Needs the loopback binaries (tests/loopback/CMakeLists.txt): set LOOPBACK_BIN to
the directory that holds loopback_quadruped and loopback_policy. Skipped otherwise.

The C side can also run on a QNX target while the Python reference runs here:
set LOOPBACK_SSH to the command that reaches it ("ssh root@192.168.122.50") and
LOOPBACK_BIN to the binaries' directory there. scripts/deploy-qemu.sh --loopback
does this with the binaries that scripts/build-all.sh stages in /data/mjrt/tests.

Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import json
import os
import pathlib
import shlex
import subprocess
import sys

import mujoco
import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
MODELS = ROOT / "models"
sys.path.insert(0, str(ROOT / "host"))
from mjrt_ref import cartpole as cp  # noqa: E402
from mjrt_ref import quadruped as qr  # noqa: E402

BIN = os.environ.get("LOOPBACK_BIN")
pytestmark = pytest.mark.skipif(not BIN, reason="set LOOPBACK_BIN to the built tests/loopback binaries")
SSH = shlex.split(os.environ.get("LOOPBACK_SSH", ""))          # empty: run the C side here
TARGET_ROOT = os.environ.get("LOOPBACK_TARGET_ROOT", "/data/mjrt")

QUAD = MODELS / "quadruped.xml"
CART = MODELS / "cartpole.xml"
PUSH_T0, PUSH_DUR = 2.0, 0.1          # the push-survival protocol: 100 ms on the torso at t = 2 s


def c_path(model: pathlib.Path) -> str:
    """A model's path where the C side runs (the target keeps them in <root>/models)."""
    return f"{TARGET_ROOT}/models/{model.name}" if SSH else str(model)


def run_c(prog: str, model: pathlib.Path, key: str, seconds: float, push: str | None = None,
          trace: pathlib.Path | None = None, args: tuple = (), drive: str | None = None,
          terrain: str | None = None) -> dict:
    env = {"LOOPBACK_MODEL": c_path(model), "LOOPBACK_KEY": key, "LOOPBACK_SECONDS": str(seconds)}
    if push:
        env["LOOPBACK_PUSH"] = push
    if drive:
        env["LOOPBACK_DRIVE"] = drive
    if terrain:
        env["LOOPBACK_TERRAIN"] = terrain
    if not SSH:
        if trace:
            env["LOOPBACK_TRACE"] = str(trace)
        out = subprocess.run([str(pathlib.Path(BIN) / prog), *args], env=dict(os.environ, **env),
                             capture_output=True, text=True, timeout=300)
    else:
        remote_trace = f"{BIN}/trace-{os.getpid()}.csv"
        if trace:
            env["LOOPBACK_TRACE"] = remote_trace
        env["LD_LIBRARY_PATH"] = f"{TARGET_ROOT}/lib"
        cmd = " ".join(["env", *(f"{k}={shlex.quote(v)}" for k, v in env.items()),
                        shlex.quote(f"{BIN}/{prog}"), *map(shlex.quote, args)])
        out = subprocess.run([*SSH, cmd], capture_output=True, text=True, timeout=600)
        if trace and out.returncode == 0:
            got = subprocess.run([*SSH, f"cat {remote_trace} && rm -f {remote_trace}"],
                                 capture_output=True, text=True, timeout=120, check=True)
            trace.write_text(got.stdout)
    assert out.returncode == 0, f"{prog} exited {out.returncode}:\n{out.stderr}"
    return json.loads(out.stdout.strip().splitlines()[-1])


def standing(qpos) -> bool:
    """Free-joint torso upright (body z axis within ~25 deg of vertical) and above 0.25 m."""
    w, x, y, z = qpos[3:7]
    return bool((1.0 - 2.0 * (x * x + y * y)) > 0.9 and qpos[2] > 0.25)


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------ quadruped

def python_quadruped(key: str, seconds: float, force=None) -> np.ndarray:
    m = mujoco.MjModel.from_xml_path(str(QUAD))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key(key).id)
    mujoco.mj_forward(m, d)
    ctl = qr.QuadrupedController(m)
    torso = m.body("torso").id
    for _ in range(int(round(seconds / m.opt.timestep))):
        d.ctrl[:] = ctl(d.time, d.qpos, d.qvel)
        if force is not None:
            d.xfrc_applied[torso, :3] = force if PUSH_T0 <= d.time < PUSH_T0 + PUSH_DUR else 0.0
        mujoco.mj_step(m, d)
    return d.qpos.copy()


def test_quadruped_stands_up_from_lying():
    c = run_c("loopback_quadruped", QUAD, "lie", 4.0, args=("-m", c_path(QUAD)))
    assert standing(c["qpos"]), c["qpos"][:7]
    py = python_quadruped("lie", 4.0)
    np.testing.assert_allclose(c["qpos"], py, atol=1e-6)


def test_quadruped_runs_are_identical():
    """Same binary, same model, same push: two runs end in bit-identical states."""
    push = f"{PUSH_T0} {PUSH_DUR} torso 60 80 0"
    a = run_c("loopback_quadruped", QUAD, "stand", PUSH_T0 + 2.0, push=push, args=("-m", c_path(QUAD)))
    b = run_c("loopback_quadruped", QUAD, "stand", PUSH_T0 + 2.0, push=push, args=("-m", c_path(QUAD)))
    assert a["qpos"] == b["qpos"] and a["qvel"] == b["qvel"]


@pytest.mark.parametrize("nkg,deg", [(4, 0), (4, 90), (8, 0), (8, 45), (8, 90), (8, 135), (8, 180), (10, 90)])
def test_quadruped_push_matches_reference(nkg, deg):
    m = mujoco.MjModel.from_xml_path(str(QUAD))
    mass = float(np.sum(m.body_mass))
    a = np.radians(deg)
    force = np.array([nkg * mass * np.cos(a), nkg * mass * np.sin(a), 0.0])
    push = f"{PUSH_T0} {PUSH_DUR} torso {force[0]:.17g} {force[1]:.17g} 0"
    c = run_c("loopback_quadruped", QUAD, "stand", PUSH_T0 + 4.0, push=push, args=("-m", c_path(QUAD)))
    py = python_quadruped("stand", PUSH_T0 + 4.0, force)
    assert standing(c["qpos"]) == standing(py)
    if nkg <= 8:
        assert standing(c["qpos"]), f"{nkg} N/kg at {deg} deg should be survived"
        np.testing.assert_allclose(c["qpos"], py, atol=1e-6)
    else:
        assert not standing(c["qpos"]), "10 N/kg sideways is past the controller's envelope"


# What the operator asks for (LOOPBACK_DRIVE), how long, and which way the robot should end up.
DRIVES = {
    "walk and stop": ([(2, (1.0, 0, 0)), (5, (0, 0, 0))], 7.0),
    "backwards and sideways": ([(2, (-0.6, 0, 0)), (4, (0, 0.4, 0)), (6, (0, 0, 0))], 8.0),
    "a curve": ([(2, (0.6, 0, 1.0)), (6, (0, 0, 0))], 8.0),
    "jump": ([(2, "jump")], 5.0),
    "jump while walking": ([(2, (1.0, 0, 0)), (4, "jump"), (7, (0, 0, 0))], 9.0),
    "sit, wave, lie, stand": ([(2, "sit"), (4, "wave"), (10, "lie"), (12, "stand")], 15.0),
}


# The same on rough ground: terrain, where it starts, what to do, how long, and where the robot ends up.
TERRAINS = {
    "over the ramp": ("terrain_ramp", 0.6, [(1, (0.6, 0, 0)), (9, (0, 0, 0))], 11.0, 4.1, 0.0),
    "onto the ramp and back down": ("terrain_ramp", 0.6, [(1, (0.6, 0, 0)), (4.4, (0, 0, 0)), (7, (-0.6, 0, 0)),
                                                         (10, (0, 0, 0))], 12.0, -0.2, 0.0),
    "stop, sit and jump on top": ("terrain_ramp", 0.6, [(1, (0.6, 0, 0)), (5.6, (0, 0, 0)), (7, "sit"), (9, "jump")],
                                  14.0, 2.2, 0.25),
    "over the bumps, fast": ("terrain_bumps", 0.6, [(1, (1.2, 0, 0)), (5.5, (0, 0, 0))], 7.5, 4.2, 0.0),
}


def python_drive(script, seconds: float, terrain=None):
    """The same on the Python reference: the trajectory of qpos."""
    m = mujoco.MjModel.from_xml_path(str(QUAD))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    if terrain:
        d.mocap_pos[m.body(terrain[0]).mocapid[0]] = (terrain[1], 0.0, 0.0)
    mujoco.mj_forward(m, d)
    ctl, touch = qr.QuadrupedController(m), int(m.sensor("FL_touch").adr[0])
    todo, speed, rows = list(script), (0.0, 0.0, 0.0), [(d.time, *d.qpos)]
    for _ in range(int(round(seconds / m.opt.timestep))):
        action = 0
        while todo and todo[0][0] <= d.time + 1e-9:
            _, what = todo.pop(0)
            if isinstance(what, str):
                action = qr.ACTIONS[what]
            else:
                speed = what
        d.ctrl[:] = ctl(d.time, d.qpos, d.qvel, speed, action, d.sensordata[touch:touch + 4])
        mujoco.mj_step(m, d)
        rows.append((d.time, *d.qpos))
    return np.array(rows)


def drive_text(script) -> str:
    return ";".join(f"{t} {w}" if isinstance(w, str) else f"{t} {w[0]} {w[1]} {w[2]}" for t, w in script)


@pytest.mark.parametrize("name", DRIVES)
def test_quadruped_drives_like_the_reference(name, tmp_path):
    """Walking, jumping and the poses: the C controller does what the Python reference does."""
    script, seconds = DRIVES[name]
    trace = tmp_path / "drive.csv"
    run_c("loopback_quadruped", QUAD, "stand", seconds, trace=trace, args=("-m", c_path(QUAD)), drive=drive_text(script))
    c, py = np.loadtxt(trace, delimiter=","), python_drive(script, seconds)
    assert standing(c[-1, 1:]), c[-1, 1:8]
    x, y, z = c[-1, 1:4]
    if name == "walk and stop":
        assert 2.5 < x < 3.3 and abs(y) < 0.1, (x, y)
    elif name == "backwards and sideways":
        assert x < -0.8 and y > 0.5, (x, y)
    elif name.startswith("jump"):
        assert c[:, 3].max() > 0.45, "the body should rise 15 cm above standing height"
    elif name.startswith("sit"):
        assert c[:, 3].min() < 0.15, "it never lay down"
    # Feet landing on a floor amplify rounding differences, so this is wider than for standing.
    assert c.shape == py.shape
    assert np.max(np.abs(c[:, 1:4] - py[:, 1:4])) < 0.02


@pytest.mark.parametrize("name", TERRAINS)
def test_quadruped_walks_on_rough_ground(name, tmp_path):
    """The controller is not told about the ramp or the bumps: it feels the floor with its feet."""
    body, at, script, seconds, x, ground = TERRAINS[name]
    trace = tmp_path / "terrain.csv"
    run_c("loopback_quadruped", QUAD, "stand", seconds, trace=trace, args=("-m", c_path(QUAD)),
          drive=drive_text(script), terrain=f"{body} {at} 0")
    c, py = np.loadtxt(trace, delimiter=","), python_drive(script, seconds, (body, at))
    assert standing(c[-1, 1:]), c[-1, 1:8]
    assert abs(c[-1, 1] - x) < 0.5 and abs(c[-1, 2]) < 0.4, c[-1, 1:4]
    assert abs(c[-1, 3] - ground - 0.31) < 0.04, c[-1, 1:4]
    if "ramp" in body:
        assert c[:, 3].max() > 0.45, "it never climbed the ramp"
    # Over edges the two drift apart faster than on a flat floor, but they end up in the same place.
    assert c.shape == py.shape
    assert np.max(np.abs(c[:, 1:4] - py[:, 1:4])) < 0.15


# ------------------------------------------------------------------ cart-pole

def python_cartpole(seconds: float) -> np.ndarray:
    m = mujoco.MjModel.from_xml_path(str(CART))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("down").id)
    mujoco.mj_forward(m, d)
    params = np.array(json.loads((MODELS / "cartpole_policy.json").read_text())["params"])
    rows, u = [(d.time, *d.qpos)], 0.0
    for k in range(int(round(seconds / m.opt.timestep))):
        if k % cp.DECIMATION == 0:
            u = cp.act(params, cp.observe(d.qpos, d.qvel))
        d.ctrl[0] = u
        mujoco.mj_step(m, d)
        rows.append((d.time, *d.qpos))
    return np.array(rows)


def test_policy_swings_up_and_holds(tmp_path):
    trace = tmp_path / "policy.csv"
    run_c("loopback_policy", CART, "down", 10.0, trace=trace)
    c = np.loadtxt(trace, delimiter=",")
    theta = wrap(c[:, 2])
    up = np.abs(theta) < 0.2
    assert up.any(), "never swung up"
    assert float(c[np.argmax(up), 0]) < 3.0, "too slow to swing up"
    last2 = c[:, 0] > c[-1, 0] - 2.0
    assert np.all(up[last2]), "did not hold the pole upright for the last 2 s"
    py = python_cartpole(10.0)
    assert c.shape == py.shape
    assert np.max(np.abs(c[:, 1:] - py[:, 1:])) < 1e-6
