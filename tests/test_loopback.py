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
          trace: pathlib.Path | None = None, args: tuple = ()) -> dict:
    env = {"LOOPBACK_MODEL": c_path(model), "LOOPBACK_KEY": key, "LOOPBACK_SECONDS": str(seconds)}
    if push:
        env["LOOPBACK_PUSH"] = push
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
