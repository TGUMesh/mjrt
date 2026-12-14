"""Tests for ctl_lua, the controller that runs the Playground's Lua code.

controllers/ctl_lua.c is compiled unchanged against the in-process MuJoCo simulation of
tests/loopback (the loopback_lua binary), so these tests run the real sandbox, the real
error handling and the real reloading, without mjrt. They check that the five
Playground examples do their job, and that broken or hostile code becomes an error
message and a request for the safe action (ctl_hold), never a hang or a crash.

Needs LOOPBACK_BIN (the directory with loopback_lua; skipped otherwise). Like
tests/test_loopback.py, it can run the C side on a QNX target: set LOOPBACK_SSH to the
command that reaches it ("ssh root@192.168.122.50"); the binaries and models are then
the ones scripts/deploy-qemu.sh put in /data/mjrt.

Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import json
import math
import os
import pathlib
import shlex
import subprocess
import uuid

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
PLAY = ROOT / "models" / "play"
BIN = os.environ.get("LOOPBACK_BIN")
SSH = shlex.split(os.environ.get("LOOPBACK_SSH", ""))
pytestmark = pytest.mark.skipif(not BIN or (not SSH and not (pathlib.Path(BIN) / "loopback_lua").exists()),
                                reason="set LOOPBACK_BIN to a directory with loopback_lua")
TARGET_ROOT = os.environ.get("LOOPBACK_TARGET_ROOT", "/data/mjrt")


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class Run:
    def __init__(self, out: subprocess.CompletedProcess):
        self.code = out.returncode
        self.err = out.stderr
        lines = out.stdout.strip().splitlines()
        self.result = json.loads(lines[-1]) if self.code == 0 and lines else None
        self.path = [[float(v) for v in line.split(",")] for line in lines[:-1]]     # sample: [t, *qpos]

    def says(self, text: str) -> bool:
        return text in self.err


def run_lua(example: str, code: str, seconds: float = 3.0, key: str = "", swap: tuple | None = None,
            tmp_path: pathlib.Path | None = None, folder: str = "play", xml: str | None = None,
            drive: str = "", sample: float = 0) -> Run:
    """Run `code` as controller.lua on models/<folder>/<example>.xml, or on the model in `xml`.
    swap = (t, new_code): at simulated time t the file is replaced (as mjweb does when you press
    Run). drive: what the operator asks for, "t forward left turn; ...". With sample, Run.path
    has time and qpos that often."""
    tag = uuid.uuid4().hex[:8]
    if SSH:
        work = f"/tmp/play-{tag}"
        model = f"{work}/model.xml" if xml else f"{TARGET_ROOT}/models/{folder}/{example}.xml"
        files = {f"{work}/controller.lua": code}
        if xml:
            files[model] = xml
        if swap:
            files[f"{work}/next.lua"] = swap[1]
        for path, text in files.items():
            subprocess.run([*SSH, f"mkdir -p {work} && cat > {path}"], input=text, text=True, check=True, timeout=60)
        prog = f"{BIN}/loopback_lua"
    else:
        work = str(tmp_path)
        model = str(tmp_path / "model.xml" if xml else ROOT / "models" / folder / f"{example}.xml")
        (tmp_path / "controller.lua").write_text(code)
        if xml:
            (tmp_path / "model.xml").write_text(xml)
        if swap:
            (tmp_path / "next.lua").write_text(swap[1])
        prog = str(pathlib.Path(BIN) / "loopback_lua")
    env = {"LOOPBACK_MODEL": model, "LOOPBACK_SECONDS": str(seconds), "LOOPBACK_KEY": key,
           "LOOPBACK_DRIVE": drive, "LOOPBACK_SAMPLE": str(sample or "")}
    if swap:
        env["LOOPBACK_COPY"] = f"{swap[0]} {work}/next.lua {work}/controller.lua"
    args = ["-m", model, "-f", f"{work}/controller.lua"]
    if SSH:
        env["LD_LIBRARY_PATH"] = f"{TARGET_ROOT}/lib"
        cmd = " ".join(["env", *(f"{k}={shlex.quote(v)}" for k, v in env.items()),
                        shlex.quote(prog), *map(shlex.quote, args)])
        out = subprocess.run([*SSH, f"{cmd}; rc=$?; rm -rf {work}; exit $rc"],
                             capture_output=True, text=True, timeout=300)
    else:
        out = subprocess.run([prog, *args], env=dict(os.environ, **env), capture_output=True, text=True, timeout=120)
    return Run(out)


def example(name: str) -> str:
    return (PLAY / f"{name}.lua").read_text()


# ------------------------------------------------------------------ the examples

def test_pendulum_swings_up_and_balances(tmp_path):
    r = run_lua("pendulum", example("pendulum"), seconds=6, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.result["holds"] == 0
    assert abs(wrap(r.result["qpos"][0] - math.pi)) < 0.02, r.result
    assert r.says("lua: t=0.00 s: swing") and r.says("s: balance")


def test_cartpole_catches_the_tilted_pole(tmp_path):
    r = run_lua("cartpole", example("cartpole"), seconds=5, key="start", tmp_path=tmp_path)
    assert r.code == 0, r.err
    x, angle = r.result["qpos"]
    assert abs(angle) < 0.01 and abs(x) < 0.1, r.result


def test_arm_follows_its_circle(tmp_path):
    seconds = 6.0
    r = run_lua("arm", example("arm"), seconds=seconds, key="start", tmp_path=tmp_path)
    assert r.code == 0, r.err
    q1, q2 = r.result["qpos"]
    tip = (0.4 * math.cos(q1) + 0.35 * math.cos(q1 + q2), 0.4 * math.sin(q1) + 0.35 * math.sin(q1 + q2))
    target = (0.45 + 0.18 * math.cos(2 * math.pi * seconds / 4), 0.05 + 0.18 * math.sin(2 * math.pi * seconds / 4))
    assert math.dist(tip, target) < 0.05, (tip, target)
    assert r.says("arm: 2 joints, 2 motors")


def upright(quat) -> float:
    """Cosine of the tilt of a free body: 1 = level."""
    _, x, y, _ = quat
    return 1 - 2 * (x * x + y * y)


def test_hexapod_stands_up_and_walks(tmp_path):
    r = run_lua("hexapod", example("hexapod"), seconds=10, key="start", tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.result["holds"] == 0, r.err
    x, y, z = r.result["qpos"][:3]
    assert x > 1.2 and abs(y) < 0.2, r.result        # 0.2 m/s once it is up
    assert 0.10 < z < 0.12 and upright(r.result["qpos"][3:7]) > 0.99, r.result
    assert r.says("hexapod: 6 legs, 18 motors")


def test_balancer_gets_up_and_balances(tmp_path):
    r = run_lua("balancer", example("balancer"), seconds=10, key="start", tmp_path=tmp_path)
    assert r.code == 0, r.err                        # it starts leaning 14 degrees, on its bumper
    assert r.result["holds"] == 0, r.err
    x, y = r.result["qpos"][:2]
    assert abs(x) < 0.5 and abs(y) < 0.05, r.result
    assert upright(r.result["qpos"][3:7]) > 0.99, r.result
    assert r.says("balancing") and not r.says("fallen")


# ------------------------------------------------------------------ broken code: an error, never a crash

def test_syntax_error_is_reported_with_its_line_and_holds(tmp_path):
    r = run_lua("pendulum", "function control(s)\n  return { 0 \nend\n", seconds=1, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("lua error: controller.lua:3:"), r.err
    assert r.result["holds"] == r.result["ticks"]


def test_runtime_error_stops_the_code_not_the_robot(tmp_path):
    code = "function control(s)\n  if s.t > 0.5 then return nil + 1 end\n  return { 0 }\nend\n"
    r = run_lua("pendulum", code, seconds=1, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("lua error: controller.lua:2: attempt to perform arithmetic on a nil value"), r.err
    assert 200 <= r.result["holds"] <= 260          # from t = 0.5 s on, at 500 Hz


def test_endless_loop_hits_the_instruction_budget(tmp_path):
    r = run_lua("pendulum", "function control(s)\n  while true do end\nend\n", seconds=0.5, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("ran too long"), r.err
    assert r.result["holds"] == r.result["ticks"]


def test_endless_loop_in_the_file_itself(tmp_path):
    r = run_lua("pendulum", "while true do end\n", seconds=0.2, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("ran too long"), r.err


def test_memory_is_capped(tmp_path):
    code = "local t = {}\nfunction control(s)\n  for i = 1, 200000 do t[#t + 1] = string.rep('x', 64) .. i end\n  return { 0 }\nend\n"
    r = run_lua("pendulum", code, seconds=2, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("not enough memory"), r.err


@pytest.mark.parametrize("ret, message", [
    ("{ 0, 0 }", None),                                          # extra entries are ignored
    ("{}", "control() returned a table with no number at [1]"),
    ("'fast'", "control() must return a table of 1 number, not string"),
])
def test_wrong_return_values(tmp_path, ret, message):
    r = run_lua("pendulum", f"function control(s) return {ret} end\n", seconds=0.2, tmp_path=tmp_path)
    assert r.code == 0, r.err
    if message:
        assert r.says(message), r.err
    else:
        assert r.result["holds"] == 0


def test_nan_reaches_mjrt_which_rejects_it(tmp_path):
    # ctl_lua passes NaN on: rejecting it is mjrt's job (the loopback stands in and exits 2).
    r = run_lua("pendulum", "function control(s) return { 0/0 } end\n", seconds=0.2, tmp_path=tmp_path)
    assert r.code == 2 and r.says("non-finite command"), r.err


def test_no_files_no_os_no_loading(tmp_path):
    code = """
local names = {}
for _, n in ipairs({ "io", "os", "package", "require", "load", "loadfile", "dofile", "debug", "utf8" }) do
  if _G[n] ~= nil then names[#names + 1] = n end
end
if string.dump ~= nil then names[#names + 1] = "string.dump" end
print(#names == 0 and "sandbox: nothing to reach" or ("sandbox: found " .. table.concat(names, ",")))
function control(s) return { 0 } end
"""
    r = run_lua("pendulum", code, seconds=0.1, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("lua: sandbox: nothing to reach"), r.err


def test_print_is_rate_limited(tmp_path):
    r = run_lua("pendulum", "function control(s) print('tick', s.tick) return { 0 } end\n", seconds=0.5, tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.err.count("ctl_lua: lua: tick") <= 10


# ------------------------------------------------------------------ reloading

def test_fixed_code_is_picked_up(tmp_path):
    r = run_lua("pendulum", "this is not Lua\n", seconds=7, swap=(1.0, example("pendulum")), tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("lua error: controller.lua:1:") and r.says("lua: new code loaded"), r.err
    assert 0 < r.result["holds"] < 1000
    assert abs(wrap(r.result["qpos"][0] - math.pi)) < 0.02, r.result


def test_broken_update_keeps_the_running_code(tmp_path):
    r = run_lua("cartpole", example("cartpole"), seconds=3, key="start", swap=(1.0, "function control(s"), tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("(still running the previous code)"), r.err
    assert r.result["holds"] == 0
    assert abs(r.result["qpos"][1]) < 0.01


def test_model_names_reach_init(tmp_path):
    code = """
function init(m)
  print(string.format("%s nq=%d nu=%d shoulder=%d elbow=%d motor=%d range=%g..%g",
    m.name, m.nq, m.nu, m.qpos.shoulder, m.qpos.elbow, m.actuator.elbow, m.ctrl_min[2], m.ctrl_max[2]))
end
function control(s) return { 0, 0 } end
"""
    r = run_lua("arm", code, seconds=0.1, key="start", tmp_path=tmp_path)
    assert r.code == 0, r.err
    assert r.says("lua: arm nq=2 nu=2 shoulder=1 elbow=2 motor=2 range=-12..12"), r.err
