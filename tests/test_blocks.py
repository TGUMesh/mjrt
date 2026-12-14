"""Tests for Blocks, the canvas that makes robots and obstacle courses (web/src/blocks).

Blocks writes the Playground's two files, a MuJoCo model and its Lua controller. These tests
run them as tests/test_playground.py runs its examples: with the real ctl_lua, on the in-process
MuJoCo simulation of tests/loopback, or on a QNX target with LOOPBACK_SSH. They check that

- the designs it starts with (models/blocks/) drive, turn, stop and cross their courses,
- every kind of robot climbs what the canvas says it climbs,
- random designs that pass the canvas's checks load, run and stay on their feet.

The last two need Node.js 22.18 or newer here (web/tools/blocks.ts makes those designs), and
are skipped without it. What the canvas itself allows and refuses: web/tools/blocks.test.ts.

Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import json
import math
import pathlib
import re
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor

import mujoco
import pytest

from test_playground import BIN, ROOT, SSH, Run, example, run_lua, upright

BLOCKS = ROOT / "models" / "blocks"
TOOL = ROOT / "web" / "tools" / "blocks.ts"
pytestmark = pytest.mark.skipif(not BIN or (not SSH and not (pathlib.Path(BIN) / "loopback_lua").exists()),
                                reason="set LOOPBACK_BIN to a directory with loopback_lua")


def node_version() -> tuple:
    if not shutil.which("node"):
        return (0,)
    out = subprocess.run(["node", "--version"], capture_output=True, text=True).stdout
    return tuple(int(v) for v in re.findall(r"\d+", out))


needs_node = pytest.mark.skipif(node_version() < (22, 18), reason="needs Node.js 22.18 or newer")


def designs(*args: str) -> list[dict]:
    out = subprocess.run(["node", "--no-warnings", str(TOOL), *args], capture_output=True, text=True, check=True, encoding="utf-8")
    return [json.loads(line) for line in out.stdout.splitlines()]


def run_design(d: dict, drive: str, seconds: float, tmp_path: pathlib.Path) -> Run:
    tmp_path.mkdir(parents=True, exist_ok=True)
    return run_lua("", d["lua"], seconds=seconds, key="start", tmp_path=tmp_path, xml=d["xml"], drive=drive, sample=0.05)


def run_starter(name: str, drive: str, seconds: float, tmp_path: pathlib.Path) -> Run:
    r = run_lua(name, (BLOCKS / f"{name}.lua").read_text(), seconds=seconds, key="start", tmp_path=tmp_path,
                folder="blocks", drive=drive, sample=0.05)
    assert r.code == 0 and r.result["holds"] == 0 and not r.says("lua error"), r.err
    assert r.result["drives"] is True
    return r


def heading(quat) -> float:
    """Degrees from the x axis, to the left."""
    w, x, y, z = quat
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def at(r: Run, t: float) -> list[float]:
    """qpos at a time."""
    return min(r.path, key=lambda row: abs(row[0] - t))[1:]


def stays_up(r: Run) -> float:
    """The least upright it ever was: 1 is level, 0 is on its side."""
    return min(upright(row[4:8]) for row in r.path)


def finished(r: Run) -> list[float]:
    return [float(t) for t in re.findall(r"ctl_lua: lua: Finished in ([\d.]+) s", r.err)]


# ------------------------------------------------------------------ the designs to start from

def test_rover_drives_turns_and_stops(tmp_path):
    r = run_starter("rover", "1 -0.4 0 0; 3 0 0 0.9; 6 0 0 0; 7 -0.4 0 0; 9 0 0 0", 10, tmp_path)
    back, turned, end = at(r, 3), at(r, 6.5), r.result["qpos"]
    assert -0.9 < back[0] < -0.6 and abs(back[1]) < 0.02, back            # 0.4 m/s for 2 s, straight
    assert 60 < heading(turned[3:7]) < 160, heading(turned[3:7])          # to the left, on the spot
    assert math.dist(turned[:2], back[:2]) < 0.15
    away = math.degrees(math.atan2(end[1] - turned[1], end[0] - turned[0]))
    assert abs((away - heading(turned[3:7]) + 360) % 360 - 180) < 15      # and backwards from there
    assert all(abs(v) < 0.02 for v in r.result["qvel"][:6]), r.result["qvel"][:6]
    assert stays_up(r) > 0.99


@pytest.mark.parametrize("name, speed, seconds, far", [("rover", 0.6, 13, 6.2), ("rover", 1.2, 8, 6.2), ("walker", 1.2, 17, 3.6)])
def test_starter_crosses_its_course_and_stops_the_clock(tmp_path, name, speed, seconds, far):
    r = run_starter(name, f"2 {speed} 0 0", seconds, tmp_path)
    assert max(row[1] for row in r.path) > far
    assert max(row[3] for row in r.path) > at(r, 1.9)[2] + 0.08           # it went over the ramps, not around
    assert stays_up(r) > 0.85
    t = finished(r)
    passed = next(row[0] for row in r.path if row[1] > far)
    assert len(t) == 1 and abs(t[0] - (passed - 2)) < 0.15, (t, passed)   # from the first move to the gate


def test_clock_stops_only_once(tmp_path):
    r = run_starter("rover", "1 1.2 0 0; 7.5 -1.2 0 0; 10 1.2 0 0", 13, tmp_path)   # through, back, and through again
    xs = [row[1] for row in r.path]
    crossings = sum((a - 6.2) * (b - 6.2) < 0 for a, b in zip(xs, xs[1:]))
    assert crossings >= 3 and len(finished(r)) == 1, (crossings, finished(r))


def test_walker_stands_up_walks_turns_and_sidesteps(tmp_path):
    r = run_starter("walker", "2 -1.2 0 0; 5 0 0 1.5; 8 0 0 0; 9 0 1.2 0; 12 0 0 0", 13, tmp_path)
    start, up, back, turned, end = r.path[0][1:], at(r, 1.9), at(r, 5), at(r, 9), r.result["qpos"]
    assert start[2] < 0.1 < 0.12 < up[2] < 0.14 and math.dist(up[:2], (0, 0)) < 0.03
    assert back[0] < -0.5 and abs(back[1]) < 0.05, back
    assert 50 < heading(turned[3:7]) < 170, heading(turned[3:7])
    sideways = math.degrees(math.atan2(end[1] - turned[1], end[0] - turned[0])) - heading(turned[3:7])
    assert math.dist(end[:2], turned[:2]) > 0.3 and abs((sideways + 180) % 360 - 180 - 90) < 20, sideways   # to its left
    assert stays_up(r) > 0.98


def test_three_wheeler_turns_on_the_spot(tmp_path):
    r = run_starter("trike", "1 0 0 0.9; 5 0 0 0", 6, tmp_path)
    assert 100 < heading(r.result["qpos"][3:7]) % 360 < 300, r.result["qpos"]
    assert math.dist(r.result["qpos"][:2], (0, 0)) < 0.2 and stays_up(r) > 0.99


@pytest.mark.parametrize("drive", ["1 0.6 0 0; 4.8 0 0 0.9; 6.6 0.6 0 0; 9.2 0 0 0", "1 1.2 0 0; 2.85 0 0 0.9; 4.8 1.2 0 0; 6.2 0 0 0"])
def test_three_wheeler_finds_the_way_out_of_its_maze(tmp_path, drive):
    r = run_starter("trike", drive, 10, tmp_path)                        # straight on, left, and out through the gate
    assert r.result["qpos"][1] > 1.3 and len(finished(r)) == 1 and stays_up(r) > 0.99, r.result["qpos"]


def test_hinge_swings_as_set(tmp_path):
    code = (BLOCKS / "walker.lua").read_text()
    name, swing, period = re.search(r'name = "(hinge_\w+)", swing = (\d+), period = ([\d.]+)', code).groups()
    r = run_starter("walker", "", 8, tmp_path)
    m = mujoco.MjModel.from_xml_path(str(BLOCKS / "walker.xml"))
    q = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]
    for row in (row for row in r.path if row[0] > 2):
        want = float(swing) * math.sin(2 * math.pi * row[0] / float(period))
        assert abs(math.degrees(row[1 + q]) - want) < 0.15 * float(swing), (row[0], math.degrees(row[1 + q]), want)


def test_only_code_that_says_so_can_be_driven(tmp_path):
    r = run_lua("pendulum", example("pendulum"), seconds=1, tmp_path=tmp_path)
    assert r.code == 0 and r.result["drives"] is False
    code = """
drives = true
local last = ""
function control(s)
  local now = string.format("asked: %g %g %g", s.drive[1], s.drive[2], s.drive[3])
  if now ~= last then print(now) last = now end
  return { 0 }
end
"""
    r = run_lua("pendulum", code, seconds=2, tmp_path=tmp_path, drive="0.5 0.6 -0.25 0.9; 1.5 0 0 0")
    assert r.code == 0 and r.result["drives"] is True and r.result["holds"] == 0, r.err
    said = re.findall(r"ctl_lua: lua: asked: (.*)", r.err)
    assert said == ["0 0 0", "0.6 -0.25 0.9", "0 0 0"], r.err


def test_starter_files_load_within_the_limits():
    for path in sorted(BLOCKS.glob("*.xml")):
        m = mujoco.MjModel.from_xml_path(str(path))
        assert m.nq <= 64 and m.nv <= 64 and m.nu <= 32 and m.nsensordata <= 64, path.name
        assert path.stat().st_size <= 32 * 1024 and path.with_suffix(".lua").stat().st_size <= 32 * 1024


# ------------------------------------------------------------------ designs made here, with Node.js

@needs_node
def test_starter_files_are_what_the_canvas_makes():
    out = subprocess.run(["node", "--no-warnings", str(TOOL), "--check"], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr


@needs_node
def test_robots_climb_what_the_canvas_says(tmp_path):
    """Straight on, at both speeds of the Drive pad. reach() in web/src/blocks/design.ts."""
    jobs = [(d, v) for d in designs("--climb") for v in (0.6, 1.2)]
    if SSH:
        jobs = jobs[::11]                        # over ssh, a sample of them

    def one(job: tuple) -> str:
        n, (d, v) = job
        speed = v * (0.22 if d["legs"] else 0.9)
        r = run_design(d, f"2 {v} 0 0", 2 + 1.3 * d["goal"] / speed + 2, tmp_path / str(n))
        if r.code != 0 or r.result["holds"]:
            return f"{d['name']} at {v} m/s: {r.err[-300:]}"
        far = max(row[1] for row in r.path)
        if stays_up(r) < 0.7:
            return f"{d['name']} at {v} m/s: fell over"
        return "" if far > d["goal"] else f"{d['name']} at {v} m/s: stuck at x = {far:.2f} m"

    with ThreadPoolExecutor(6) as pool:
        bad = [why for why in pool.map(one, enumerate(jobs)) if why]
    assert len(jobs) >= 16 and not bad, "\n".join(bad)


@needs_node
def test_random_designs_run_and_stay_up(tmp_path):
    """On a flat floor: what passes the checks of the canvas without a note drives and stays up."""
    made = designs("--flat", "200", "7")
    assert len(made) == 200 and all(d["again"] for d in made)             # each reads back from its model.xml
    if SSH:
        made = made[::14]

    def one(job: tuple) -> str:
        n, d = job
        m = mujoco.MjModel.from_xml_string(d["xml"])
        if m.nq > 64 or m.nv > 64 or m.nu > 32 or max(len(d["xml"]), len(d["lua"])) > 32 * 1024:
            return f"design {n}: over the limits"
        r = run_design(d, "2 0.6 0 0; 5 0 0 0.9; 8 1.2 0 0; 10 0 0 0", 11, tmp_path / str(n))
        if r.code != 0 or r.result["holds"] or r.says("lua error") or r.says("WARNING"):
            return f"design {n}: {r.err[-300:]}"
        notes = " ".join(f["text"] for f in d["check"])
        return "" if stays_up(r) > 0.7 or notes else f"design {n}: fell over: {json.dumps(d['design'])}"

    with ThreadPoolExecutor(6) as pool:
        bad = [why for why in pool.map(one, enumerate(made)) if why]
    assert not bad, "\n".join(bad)


@needs_node
def test_random_courses_load_and_run(tmp_path):
    """With random obstacles in the way, nothing blows up and the code keeps running."""
    made = designs("--random", "60", "11")
    if SSH:
        made = made[::10]

    def one(job: tuple) -> str:
        n, d = job
        r = run_design(d, "2 1.2 0 0; 5 -1.2 0 0.9; 8 0 0 0", 9, tmp_path / str(n))
        far = max((abs(v) for row in r.path for v in row[1:4]), default=99)
        ok = r.code == 0 and not r.result["holds"] and not r.says("WARNING") and far < 15
        return "" if ok and d["again"] else f"design {n}: {far:.1f} m away, {r.err[-300:]}"

    with ThreadPoolExecutor(6) as pool:
        bad = [why for why in pool.map(one, enumerate(made)) if why]
    assert not bad, "\n".join(bad)
