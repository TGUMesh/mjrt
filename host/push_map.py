#!/usr/bin/env python3
"""Push-survival map for the quadruped stance controller (Python reference).

    python host/push_map.py

The robot starts standing. At t = 2 s its torso is pushed for 100 ms with a
horizontal force of N newtons per kilogram of robot mass, in one of five
directions; then it is simulated for 4 s more. "ok" means the torso ends upright
(body z axis within about 25 degrees of vertical) and above 0.25 m: the same
criterion as tests/test_loopback.py, which checks the C controller against this
reference for eight of these cells.
Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
"""
import pathlib
import sys

import mujoco
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))
from mjrt_ref import quadruped as qr  # noqa: E402

PUSH_T0, PUSH_DUR, AFTER = 2.0, 0.1, 4.0
NKG = [3, 4, 5, 6, 7, 8, 10, 12]
DEGREES = [0, 45, 90, 135, 180]


def standing(qpos) -> bool:
    w, x, y, z = qpos[3:7]
    return bool((1.0 - 2.0 * (x * x + y * y)) > 0.9 and qpos[2] > 0.25)


def survives(m: mujoco.MjModel, nkg: float, deg: float) -> bool:
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("stand").id)
    mujoco.mj_forward(m, d)
    ctl = qr.QuadrupedController(m)
    torso = m.body("torso").id
    mass = float(np.sum(m.body_mass))
    a = np.radians(deg)
    force = np.array([nkg * mass * np.cos(a), nkg * mass * np.sin(a), 0.0])
    for _ in range(int(round((PUSH_T0 + AFTER) / m.opt.timestep))):
        d.ctrl[:] = ctl(d.time, d.qpos, d.qvel)
        d.xfrc_applied[torso, :3] = force if PUSH_T0 <= d.time < PUSH_T0 + PUSH_DUR else 0.0
        mujoco.mj_step(m, d)
    return standing(d.qpos)


def main() -> None:
    m = mujoco.MjModel.from_xml_path(str(ROOT / "models" / "quadruped.xml"))
    print(f"robot mass {float(np.sum(m.body_mass)):.2f} kg; 100 ms push on the torso at t = 2 s")
    print("| N/kg | " + " | ".join(f"{a}°" for a in DEGREES) + " |")
    print("|---" * (len(DEGREES) + 1) + "|")
    for nkg in NKG:
        cells = ["ok" if survives(m, nkg, a) else "falls" for a in DEGREES]
        print(f"| {nkg} | " + " | ".join(cells) + " |", flush=True)
    print("0° = forward (+x), 90° = to the robot's left (+y), 180° = backward")


if __name__ == "__main__":
    main()
